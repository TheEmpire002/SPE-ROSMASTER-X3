#!/usr/bin/env python3
"""Renders the robot's sentences with the cloud voice, on a pc with internet.

The robot itself may be offline: it plays every sentence it finds in its
cache in the cloud voice and only falls back to Piper for new ones.

    python scripts/render_voice.py --list                 # only show the sentences
    python scripts/render_voice.py --robot pi@10.42.0.62  # fetch, render, copy over
    python scripts/render_voice.py                        # render into voice_cache/

Needs the Azure key in robot/voice-secrets.json (see docs/hardware.md).
Sentences come from the code (fixed strings passed to say(), every complete
sentence in config.py, gesture and start tables), from the test catalog, and from the
robot's phrasebook (every sentence it has said, also with Piper). With
--robot the phrasebook is fetched first and the cache copied over
afterwards; ssh asks for the password twice. No restart needed: the server
looks into the cache for every sentence.

The cache key contains voice, rate and pitch: pc and robot need the same
config.py, otherwise the robot does not find the files.
"""

from __future__ import annotations

import argparse
import ast
import io
import json
import re
import subprocess
import sys
import tarfile
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
PACKAGE = REPO / "robot" / "src" / "rosmaster_assist"
sys.path.insert(0, str(PACKAGE.parent))

from rosmaster_assist import config  # noqa: E402
from rosmaster_assist.interaction import cloud_voice as cv  # noqa: E402

# functions whose string arguments are spoken
SPEAKERS = {"say", "_say", "_speak", "switch_to", "_switch", "_interaction_with"}
# display texts ("folgt (per App)") end without punctuation, spoken sentences with
SENTENCE = re.compile(r"^[A-ZÄÖÜ].*[.!?]$", re.S)
REMOTE_CACHE = "~/.rosmaster/stimme_cache"
OUT = REPO / "voice_cache"


def _sentence(value) -> str | None:
    if isinstance(value, str):
        text = value.strip()
        if SENTENCE.match(text) and "{" not in text and len(text) <= 300:
            return text
    return None


def _strings(node: ast.AST) -> list[str]:
    """String constants in a literal (dict values, tuple elements)."""
    if isinstance(node, ast.Constant):
        return [node.value] if isinstance(node.value, str) else []
    if isinstance(node, ast.Dict):
        return [s for v in node.values for s in _strings(v)]
    if isinstance(node, (ast.Tuple, ast.List)):
        return [s for e in node.elts for s in _strings(e)]
    return []


def from_code() -> list:
    found: list = []
    for path in sorted(PACKAGE.rglob("*.py")):
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        speaks = False
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call):
                continue
            func = node.func
            name = func.attr if isinstance(func, ast.Attribute) else getattr(func, "id", None)
            if name not in SPEAKERS:
                continue
            speaks = True
            for arg in [*node.args, *(k.value for k in node.keywords)]:
                if isinstance(arg, ast.Constant):
                    found.append(arg.value)
                elif (isinstance(arg, ast.Attribute) and isinstance(arg.value, ast.Name)
                      and arg.value.id == "config"):
                    found.append(getattr(config, arg.attr, None))
        if speaks:
            # sentence tables like _GESTURE_SAY and _START_TEXT
            for node in tree.body:
                if isinstance(node, (ast.Assign, ast.AnnAssign)) and isinstance(node.value, ast.Dict):
                    found += _strings(node.value)
    return found


def from_tests() -> list[str]:
    from rosmaster_assist import test_runs

    found = ["Test fertig. Danke!"]
    for test in test_runs.CATALOG:
        found.append(f"Test {test['titel']} beginnt.")
        found += [phase["anweisung"] for phase in test.get("phasen", [])]
    return found


def from_config() -> list:
    # every sentence in config.py, also those spoken by helpers like _call_out()
    found = [getattr(config, name, None) for name in config.VOICE_CLOUD_PRELOAD]
    for name in dir(config):
        value = getattr(config, name) if name.isupper() else None
        found += [value] if isinstance(value, str) else list(value) if isinstance(value, (tuple, list)) else []
    return found


def from_phrasebook(path: Path) -> list[str]:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        print(f"phrasebook {path} not readable: {exc}")
        return []
    # the phrasebook may hold runtime sentences ("Ich fahre 2 Meter."): take them all
    return [t.strip() for t in data if isinstance(t, str) and t.strip()]


def fetch_phrasebook(robot: str) -> list[str]:
    print(f"fetching the phrasebook from {robot} ...")
    result = subprocess.run(["ssh", robot, f"cat {REMOTE_CACHE}/saetze.json 2>/dev/null || echo []"],
                            capture_output=True)
    if result.returncode != 0:
        sys.exit(f"ssh failed: {result.stderr.decode(errors='replace').strip()}")
    try:
        data = json.loads(result.stdout.decode("utf-8") or "[]")
    except ValueError:
        data = []
    texts = [t.strip() for t in data if isinstance(t, str) and t.strip()]
    print(f"  {len(texts)} sentences in the robot's phrasebook")
    return texts


def push(robot: str, out: Path) -> None:
    """One tar stream over ssh: one password prompt, nothing needed on the robot."""
    files = sorted(out.glob("*.pcm")) + [p for p in [out / "saetze.json"] if p.exists()]
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode="w") as tar:
        for f in files:
            tar.add(f, arcname=f.name)
    print(f"copying {len(files)} files ({buffer.tell() / 1e6:.1f} MB) to {robot} ...")
    result = subprocess.run(["ssh", robot, f"mkdir -p {REMOTE_CACHE} && tar -x -C {REMOTE_CACHE}"],
                            input=buffer.getvalue())
    if result.returncode != 0:
        sys.exit("copying failed")
    print("done: the robot uses the new sentences right away")


def collect(phrases: list[str]) -> list[str]:
    texts = [_sentence(t) for t in from_config() + from_code() + from_tests()]
    texts += phrases
    return list(dict.fromkeys(t for t in texts if t))


def _wait(d: cv.Download) -> None:
    with d._cond:
        while not d.done:
            d._cond.wait(1.0)


def render(texts: list[str], out: Path) -> int:
    # on the pc there is time: no 1.5 s limit, no pause, no size limit
    config.VOICE_CLOUD_TIMEOUT_S = 15.0
    config.VOICE_CLOUD_RETRY_S = 0.0
    config.VOICE_CLOUD_CACHE_MB = 100_000
    cloud = cv.CloudVoice(cache_dir=out)
    if not cloud.configured:
        sys.exit(f"no key: put {{\"key\": ..., \"region\": ...}} into {config.VOICE_CLOUD_SECRETS_PATH} "
                 "(see docs/hardware.md)")
    todo = [t for t in texts if cloud.cached(t) is None]
    print(f"voice {config.VOICE_CLOUD_VOICE}, rate {config.VOICE_CLOUD_RATE}: "
          f"{len(texts) - len(todo)} sentences already rendered, {len(todo)} to go "
          f"({sum(map(len, todo))} characters)")
    failed = 0
    for nr, text in enumerate(todo, 1):
        start = time.monotonic()
        d = cloud.download(text)
        if d is None:
            failed += 1
            continue
        _wait(d)
        if d.error:
            failed += 1
            print(f"  [{nr}/{len(todo)}] FAILED ({d.error}): {text}")
            if d.error.startswith(("HTTP 401", "HTTP 403")):
                sys.exit("wrong key or region: check robot/voice-secrets.json")
            if d.error.startswith("HTTP 429"):
                time.sleep(5)  # free tier allows 20 requests per minute
        else:
            print(f"  [{nr}/{len(todo)}] {time.monotonic() - start:4.1f} s  {text}")
    # the robot's warm-up renders the phrasebook again after a change of voice
    for text in texts:
        if cloud.cached(text) is not None:
            cloud.remember(text)
    print(f"{len(todo) - failed} rendered, {failed} failed; cache: {out}")
    return failed


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--list", action="store_true", help="only list the sentences")
    parser.add_argument("--robot", help="e.g. pi@10.42.0.62: fetch the phrasebook, copy the cache over")
    parser.add_argument("--phrases", type=Path, help="a saetze.json copied from the robot")
    parser.add_argument("--out", type=Path, default=OUT, help=f"cache folder (default {OUT})")
    args = parser.parse_args()

    phrases = from_phrasebook(args.phrases) if args.phrases else []
    if args.robot and not args.list:
        phrases += fetch_phrasebook(args.robot)
    texts = collect(phrases)
    if args.list:
        for text in texts:
            print(text)
        print(f"\n{len(texts)} sentences, {sum(map(len, texts))} characters")
        return
    failed = render(texts, args.out)
    if args.robot:
        push(args.robot, args.out)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
