"""Natural cloud voice (Azure neural text-to-speech) with a cache on the robot.

Piper, the earlier offline voice, sounded robotic and swallowed short words
("Ja?" came out as a hiss). A neural cloud voice sounds like a real person, but the robot is
not always online and a network round trip costs time. So:

* Every sentence is rendered once and stored as raw audio in
  ``VOICE_CLOUD_CACHE``. From then on it plays instantly, also offline.
* A sentence is fetched as soon as it is queued (``prefetch``), not only
  when it is its turn: while one sentence plays, the next one downloads.
* Audio is streamed: playback starts with the first chunk, the rest
  follows while it is already speaking.
* If no audio arrives within ``VOICE_CLOUD_TIMEOUT_S``, espeak-ng speaks
  this sentence as an emergency. The download keeps running in the background and lands
  in the cache, so the next time the sentence sounds right.
* After a failure the cloud is skipped for ``VOICE_CLOUD_RETRY_S``: an
  offline robot must not wait on every sentence.
* All sentences ever rendered are remembered in a phrasebook. After a
  change of voice, rate or pitch the cache keys change, and a background
  warm-up renders the phrasebook again with the new voice while the robot
  is online, so it stays ready for the next time it is offline.

Only standard library (urllib): no new pip dependency on the Pi. The key
lives in ``robot/voice-secrets.json`` (gitignored) or in the environment
(``AZURE_SPEECH_KEY``, ``AZURE_SPEECH_REGION``), never in the code.
"""

from __future__ import annotations

import hashlib
import json
import logging
import os
import threading
import time
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen
from xml.sax.saxutils import escape

from .. import config

log = logging.getLogger(__name__)

# raw pcm is what aplay plays directly and what can be scaled for the volume
OUTPUT_FORMAT = "raw-24khz-16bit-mono-pcm"
SAMPLE_RATE = 24000
CHUNK = 4096


class CloudError(Exception):
    """No audio from the cloud (offline, wrong key, too slow)."""


def _secrets() -> dict:
    try:
        with Path(config.VOICE_CLOUD_SECRETS_PATH).open(encoding="utf-8") as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except FileNotFoundError:
        return {}
    except (OSError, ValueError):
        log.warning("Cloud voice: %s unreadable", config.VOICE_CLOUD_SECRETS_PATH)
        return {}


def ssml(text: str) -> str:
    """The request body: voice, speaking style, rate, pitch, no leading silence."""
    body = (f'<prosody rate="{escape(config.VOICE_CLOUD_RATE)}" pitch="{escape(config.VOICE_CLOUD_PITCH)}">'
            f"{escape(text)}</prosody>")
    if config.VOICE_CLOUD_STYLE:
        body = f'<mstts:express-as style="{escape(config.VOICE_CLOUD_STYLE)}">{body}</mstts:express-as>'
    return (
        '<speak version="1.0" xmlns="http://www.w3.org/2001/10/synthesis" '
        'xmlns:mstts="https://www.w3.org/2001/mstts" xml:lang="de-DE">'
        f'<voice name="{escape(config.VOICE_CLOUD_VOICE)}">'
        # the service pads every sentence with silence; cut it, it is pure delay
        '<mstts:silence type="Leading-exact" value="0ms"/>'
        f'<mstts:silence type="Tailing-exact" value="{int(config.VOICE_CLOUD_TAIL_MS)}ms"/>'
        f"{body}</voice></speak>"
    )


def cache_key(text: str) -> str:
    """Everything that changes the sound is part of the key."""
    parts = (config.VOICE_CLOUD_VOICE, config.VOICE_CLOUD_STYLE or "", config.VOICE_CLOUD_RATE,
             config.VOICE_CLOUD_PITCH, str(config.VOICE_CLOUD_TAIL_MS), OUTPUT_FORMAT, text)
    return hashlib.sha1("\x1f".join(parts).encode("utf-8")).hexdigest()


class Download:
    """One sentence on its way from the cloud, readable while it arrives.

    Runs in its own thread. Whoever plays it reads the chunks as they come
    (``chunks()``); nobody has to: a download nobody listens to (prefetch,
    warm-up, or the sentence the emergency voice took over) still ends in the cache.
    Only complete audio is cached.
    """

    def __init__(self, cloud: "CloudVoice", text: str, key: str) -> None:
        self._cloud = cloud
        self.text = text
        self.key = key
        self._parts: list[bytes] = []
        self._cond = threading.Condition()
        self.done = False
        self.error: str | None = None
        self.started = time.monotonic()
        self.first_audio_s: float | None = None

    def run(self) -> None:
        try:
            self._cloud._fetch_into(self)
        except Exception as exc:  # a download thread must not die silently
            self._finish(f"{type(exc).__name__}: {exc}")

    def _add(self, data: bytes) -> None:
        with self._cond:
            if self.first_audio_s is None:
                self.first_audio_s = time.monotonic() - self.started
            self._parts.append(data)
            self._cond.notify_all()

    def _finish(self, error: str | None = None) -> None:
        with self._cond:
            self.error = error
            self.done = True
            self._cond.notify_all()

    @property
    def audio(self) -> bytes:
        with self._cond:
            return b"".join(self._parts)

    def chunks(self, first_timeout: float, stall_timeout: float):
        """Yield the audio as it arrives.

        ``CloudError`` if the first chunk takes longer than ``first_timeout``
        or the download fails before any audio; then someone else speaks.
        Later stalls or errors just end the sentence early.
        """
        index = 0
        while True:
            with self._cond:
                timeout = first_timeout if index == 0 else stall_timeout
                deadline = time.monotonic() + timeout
                while index >= len(self._parts) and not self.done:
                    rest = deadline - time.monotonic()
                    if rest <= 0:
                        break
                    self._cond.wait(rest)
                if index < len(self._parts):
                    data = self._parts[index]
                elif index == 0:
                    raise CloudError(self.error or f"keine Audiodaten nach {timeout:.1f} s")
                else:
                    return  # finished, failed or stalled after audio had started
            index += 1
            yield data


class CloudVoice:
    def __init__(self, opener=None, cache_dir: Path | str | None = None) -> None:
        # opener replaces urlopen in the tests (no network there)
        self._open = opener or urlopen
        self.cache_dir = Path(cache_dir or config.VOICE_CLOUD_CACHE).expanduser()
        data = _secrets()
        self._key = (os.environ.get("AZURE_SPEECH_KEY") or data.get("key") or "").strip()
        self._region = (os.environ.get("AZURE_SPEECH_REGION") or data.get("region") or "").strip()
        self._lock = threading.Lock()
        self._running: dict[str, Download] = {}
        self._paused_until = 0.0
        self._phrases: list[str] | None = None
        self._stop = threading.Event()
        self._warm_thread: threading.Thread | None = None
        self.error: str | None = None
        self.counts = {"aus_cache": 0, "aus_cloud": 0, "notstimme": 0, "geladen": 0, "fehlgeschlagen": 0}
        self.last_first_audio_s: float | None = None

    # --- state --------------------------------------------------------------

    @property
    def configured(self) -> bool:
        return bool(config.VOICE_CLOUD_ENABLED and self._key and self._region)

    @property
    def usable(self) -> bool:
        """Configured and not paused after a failure."""
        return self.configured and time.monotonic() >= self._paused_until

    def count(self, what: str) -> None:
        with self._lock:
            self.counts[what] += 1

    def status(self) -> dict:
        now = time.monotonic()
        files = list(self.cache_dir.glob("*.pcm")) if self.cache_dir.is_dir() else []
        size = 0
        for f in files:
            try:
                size += f.stat().st_size
            except OSError:
                pass
        if not config.VOICE_CLOUD_ENABLED:
            state = "aus"
        elif not self.configured:
            state = "kein Schlüssel"
        elif now < self._paused_until:
            state = f"Pause ({self._paused_until - now:.0f} s, nur Cache und Notstimme)"
        else:
            state = "bereit"
        with self._lock:
            return {
                "zustand": state,
                "stimme": config.VOICE_CLOUD_VOICE,
                "region": self._region or None,
                "cache_saetze": len(files),
                "cache_mb": round(size / 1e6, 1),
                "laedt": len(self._running),
                "erste_audio_s": None if self.last_first_audio_s is None else round(self.last_first_audio_s, 2),
                "fehler": self.error,
                **self.counts,
            }

    # --- cache --------------------------------------------------------------

    def _path(self, key: str) -> Path:
        return self.cache_dir / f"{key}.pcm"

    def cached(self, text: str) -> Path | None:
        path = self._path(cache_key(text))
        try:
            # touch on use: the size limit throws out what was not said for longest
            os.utime(path)
            return path
        except OSError:
            return None

    def _store(self, download: Download) -> None:
        audio = download.audio
        if not audio:
            return
        try:
            self.cache_dir.mkdir(parents=True, exist_ok=True)
            path = self._path(download.key)
            temp = path.with_suffix(f".tmp{threading.get_ident()}")
            temp.write_bytes(audio)
            os.replace(temp, path)  # atomic: a crash never leaves half a sentence
        except OSError as exc:
            log.warning("Cloud voice: cache not writable: %s", exc)
            return
        self.remember(download.text)
        self._prune()

    def _prune(self) -> None:
        limit = int(config.VOICE_CLOUD_CACHE_MB * 1e6)
        try:
            files = [(f.stat().st_mtime, f.stat().st_size, f) for f in self.cache_dir.glob("*.pcm")]
        except OSError:
            return
        total = sum(size for _, size, _ in files)
        for _, size, f in sorted(files):
            if total <= limit:
                break
            try:
                f.unlink()
                total -= size
            except OSError:
                pass

    # --- phrasebook: every sentence ever rendered, for the warm-up ----------

    def _phrase_file(self) -> Path:
        return self.cache_dir / "saetze.json"

    def phrases(self) -> list[str]:
        with self._lock:
            if self._phrases is None:
                try:
                    data = json.loads(self._phrase_file().read_text(encoding="utf-8"))
                    self._phrases = [t for t in data if isinstance(t, str)]
                except (OSError, ValueError, TypeError):
                    self._phrases = []
            return list(self._phrases)

    def remember(self, text: str) -> None:
        """Note a spoken sentence, also when the emergency voice spoke it: rendered later or on the pc"""
        self.phrases()
        with self._lock:
            # most recent last
            book = [t for t in (self._phrases or []) if t != text] + [text]
            self._phrases = book[-config.VOICE_CLOUD_PHRASEBOOK_MAX:]
            data = json.dumps(self._phrases, ensure_ascii=False, indent=0)
        try:
            self.cache_dir.mkdir(parents=True, exist_ok=True)
            temp = self._phrase_file().with_suffix(f".tmp{threading.get_ident()}")
            temp.write_text(data, encoding="utf-8")
            os.replace(temp, self._phrase_file())
        except OSError:
            pass

    # --- fetching -----------------------------------------------------------

    def download(self, text: str) -> Download | None:
        """The running download for ``text``, or a new one. None if the cloud is paused."""
        key = cache_key(text)
        with self._lock:
            running = self._running.get(key)
            if running is not None:
                return running
            if not self.usable:
                return None
            if len(self._running) >= config.VOICE_CLOUD_PARALLEL:
                return None
            d = Download(self, text, key)
            self._running[key] = d
        threading.Thread(target=d.run, name="stimme-cloud", daemon=True).start()
        return d

    def prefetch(self, text: str) -> None:
        """Start fetching a queued sentence now, so it is ready when its turn comes."""
        if self.configured and self.cached(text) is None:
            self.download(text)

    def _fetch_into(self, d: Download) -> None:
        url = f"https://{self._region}.tts.speech.microsoft.com/cognitiveservices/v1"
        request = Request(url, data=ssml(d.text).encode("utf-8"), method="POST", headers={
            "Ocp-Apim-Subscription-Key": self._key,
            "Content-Type": "application/ssml+xml",
            "X-Microsoft-OutputFormat": OUTPUT_FORMAT,
            "User-Agent": "rosmaster-assist",
        })
        error = None
        try:
            with self._open(request, timeout=config.VOICE_CLOUD_TIMEOUT_S) as response:
                read = getattr(response, "read1", None) or response.read
                while not self._stop.is_set():
                    data = read(CHUNK)
                    if not data:
                        break
                    d._add(data)
        except HTTPError as exc:
            # 401: wrong key or region, 429: free quota used up
            error = f"HTTP {exc.code} {exc.reason}"
        except (URLError, OSError, ValueError) as exc:
            error = f"{type(exc).__name__}: {getattr(exc, 'reason', exc)}"
        if error is None and self._stop.is_set():
            error = "abgebrochen"
        if error is None and not d._parts:
            error = "leere Antwort"
        with self._lock:
            self._running.pop(d.key, None)
        if error is None:
            self._store(d)
            with self._lock:
                self.counts["geladen"] += 1
                self.last_first_audio_s = d.first_audio_s
            if self.error:
                log.info("Cloud voice: back online")
            self.error = None
        else:
            self._failed(error)
        d._finish(error)

    def _failed(self, error: str) -> None:
        with self._lock:
            self.counts["fehlgeschlagen"] += 1
            self._paused_until = time.monotonic() + config.VOICE_CLOUD_RETRY_S
        if error != self.error:
            log.warning("Cloud voice: %s -- cache only for %.0f s", error, config.VOICE_CLOUD_RETRY_S)
        self.error = error

    # --- warm-up ------------------------------------------------------------

    def warm_up_texts(self) -> list[str]:
        """Fixed sentences from config first, then the phrasebook (most recent first)."""
        texts = [getattr(config, name, None) for name in config.VOICE_CLOUD_PRELOAD]
        texts = [t for t in texts if isinstance(t, str) and t.strip()]
        texts += reversed(self.phrases())
        return list(dict.fromkeys(texts))

    def start(self) -> None:
        if not self.configured or self._warm_thread is not None:
            return
        self._stop.clear()
        self._warm_thread = threading.Thread(target=self._warm_up, name="stimme-vorladen", daemon=True)
        self._warm_thread.start()

    def stop(self) -> None:
        self._stop.set()

    def _warm_up(self) -> None:
        try:
            self._warm_up_all()
        finally:
            self._warm_thread = None

    def _warm_up_all(self) -> None:
        """Render everything that is not cached for the current voice, one at a time."""
        rendered = 0
        for text in self.warm_up_texts():
            if self.cached(text) is not None:
                continue
            # offline: wait until the pause is over, then try the next one
            while not self.usable or len(self._running) >= config.VOICE_CLOUD_PARALLEL:
                if self._stop.wait(1.0):
                    return
            d = self.download(text)
            if d is None:
                continue
            with d._cond:
                while not d.done and not self._stop.is_set():
                    d._cond.wait(1.0)
            rendered += d.error is None
            # leave the line to live sentences
            if self._stop.wait(config.VOICE_CLOUD_PRELOAD_GAP_S):
                return
        if rendered:
            log.info("Cloud voice: %d sentences rendered in advance", rendered)
