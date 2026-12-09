"""Checks the cloud voice -- without network, without a speaker, without a key.

    python Marlon/interaction/test_cloud_voice.py

Tested with a fake Azure server:

* without a key only cached clips play, but the sentence goes into the phrasebook;
* the request: voice, escaped text, no leading silence;
* the cache key changes with voice, rate, style and text;
* a fetched sentence is played while it arrives and then cached;
* from the cache it plays without network, offline the next one goes to
  the emergency voice and the cloud pauses instead of waiting on every sentence;
* too slow: the emergency voice speaks, the download still lands in the cache;
* half a download is never cached;
* mute while waiting for the cloud cancels the sentence;
* say() fetches in advance, the warm-up renders fixed sentences and the
  phrasebook again after a change of voice, the size limit prunes.
"""

import json
import os
import pathlib
import shutil
import sys
import tempfile
import threading
import time
from urllib.error import HTTPError, URLError

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "robot" / "src"))

from rosmaster_assist import config  # noqa: E402
from rosmaster_assist.interaction import cloud_voice as cv  # noqa: E402
from rosmaster_assist.interaction import voice as st  # noqa: E402

error = 0


def check(name, condition, result=""):
    global error
    print(("OK    " if condition else "ERROR "), name, result)
    error += not condition


def wait_for(condition, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.02)
    return condition()


class Response:
    def __init__(self, chunks, delay=0.0, fail_after=None):
        self.chunks = list(chunks)
        self.delay = delay
        self.fail_after = fail_after
        self.sent = 0

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def read1(self, n):
        if self.sent == 0 and self.delay:
            time.sleep(self.delay)
        if self.fail_after is not None and self.sent >= self.fail_after:
            raise OSError("connection reset")
        if not self.chunks:
            return b""
        self.sent += 1
        return self.chunks.pop(0)


class Server:
    """Stands in for urlopen; ``mode`` decides what the next request gets."""

    def __init__(self):
        self.mode = "ok"
        self.requests = []
        self.delay = 0.0

    def __call__(self, request, timeout=None):
        self.requests.append(request)
        if self.mode == "offline":
            raise URLError("Name or service not known")
        if self.mode == "key":
            raise HTTPError(request.full_url, 401, "Unauthorized", {}, None)
        if self.mode == "partial":
            return Response([b"\x01\x00" * 100], fail_after=1)
        return Response([b"\x01\x00" * 100, b"\x02\x00" * 100, b"\x03\x00" * 50], delay=self.delay)


class Player(st.Voice):
    """Real queue and cloud logic, only aplay replaced by a list."""

    def __init__(self, cloud):
        super().__init__(mock=False)
        self._output = st.CLOUD
        self._cloud = cloud
        self.played = []

    def _play_pcm(self, chunks, rate):
        self.played.append((b"".join(chunks), rate))


tmp = pathlib.Path(tempfile.mkdtemp(prefix="stimme_cache_"))
secrets = tmp / "voice-secrets.json"
os.environ.pop("AZURE_SPEECH_KEY", None)
os.environ.pop("AZURE_SPEECH_REGION", None)
saved = {name: getattr(config, name) for name in dir(config) if name.startswith("VOICE_CLOUD_")}
config.VOICE_CLOUD_SECRETS_PATH = secrets
config.VOICE_CLOUD_RETRY_S = 60.0
config.VOICE_CLOUD_TIMEOUT_S = 1.0
config.VOICE_CLOUD_PRELOAD_GAP_S = 0.0


def new_cloud(server, folder):
    return cv.CloudVoice(opener=server, cache_dir=tmp / folder)


# --- Without a key ---------------------------------------------------------------------
c = new_cloud(Server(), "ohne")
check("without a key not configured", not c.configured and c.status()["zustand"] == "kein Schlüssel", c.status())
check("without a key no cloud", Player(c)._speak_cloud("Hallo") is False)
check("without a key the sentence is noted for render_voice.py", c.phrases() == ["Hallo"], c.phrases())
(c.cache_dir / (cv.cache_key("Vorab gerendert.") + ".pcm")).write_bytes(b"\x05\x00" * 10)
p = Player(c)
check("without a key: a clip rendered on the pc plays from the cache",
      p._speak_cloud("Vorab gerendert.") and p.played == [(b"\x05\x00" * 10, cv.SAMPLE_RATE)], p.played)
check("mock has no cloud", st.Voice(mock=True).status()["cloud"] is None)
secrets.write_text(json.dumps({"key": "geheim", "region": "westeurope"}), encoding="utf-8")
check("key from the secrets file", new_cloud(Server(), "x").configured)

# --- Request and cache key -----------------------------------------------------------------
body = cv.ssml("Fisch & <Chips>")
check("SSML: voice", config.VOICE_CLOUD_VOICE in body, body)
check("SSML: text escaped", "Fisch &amp; &lt;Chips&gt;" in body, body)
check("SSML: no leading silence", 'type="Leading-exact" value="0ms"' in body, body)
key = cv.cache_key("Ja?")
check("cache key stable", key == cv.cache_key("Ja?"))
check("cache key depends on the text", key != cv.cache_key("Nein?"))
for name, value in (("VOICE_CLOUD_VOICE", "de-DE-KatjaNeural"), ("VOICE_CLOUD_RATE", "+10%"),
                    ("VOICE_CLOUD_STYLE", "cheerful")):
    old = getattr(config, name)
    setattr(config, name, value)
    check(f"cache key changes with {name}", cv.cache_key("Ja?") != key)
    setattr(config, name, old)
config.VOICE_CLOUD_STYLE = "friendly"
check("SSML: speaking style around the prosody", '<mstts:express-as style="friendly"><prosody' in cv.ssml("Hallo"),
      cv.ssml("Hallo"))
config.VOICE_CLOUD_STYLE = None

# --- Stream, cache, offline ----------------------------------------------------------------------
server = Server()
c = new_cloud(server, "strom")
p = Player(c)
check("from the cloud", p._speak_cloud("Hallo, ich bin Robi."), c.status())
expected = b"\x01\x00" * 100 + b"\x02\x00" * 100 + b"\x03\x00" * 50
check("played everything at 24 kHz", p.played == [(expected, cv.SAMPLE_RATE)], [len(a) for a, _ in p.played])
request = server.requests[0]
check("request goes to the region", request.full_url.startswith("https://westeurope.tts.speech.microsoft.com/"))
check("raw pcm requested", request.get_header("X-microsoft-outputformat") == cv.OUTPUT_FORMAT)
check("cached afterwards", wait_for(lambda: c.cached("Hallo, ich bin Robi.") is not None))
check("in the phrasebook", c.phrases() == ["Hallo, ich bin Robi."], c.phrases())

server.mode = "offline"
p.played.clear()
check("offline: from the cache", p._speak_cloud("Hallo, ich bin Robi.") and p.played[0][0] == expected)
check("offline: cache did not ask the server", len(server.requests) == 1, len(server.requests))
check("offline: new sentence goes to the emergency voice", p._speak_cloud("Etwas Neues.") is False)
check("offline: cloud pauses", not c.usable and "Pause" in c.status()["zustand"], c.status())
asked = len(server.requests)
start = time.monotonic()
check("paused: emergency voice without asking", p._speak_cloud("Noch etwas.") is False and len(server.requests) == asked)
check("paused: no waiting", time.monotonic() - start < 0.1, time.monotonic() - start)
s = c.status()
check("status counts", s["aus_cloud"] == 1 and s["aus_cache"] == 1 and s["notstimme"] == 2, s)

server.mode = "key"
c = new_cloud(server, "schluessel")
check("wrong key: emergency voice", Player(c)._speak_cloud("Hallo") is False)
check("wrong key: reported", "401" in (c.status()["fehler"] or ""), c.status())

# --- Too slow, half a download, mute -----------------------------------------------------------------
server = Server()
server.delay = 0.6
config.VOICE_CLOUD_TIMEOUT_S = 0.2
c = new_cloud(server, "langsam")
p = Player(c)
check("too slow: emergency voice speaks", p._speak_cloud("Langsamer Satz.") is False and not p.played)
check("too slow: still cached afterwards", wait_for(lambda: c.cached("Langsamer Satz.") is not None))
check("too slow: no pause", c.usable)
config.VOICE_CLOUD_TIMEOUT_S = 1.0

server = Server()
server.mode = "partial"
c = new_cloud(server, "halb")
p = Player(c)
p._speak_cloud("Abgerissen.")
check("half a download: not cached", wait_for(lambda: c.status()["laedt"] == 0) and c.cached("Abgerissen.") is None)

server = Server()
server.delay = 0.4
c = new_cloud(server, "stumm")
p = Player(c)
result = []
t = threading.Thread(target=lambda: result.append(p._speak_cloud("Wird abgebrochen.")))
t.start()
time.sleep(0.1)
p.mute()
t.join(2.0)
check("mute while waiting: cancelled, not played", result == [True] and not p.played, (result, p.played))

# --- Prefetch, warm-up, size limit -------------------------------------------------------------------
server = Server()
c = new_cloud(server, "vorab")
p = Player(c)
p.say("Ich komme gleich.")
check("say() fetches in advance", wait_for(lambda: c.cached("Ich komme gleich.") is not None))

config.SPEECH_TEST_SATZ = "Ich bin bereit."
config.VOICE_CLOUD_PRELOAD = ("SPEECH_TEST_SATZ", "GIBT_ES_NICHT")
c = new_cloud(server, "vorab")
check("warm-up list: fixed sentences, then the phrasebook", c.warm_up_texts() == ["Ich bin bereit.", "Ich komme gleich."],
      c.warm_up_texts())
c.start()
check("warm-up renders the fixed sentence", wait_for(lambda: c.cached("Ich bin bereit.") is not None))
config.VOICE_CLOUD_VOICE = "de-DE-KatjaNeural"
check("new voice: nothing cached", c.cached("Ich komme gleich.") is None)
wait_for(lambda: c._warm_thread is None)
c.start()
check("new voice: warm-up renders the phrasebook again",
      wait_for(lambda: c.cached("Ich komme gleich.") is not None and c.cached("Ich bin bereit.") is not None))
c.stop()

config.VOICE_CLOUD_CACHE_MB = 0.0011  # room for two of the 500-byte sentences
c = new_cloud(server, "voll")
for i in range(4):
    c.prefetch(f"Satz {i}.")
    wait_for(lambda i=i: c.cached(f"Satz {i}.") is not None)
    time.sleep(0.02)
check("size limit: oldest deleted", c.cached("Satz 0.") is None and c.cached("Satz 3.") is not None,
      c.status()["cache_saetze"])

for name, value in saved.items():
    setattr(config, name, value)
wait_for(lambda: not any(t.name.startswith("stimme") for t in threading.enumerate()))
shutil.rmtree(tmp, ignore_errors=True)
print("\nall passed" if not error else f"\n{error} errors")
sys.exit(1 if error else 0)
