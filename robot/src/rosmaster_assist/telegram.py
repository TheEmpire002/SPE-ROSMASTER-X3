"""Send messages to the configured Telegram chat."""

from __future__ import annotations

import asyncio
import json
import logging
import os
import threading
import time
import uuid
from collections import deque
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

from . import config

log = logging.getLogger(__name__)


class TelegramError(Exception):
    """A message could not be sent."""


_state_lock = threading.RLock()

# chat mirror: what the bot sent and read since the server started
_log_lock = threading.Lock()
_log: deque[dict] = deque(maxlen=config.TELEGRAM_CHAT_LOG_SIZE)
_log_next_id = 1
# --mock without credentials: messages only land in the mirror
_simulated = False
_info_lock = threading.Lock()
_info: dict = {}
_info_asked = float("-inf")


def _remember(sender: str, text: str, *, name: str | None = None,
              image: bytes | None = None, mime: str | None = None, simulated: bool = False) -> None:
    global _log_next_id
    with _log_lock:
        _log.append({
            "id": _log_next_id, "zeit": time.time(), "von": sender, "name": name,
            "text": text, "simuliert": simulated,
            "_bild": image, "_mime": mime,
        })
        _log_next_id += 1


def chat_log(after: int = 0) -> list[dict]:
    """Mirrored messages newer than the id `after`, oldest first."""
    with _log_lock:
        entries = [entry for entry in _log if entry["id"] > after]
    return [
        {**{key: value for key, value in entry.items() if not key.startswith("_")},
         "bild": f"/telegram/bild/{entry['id']}" if entry["_bild"] else None}
        for entry in entries
    ]


def latest_id() -> int:
    """Id of the newest mirrored message, 0 when there is none yet."""
    with _log_lock:
        return _log_next_id - 1


def chat_image(entry_id: int) -> tuple[bytes, str] | None:
    """Image of a mirrored message, None once it dropped out of the log."""
    with _log_lock:
        for entry in _log:
            if entry["id"] == entry_id and entry["_bild"]:
                return entry["_bild"], entry["_mime"]
    return None


def set_simulated(simulated: bool) -> None:
    """Without credentials, record messages in the mirror instead of failing."""
    global _simulated
    _simulated = bool(simulated)


def is_simulated() -> bool:
    return _simulated and not is_configured()


def is_configured() -> bool:
    try:
        _credentials()
        return True
    except TelegramError:
        return False


def _target() -> tuple[str, str] | None:
    # none means: simulate, the message only goes into the mirror
    try:
        return _credentials()
    except TelegramError:
        if _simulated:
            return None
        raise


def chat_info() -> dict:
    """Bot and chat names for the mirror; asked once, then cached."""
    global _info, _info_asked
    with _info_lock:
        if _info or time.monotonic() - _info_asked < config.TELEGRAM_INFO_RETRY_S:
            return dict(_info)
        _info_asked = time.monotonic()
        try:
            _, chat_id = _credentials()
            bot = _request("getMe", {}).get("result")
            chat = _request("getChat", {"chat_id": chat_id}).get("result")
        except TelegramError:
            return {}
        bot = bot if isinstance(bot, dict) else {}
        chat = chat if isinstance(chat, dict) else {}
        names = (chat.get("title"), " ".join(filter(None, (chat.get("first_name"), chat.get("last_name")))))
        _info = {
            "bot": bot.get("first_name") if isinstance(bot.get("first_name"), str) else None,
            "bot_benutzer": bot.get("username") if isinstance(bot.get("username"), str) else None,
            "chat": next((name for name in names if isinstance(name, str) and name), None),
            "gruppe": chat.get("type") in ("group", "supergroup"),
        }
        return dict(_info)


def _read_state() -> dict:
    try:
        with config.TELEGRAM_STATE_PATH.open(encoding="utf-8") as source:
            data = json.load(source)
        if (not isinstance(data, dict) or not isinstance(data.get("paused"), bool)
                or not isinstance(data.get("offset"), int) or data["offset"] < 0):
            raise ValueError("Invalid Telegram state")
        return data
    except FileNotFoundError:
        return {"paused": False, "offset": 0}
    except (OSError, ValueError):
        raise TelegramError("Telegram-Zustand konnte nicht gelesen werden") from None


def _write_state(state: dict) -> None:
    path = config.TELEGRAM_STATE_PATH
    temporary = path.with_suffix(".tmp")
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary.write_text(json.dumps(state), encoding="utf-8")
        os.replace(temporary, path)
    except OSError:
        raise TelegramError("Telegram-Zustand konnte nicht gespeichert werden") from None


def _secret_data() -> dict:
    try:
        with config.TELEGRAM_SECRETS_PATH.open(encoding="utf-8") as source:
            data = json.load(source)
        if not isinstance(data, dict):
            raise ValueError("Invalid credentials")
    except FileNotFoundError:
        data = {}
    except (OSError, ValueError):
        raise TelegramError("Telegram-Konfiguration konnte nicht gelesen werden") from None
    return data


def _credentials() -> tuple[str, str]:
    data = _secret_data()
    token = os.environ.get("TELEGRAM_BOT_TOKEN") or data.get("bot_token")
    chat_id = os.environ.get("TELEGRAM_CHAT_ID") or data.get("chat_id")
    if not isinstance(token, str) or not token.strip() or not isinstance(chat_id, (str, int)):
        raise TelegramError("Telegram ist nicht eingerichtet")
    chat_id = str(chat_id).strip()
    if not chat_id or not token.strip().replace(":", "").replace("_", "").replace("-", "").isalnum():
        raise TelegramError("Telegram-Konfiguration ist ungültig")
    return token.strip(), chat_id


def _allowed_users() -> set[int]:
    configured = os.environ.get("TELEGRAM_ALLOWED_USER_IDS")
    values = ([value for value in configured.split(",") if value.strip()]
              if configured is not None else _secret_data().get("allowed_user_ids", []))
    if not isinstance(values, list):
        raise TelegramError("Telegram-Benutzerliste ist ungültig")
    try:
        if any(isinstance(value, bool) or not str(value).strip().isdigit() for value in values):
            raise ValueError("Invalid user ID")
        return {int(value) for value in values if int(value) > 0}
    except (TypeError, ValueError):
        raise TelegramError("Telegram-Benutzerliste ist ungültig") from None


def send_message(text: str, *, markdown: bool = False) -> None:
    """Send text or standard Markdown to the configured chat unless paused."""
    with _state_lock:
        if _read_state()["paused"]:
            raise TelegramError("Telegram-Nachrichten sind pausiert")
        _send_message(text, markdown=markdown)


def _send_message(text: str, *, markdown: bool = False) -> None:
    if not isinstance(text, str) or not text.strip():
        raise TelegramError("Nachricht ist leer")
    if not isinstance(markdown, bool):
        raise TelegramError("Ungültiges Nachrichtenformat")
    try:
        length = len(text.encode("utf-16-le")) // 2
    except UnicodeError:
        raise TelegramError("Nachricht enthält ungültige Zeichen") from None
    if length > config.TELEGRAM_MAX_MESSAGE_UTF16:
        raise TelegramError(f"Nachricht ist zu lang (höchstens {config.TELEGRAM_MAX_MESSAGE_UTF16} Zeichen)")
    payload = {"text": text}
    if markdown:
        try:
            from telegramify_markdown import convert
        except ImportError:
            raise TelegramError("Markdown-Unterstützung fehlt auf dem Roboter") from None
        rendered, entities = convert(text)
        if not rendered.strip():
            raise TelegramError("Nachricht ist leer")
        if len(rendered.encode("utf-16-le")) // 2 > config.TELEGRAM_MAX_MESSAGE_UTF16:
            raise TelegramError(f"Nachricht ist zu lang (höchstens {config.TELEGRAM_MAX_MESSAGE_UTF16} Zeichen)")
        payload["text"] = rendered
        payload["entities"] = [entity.to_dict() for entity in entities]
    target = _target()
    if target is None:
        _remember("robi", payload["text"], simulated=True)
        return
    token, payload["chat_id"] = target
    request = Request(
        f"https://api.telegram.org/bot{token}/sendMessage",
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urlopen(request, timeout=config.TELEGRAM_TIMEOUT_S) as response:
            result = json.load(response)
        if not isinstance(result, dict) or result.get("ok") is not True:
            raise TelegramError("Telegram hat die Nachricht abgelehnt")
    except HTTPError as exc:
        raise TelegramError(f"Telegram hat die Nachricht abgelehnt (HTTP {exc.code})") from None
    except (URLError, OSError, ValueError):
        raise TelegramError("Telegram ist nicht erreichbar") from None
    _remember("robi", payload["text"])


def _request(method: str, payload: dict) -> dict:
    token, _ = _credentials()
    request = Request(
        f"https://api.telegram.org/bot{token}/{method}",
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"}, method="POST",
    )
    try:
        with urlopen(request, timeout=config.TELEGRAM_TIMEOUT_S) as response:
            data = json.load(response)
        if not isinstance(data, dict) or data.get("ok") is not True:
            raise TelegramError("Telegram hat die Anfrage abgelehnt")
        return data
    except HTTPError as exc:
        raise TelegramError(f"Telegram hat die Anfrage abgelehnt (HTTP {exc.code})") from None
    except (URLError, OSError, ValueError):
        raise TelegramError("Telegram ist nicht erreichbar") from None


class CommandService:
    """Poll commands on a background thread without affecting robot control."""

    def __init__(self) -> None:
        self._stop = threading.Event()
        self._loop = None
        self._on_command = None
        self._on_status = None
        self._on_photo = None
        self._thread: threading.Thread | None = None
        self._username: str | None = None
        self._bot_id: str | None = None

    def set_handlers(self, loop, on_command, on_status, on_photo) -> None:
        self._loop = loop
        self._on_command = on_command
        self._on_status = on_status
        self._on_photo = on_photo

    def _run_async(self, coroutine):
        if self._loop is None:
            raise TelegramError("Telegram-Befehle sind nicht bereit")
        future = asyncio.run_coroutine_threadsafe(coroutine, self._loop)
        return future.result(timeout=10.0)

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._poll_forever, name="telegram-commands", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=config.TELEGRAM_TIMEOUT_S + 1.0)
            if not self._thread.is_alive():
                self._thread = None

    def _poll_forever(self) -> None:
        last_error = None
        while not self._stop.is_set():
            try:
                allowed = _allowed_users()
                if allowed:
                    self._poll()
                    last_error = None
                elif last_error != "no users":
                    log.warning("Telegram commands disabled: allowed_user_ids is empty")
                    last_error = "no users"
            except TelegramError as exc:
                if str(exc) != last_error:
                    log.warning("Telegram commands unavailable: %s", exc)
                    last_error = str(exc)
            except Exception:
                if last_error != "unexpected":
                    log.warning("Telegram commands unavailable due to an unexpected error")
                    last_error = "unexpected"
            self._stop.wait(config.TELEGRAM_COMMAND_POLL_S)

    def _poll(self) -> None:
        token, chat_id = _credentials()
        allowed = _allowed_users()
        if not allowed:
            return
        bot_id = token.split(":", 1)[0]
        if self._bot_id != bot_id:
            self._username = None
        if self._username is None:
            bot = _request("getMe", {}).get("result")
            if not isinstance(bot, dict) or not isinstance(bot.get("username"), str):
                raise TelegramError("Telegram-Botname konnte nicht gelesen werden")
            self._username = bot["username"].lower()
            self._bot_id = bot_id
        if self._stop.is_set():
            return
        with _state_lock:
            state = _read_state()
            offset = state["offset"] if state.get("bot_id") == bot_id else 0
        updates = _request("getUpdates", {"offset": offset, "timeout": 0, "allowed_updates": ["message"]}).get("result")
        if not isinstance(updates, list):
            raise TelegramError("Telegram-Befehle konnten nicht gelesen werden")
        for update in updates:
            if self._stop.is_set():
                break
            self._handle_update(update, bot_id, chat_id, allowed)

    def _handle_update(self, update: object, bot_id: str, chat_id: str, allowed: set[int]) -> None:
        if not isinstance(update, dict) or type(update.get("update_id")) is not int or update["update_id"] < 0:
            return
        message = update.get("message")
        message = message if isinstance(message, dict) else {}
        chat = message.get("chat") if isinstance(message.get("chat"), dict) else {}
        sender = message.get("from") if isinstance(message.get("from"), dict) else {}
        text = message.get("text")
        parts = text.strip().split(maxsplit=1) if isinstance(text, str) and text.strip() else []
        command = parts[0] if parts else ""
        args = parts[1].strip() if len(parts) == 2 else ""
        name, separator, addressed_to = command.partition("@")
        authorized = (str(chat.get("id")) == chat_id and type(sender.get("id")) is int
                      and sender["id"] in allowed and not sender.get("is_bot")
                      and (not separator or addressed_to.lower() == self._username))
        response = None
        with _state_lock:
            state = _read_state()
            previous_offset = state["offset"] if state.get("bot_id") == bot_id else 0
            if update["update_id"] < previous_offset:
                return
            state["bot_id"] = bot_id
            state["offset"] = update["update_id"] + 1
            if authorized and name == config.TELEGRAM_PAUSE_COMMAND:
                state["paused"] = True
                response = "Telegram-Nachrichten pausiert. Mit /resume wieder aktivieren."
            elif authorized and name == config.TELEGRAM_RESUME_COMMAND:
                state["paused"] = False
                response = "Telegram-Nachrichten wieder aktiviert."
            elif authorized and name == config.TELEGRAM_STATUS_COMMAND:
                response = None
            _write_state(state)
        # the mirror shows what people wrote in the chat, commands included
        if str(chat.get("id")) == chat_id and isinstance(text, str) and text.strip():
            author = sender.get("first_name") or sender.get("username")
            _remember("mensch", text, name=author if isinstance(author, str) else None)
        if authorized and response is None:
            try:
                if name == "/help":
                    response = (
                        "Befehle: /status, /photo, /map, /pause, /resume, /stop, "
                        "/follow, /follow_pause, /follow_resume, /follow_stop, "
                        "/play <YouTube-Link>, /music_pause, /music_resume, "
                        "/music_stop, /music_status"
                    )
                elif name == "/status" and self._on_status is not None:
                    response = self._run_async(self._on_status())
                elif name == "/photo" and self._on_photo is not None:
                    photo = self._run_async(self._on_photo())
                    if photo is None:
                        response = "Noch kein aktuelles Kamerabild."
                    else:
                        send_photo(photo[0], photo[1])
                elif name.startswith("/") and self._on_command is not None:
                    response = self._run_async(self._on_command(name, args))
                    # image results (e.g. /map) come as (bytes, mime, caption)
                    if isinstance(response, tuple):
                        data, mime, caption = response
                        send_photo(data, mime, caption=caption)
                        response = None
            except TelegramError as exc:
                response = str(exc)
            except Exception:
                log.exception("Telegram command failed: %s", name)
                response = "Der Befehl konnte nicht ausgeführt werden."
        if response is not None:
            try:
                _send_message(response)
            except TelegramError as exc:
                log.warning("Telegram command confirmation failed: %s", exc)


def send_notification(text: str) -> None:
    """Send an automatic status message unless Telegram is paused."""
    with _state_lock:
        if _read_state()["paused"]:
            return
        _send_message(text)


def notifications_paused() -> bool:
    with _state_lock:
        return _read_state()["paused"]


def set_notifications_paused(paused: bool) -> None:
    with _state_lock:
        state = _read_state()
        state["paused"] = bool(paused)
        _write_state(state)


def send_photo(data: bytes, mime: str = "image/jpeg", *, caption: str | None = None) -> None:
    """Send one JPEG or PNG image to the configured chat."""
    if not isinstance(data, bytes) or not data:
        raise TelegramError("Bild ist leer")
    if mime not in ("image/jpeg", "image/png"):
        mime = "image/jpeg"
    caption = caption[:config.TELEGRAM_MAX_CAPTION] if caption else None
    target = _target()
    if target is None:
        _remember("robi", caption or "", image=data, mime=mime, simulated=True)
        return
    token, chat_id = target
    boundary = "----rosmaster-" + uuid.uuid4().hex
    filename = "bild.png" if mime == "image/png" else "bild.jpg"
    fields = (
        f"--{boundary}\r\n"
        "Content-Disposition: form-data; name=\"chat_id\"\r\n\r\n"
        f"{chat_id}\r\n"
    )
    if caption:
        fields += (
            f"--{boundary}\r\n"
            "Content-Disposition: form-data; name=\"caption\"\r\n\r\n"
            f"{caption}\r\n"
        )
    fields = (fields + (
        f"--{boundary}\r\n"
        f"Content-Disposition: form-data; name=\"photo\"; filename=\"{filename}\"\r\n"
        f"Content-Type: {mime}\r\n\r\n"
    )).encode("utf-8")
    body = fields + data + f"\r\n--{boundary}--\r\n".encode("ascii")
    request = Request(
        f"https://api.telegram.org/bot{token}/sendPhoto",
        data=body,
        headers={"Content-Type": f"multipart/form-data; boundary={boundary}"},
        method="POST",
    )
    try:
        with urlopen(request, timeout=config.TELEGRAM_TIMEOUT_S) as response:
            result = json.load(response)
        if not isinstance(result, dict) or result.get("ok") is not True:
            raise TelegramError("Telegram hat das Foto abgelehnt")
    except HTTPError as exc:
        raise TelegramError(f"Telegram hat das Foto abgelehnt (HTTP {exc.code})") from None
    except (URLError, OSError, ValueError):
        raise TelegramError("Telegram ist nicht erreichbar") from None
    _remember("robi", caption or "", image=data, mime=mime)
