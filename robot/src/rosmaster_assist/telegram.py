"""Send messages to the configured Telegram chat."""

from __future__ import annotations

import asyncio
import json
import logging
import os
import threading
import uuid
from collections.abc import Awaitable, Callable
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

from . import config


class TelegramError(Exception):
    """A Telegram operation could not be completed."""


log = logging.getLogger(__name__)
_notifications_paused = threading.Event()


def _credentials() -> tuple[str, str]:
    try:
        with config.TELEGRAM_SECRETS_PATH.open(encoding="utf-8") as source:
            data = json.load(source)
        if not isinstance(data, dict):
            raise ValueError("Invalid credentials")
    except FileNotFoundError:
        data = {}
    except (OSError, ValueError):
        raise TelegramError("Telegram-Konfiguration konnte nicht gelesen werden") from None

    token = os.environ.get("TELEGRAM_BOT_TOKEN") or data.get("bot_token")
    chat_id = os.environ.get("TELEGRAM_CHAT_ID") or data.get("chat_id")
    if not isinstance(token, str) or not token.strip() or not isinstance(chat_id, (str, int)):
        raise TelegramError("Telegram ist nicht eingerichtet")
    chat_id = str(chat_id).strip()
    if not chat_id or not token.strip().replace(":", "").replace("_", "").replace("-", "").isalnum():
        raise TelegramError("Telegram-Konfiguration ist ungültig")
    return token.strip(), chat_id


def send_message(text: str, *, markdown: bool = False) -> None:
    """Send text or standard Markdown to the configured chat."""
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
    token, chat_id = _credentials()
    payload = {"chat_id": chat_id, "text": text}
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


def send_notification(text: str) -> None:
    """Send a status message unless Telegram updates are paused."""
    if not _notifications_paused.is_set():
        send_message(text)


def notifications_paused() -> bool:
    return _notifications_paused.is_set()


def set_notifications_paused(paused: bool) -> None:
    if paused:
        _notifications_paused.set()
    else:
        _notifications_paused.clear()


class TelegramBot:
    """Poll the configured fixed chat and dispatch authorized commands."""

    def __init__(
        self,
        on_command: Callable[[str, str], Awaitable[str | None]],
        on_status: Callable[[], Awaitable[str]],
        on_photo: Callable[[], Awaitable[tuple[bytes, str] | None]],
    ) -> None:
        self._on_command = on_command
        self._on_status = on_status
        self._on_photo = on_photo
        self._offset = 0
        self._stop = asyncio.Event()

    async def run(self) -> None:
        try:
            token, chat_id = await asyncio.to_thread(_credentials)
        except TelegramError as exc:
            log.warning("Telegram polling is disabled: %s", exc)
            return

        while not self._stop.is_set():
            try:
                updates = await asyncio.to_thread(
                    _get_updates, token, self._offset
                )
                for update in updates:
                    update_id = update.get("update_id")
                    if isinstance(update_id, int) and update_id >= self._offset:
                        self._offset = update_id + 1
                    await self._handle_update(chat_id, update)
            except TelegramError as exc:
                log.warning("Telegram polling failed: %s", exc)
                try:
                    await asyncio.wait_for(
                        self._stop.wait(),
                        timeout=config.TELEGRAM_POLL_ERROR_DELAY_S,
                    )
                except TimeoutError:
                    pass

    async def stop(self) -> None:
        self._stop.set()

    async def _handle_update(self, chat_id: str, update: dict) -> None:
        message = update.get("message")
        if not isinstance(message, dict):
            return
        chat = message.get("chat")
        if not isinstance(chat, dict):
            return
        if str(chat.get("id")) != chat_id:
            return
        text = message.get("text")
        if not isinstance(text, str):
            return

        command = text.strip().split(maxsplit=1)
        name = command[0].split("@", 1)[0].lower()
        args = command[1].strip() if len(command) == 2 else ""

        try:
            if name == "/pause":
                set_notifications_paused(True)
                reply = "Telegram-Meldungen pausiert."
            elif name == "/resume":
                set_notifications_paused(False)
                reply = "Telegram-Meldungen fortgesetzt."
            elif name == "/status":
                reply = await self._on_status()
            elif name == "/photo":
                photo = await self._on_photo()
                if photo is None:
                    reply = "Noch kein aktuelles Kamerabild."
                else:
                    await asyncio.to_thread(send_photo, photo[0], photo[1])
                    return
            elif name == "/help":
                reply = (
                    "Befehle: /status, /photo, /pause, /resume, /stop, "
                    "/follow_pause, /follow_resume, /follow_stop, "
                    "/play <YouTube-Link>, /music_pause, /music_stop, /music_status"
                )
            else:
                reply = await self._on_command(name, args)
            if reply:
                await asyncio.to_thread(send_message, reply)
        except TelegramError as exc:
            await asyncio.to_thread(send_message, str(exc))
        except Exception:
            log.exception("Telegram command failed: %s", name)
            await asyncio.to_thread(send_message, "Der Befehl konnte nicht ausgeführt werden.")


def _get_updates(token: str, offset: int) -> list[dict]:
    payload = {
        "offset": offset,
        "timeout": config.TELEGRAM_POLL_TIMEOUT_S,
        "allowed_updates": ["message"],
    }
    request = Request(
        f"https://api.telegram.org/bot{token}/getUpdates",
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urlopen(
            request,
            timeout=config.TELEGRAM_POLL_TIMEOUT_S + config.TELEGRAM_TIMEOUT_S,
        ) as response:
            result = json.load(response)
    except HTTPError as exc:
        raise TelegramError(f"Telegram hat die Abfrage abgelehnt (HTTP {exc.code})") from None
    except (URLError, OSError, ValueError):
        raise TelegramError("Telegram ist nicht erreichbar") from None
    if not isinstance(result, dict) or result.get("ok") is not True:
        raise TelegramError("Telegram hat die Abfrage abgelehnt")
    updates = result.get("result")
    return updates if isinstance(updates, list) else []


def send_photo(data: bytes, mime: str = "image/jpeg") -> None:
    """Send one JPEG or PNG frame to the configured chat."""
    if not isinstance(data, bytes) or not data:
        raise TelegramError("Bild ist leer")
    if mime not in ("image/jpeg", "image/png"):
        mime = "image/jpeg"
    token, chat_id = _credentials()
    boundary = "----rosmaster-" + uuid.uuid4().hex
    fields = (
        f"--{boundary}\r\n"
        "Content-Disposition: form-data; name=\"chat_id\"\r\n\r\n"
        f"{chat_id}\r\n"
        f"--{boundary}\r\n"
        "Content-Disposition: form-data; name=\"photo\"; filename=\"camera.jpg\"\r\n"
        f"Content-Type: {mime}\r\n\r\n"
    ).encode("utf-8")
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