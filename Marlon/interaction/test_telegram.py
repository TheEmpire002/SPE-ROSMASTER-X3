"""Tests for Telegram message delivery without network access."""

import asyncio
import io
import json
import pathlib
import sys
import tempfile
import threading
import unittest
import unittest.mock
from unittest.mock import patch
from urllib.error import HTTPError, URLError

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "robot" / "src"))

from rosmaster_assist import telegram  # noqa: E402


class TelegramTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        state = patch.object(telegram.config, "TELEGRAM_STATE_PATH", pathlib.Path(self.directory.name) / "state.json")
        state.start()
        self.addCleanup(state.stop)
        self.environment = patch.dict("os.environ", {"TELEGRAM_BOT_TOKEN": "123:secret", "TELEGRAM_CHAT_ID": "-42"})
        self.environment.start()
        self.addCleanup(self.environment.stop)
        self.secrets = patch.object(telegram.config, "TELEGRAM_SECRETS_PATH", pathlib.Path("does-not-exist.json"))
        self.secrets.start()
        self.addCleanup(self.secrets.stop)

    @patch("rosmaster_assist.telegram.urlopen")
    def test_plain_text_request(self, open_url):
        open_url.return_value.__enter__.return_value = io.BytesIO(b'{"ok": true}')
        telegram.send_message("Hallo")
        request = open_url.call_args.args[0]
        self.assertEqual(json.loads(request.data), {"chat_id": "-42", "text": "Hallo"})
        self.assertEqual(open_url.call_args.kwargs["timeout"], telegram.config.TELEGRAM_TIMEOUT_S)

    @patch("rosmaster_assist.telegram.urlopen")
    def test_markdown_is_converted_to_telegram_entities(self, open_url):
        open_url.return_value.__enter__.return_value = io.BytesIO(b'{"ok": true}')
        telegram.send_message("**Hallo** Welt.", markdown=True)
        data = json.loads(open_url.call_args.args[0].data)
        self.assertEqual(data["text"], "Hallo Welt.")
        self.assertEqual(data["entities"][0]["type"], "bold")
        self.assertNotIn("parse_mode", data)

    @patch("rosmaster_assist.telegram.urlopen")
    def test_invalid_messages_do_not_contact_telegram(self, open_url):
        for text in ("", "  ", "x" * 4097, "\U0001f600" * 2049, "\ud800"):
            with self.subTest(text=text[:5]), self.assertRaises(telegram.TelegramError):
                telegram.send_message(text)
        open_url.assert_not_called()

    @patch("rosmaster_assist.telegram.urlopen")
    def test_errors_do_not_expose_token(self, open_url):
        for error in (URLError("123:secret"), HTTPError("https://123:secret", 401, "bad", {}, None)):
            open_url.side_effect = error
            with self.assertRaises(telegram.TelegramError) as raised:
                telegram.send_message("Hallo")
            self.assertNotIn("123:secret", str(raised.exception))

    def test_missing_credentials(self):
        with patch.dict("os.environ", {}, clear=True), self.assertRaises(telegram.TelegramError):
            telegram.send_message("Hallo")

    def test_allowed_users_are_explicit_and_validated(self):
        with patch.dict("os.environ", {"TELEGRAM_ALLOWED_USER_IDS": "123, 456"}):
            self.assertEqual(telegram._allowed_users(), {123, 456})
        with patch.dict("os.environ", {"TELEGRAM_ALLOWED_USER_IDS": ""}):
            self.assertEqual(telegram._allowed_users(), set())
        with patch.dict("os.environ", {"TELEGRAM_ALLOWED_USER_IDS": "123,invalid"}):
            with self.assertRaises(telegram.TelegramError):
                telegram._allowed_users()

    @patch("rosmaster_assist.telegram.urlopen")
    def test_paused_messages_are_not_sent(self, open_url):
        telegram._write_state({"paused": True, "offset": 12})
        with self.assertRaisesRegex(telegram.TelegramError, "pausiert"):
            telegram.send_message("Hallo")
        open_url.assert_not_called()
        self.assertEqual(telegram._read_state(), {"paused": True, "offset": 12})

    @patch("rosmaster_assist.telegram.urlopen")
    def test_invalid_state_does_not_send(self, open_url):
        telegram.config.TELEGRAM_STATE_PATH.write_text("invalid", encoding="utf-8")
        with self.assertRaises(telegram.TelegramError):
            telegram.send_message("Hallo")
        open_url.assert_not_called()

    def test_credentials_file_and_environment_override(self):
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / "secrets.json"
            path.write_text(json.dumps({"bot_token": "123:file", "chat_id": -99}), encoding="utf-8")
            with patch.object(telegram.config, "TELEGRAM_SECRETS_PATH", path):
                with patch.dict("os.environ", {}, clear=True):
                    self.assertEqual(telegram._credentials(), ("123:file", "-99"))
                self.assertEqual(telegram._credentials(), ("123:secret", "-42"))


class TelegramCommandTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        state = patch.object(telegram.config, "TELEGRAM_STATE_PATH", pathlib.Path(self.directory.name) / "state.json")
        state.start()
        self.addCleanup(state.stop)
        self.service = telegram.CommandService()
        self.service._username = "testbot"

    @staticmethod
    def update(number, text, chat=-42, user=123, is_bot=False):
        return {"update_id": number, "message": {
            "chat": {"id": chat}, "from": {"id": user, "is_bot": is_bot}, "text": text,
        }}

    @patch("rosmaster_assist.telegram._send_message")
    def test_authorized_commands_persist_and_reply_while_paused(self, send):
        self.service._handle_update(self.update(1, "/pause@testbot"), "555", "-42", {123})
        self.assertTrue(telegram._read_state()["paused"])
        with self.assertRaisesRegex(telegram.TelegramError, "pausiert"):
            telegram.send_message("Hallo")
        # the server provides the status text, here a stand-in
        self.service._on_status = lambda: None
        with patch.object(self.service, "_run_async", return_value="Meldungen pausiert."):
            self.service._handle_update(self.update(2, "/status"), "555", "-42", {123})
        self.assertIn("pausiert", send.call_args.args[0])
        self.service._handle_update(self.update(3, "/resume"), "555", "-42", {123})
        self.assertFalse(telegram._read_state()["paused"])
        self.assertEqual(telegram._read_state()["offset"], 4)
        self.assertEqual(send.call_count, 3)
        self.service._handle_update(self.update(1, "/pause"), "555", "-42", {123})
        self.assertFalse(telegram._read_state()["paused"])

    @patch("rosmaster_assist.telegram._send_message")
    def test_other_users_chats_bots_and_bot_mentions_are_ignored(self, send):
        updates = [self.update(1, "/pause", user=456), self.update(2, "/pause", chat=-99),
                   self.update(3, "/pause@otherbot"), self.update(4, "/pause", is_bot=True)]
        for update in updates:
            self.service._handle_update(update, "555", "-42", {123})
        self.assertFalse(telegram._read_state()["paused"])
        self.assertEqual(telegram._read_state()["offset"], 5)
        send.assert_not_called()

    @patch("rosmaster_assist.telegram._send_message")
    @patch("rosmaster_assist.telegram._request")
    def test_poll_uses_allowlist_and_persists_offset(self, request, send):
        request.side_effect = [
            {"result": {"username": "TestBot"}},
            {"result": [self.update(23, "/pause")]},
            {"result": []},
        ]
        with patch("rosmaster_assist.telegram._credentials", return_value=("555:secret", "-42")):
            with patch("rosmaster_assist.telegram._allowed_users", return_value={123}):
                self.service._poll()
                self.service._poll()
        self.assertEqual(request.call_args.args, ("getUpdates", {
            "offset": 24, "timeout": 0, "allowed_updates": ["message"],
        }))
        self.assertTrue(telegram._read_state()["paused"])
        send.assert_called_once()

    @patch("rosmaster_assist.telegram._request")
    def test_no_allowed_users_does_not_consume_updates(self, request):
        with patch("rosmaster_assist.telegram._credentials", return_value=("555:secret", "-42")):
            with patch("rosmaster_assist.telegram._allowed_users", return_value=set()):
                self.service._poll()
        request.assert_not_called()

    @patch("rosmaster_assist.telegram._send_message")
    @patch("rosmaster_assist.telegram.send_photo")
    def test_image_results_are_sent_as_photo(self, photo, send):
        # /map and similar commands return (bytes, mime, caption) instead of text
        self.service._on_command = lambda name, args: None
        with patch.object(self.service, "_run_async", return_value=(b"png", "image/png", "Karte")):
            self.service._handle_update(self.update(1, "/map"), "555", "-42", {123})
        photo.assert_called_once_with(b"png", "image/png", caption="Karte")
        send.assert_not_called()

    @patch("rosmaster_assist.telegram._send_message")
    def test_help_lists_new_commands(self, send):
        self.service._handle_update(self.update(1, "/help"), "555", "-42", {123})
        for command in ("/follow", "/map", "/music_resume"):
            self.assertIn(command, send.call_args.args[0])

    def test_receiver_runs_and_stops_in_background(self):
        polled = threading.Event()
        with patch("rosmaster_assist.telegram._allowed_users", return_value={123}):
            with patch.object(self.service, "_poll", side_effect=polled.set):
                self.service.start()
                try:
                    self.assertTrue(polled.wait(2.0))
                finally:
                    self.service.stop()
        self.assertIsNone(self.service._thread)


class TelegramEndpointTests(unittest.TestCase):
    def test_endpoint_validates_and_runs_sender(self):
        from rosmaster_assist.api.server import create_app
        from rosmaster_assist.drive import MockDriver

        app = create_app(MockDriver(), use_mock_camera=True)
        # the mock app simulates telegram without credentials, the other tests must not
        self.addCleanup(telegram.set_simulated, False)

        async def post(body, content_type=b"application/json"):
            messages = []
            received = False

            async def receive():
                nonlocal received
                if received:
                    return {"type": "http.disconnect"}
                received = True
                return {"type": "http.request", "body": body, "more_body": False}

            async def send(message):
                messages.append(message)

            await app({"type": "http", "asgi": {"version": "3.0"}, "http_version": "1.1",
                       "method": "POST", "scheme": "http", "path": "/telegram/send",
                       "raw_path": b"/telegram/send", "query_string": b"",
                       "headers": [(b"content-type", content_type)],
                       "client": ("127.0.0.1", 1234), "server": ("localhost", 8000)}, receive, send)
            return messages[0]["status"], json.loads(messages[1]["body"])

        with patch("rosmaster_assist.telegram.send_message") as send_message:
            self.assertEqual(asyncio.run(post(b'{"text":"hello","markdown":true}')), (200, {"ok": True}))
            send_message.assert_called_once_with("hello", markdown=True)
            self.assertEqual(asyncio.run(post(b'{"text":"hello","markdown":"yes"}'))[0], 400)
            self.assertEqual(asyncio.run(post(b'not json'))[0], 400)
            self.assertEqual(asyncio.run(post(b'{"text":"hello"}', b"text/plain"))[0], 415)
            send_message.assert_called_once()
            send_message.side_effect = telegram.TelegramError("Telegram ist nicht erreichbar")
            status, body = asyncio.run(post(b'{"text":"hello"}'))
            self.assertEqual((status, body), (400, {"fehler": "Telegram ist nicht erreichbar"}))


class TelegramNotificationTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.state = pathlib.Path(self.directory.name) / "telegram-state.json"
        self.state_patch = patch.object(telegram.config, "TELEGRAM_STATE_PATH", self.state)
        self.state_patch.start()
        telegram.set_notifications_paused(False)

    def tearDown(self):
        telegram.set_notifications_paused(False)
        self.state_patch.stop()
        self.directory.cleanup()

    def test_notification_gate_and_persisted_pause(self):
        with patch("rosmaster_assist.telegram._send_message") as send_message:
            telegram.set_notifications_paused(True)
            telegram.send_notification("Status")
            send_message.assert_not_called()
            self.assertTrue(telegram.notifications_paused())

            telegram.set_notifications_paused(False)
            telegram.send_notification("Status")
            send_message.assert_called_once_with("Status")
            self.assertFalse(telegram.notifications_paused())

    def test_command_service_pause_and_resume(self):
        service = telegram.CommandService()
        pause_update = {
            "update_id": 7,
            "message": {
                "chat": {"id": -42},
                "from": {"id": 99},
                "text": "/pause",
            },
        }
        with patch("rosmaster_assist.telegram._send_message"):
            service._handle_update(pause_update, "123", "-42", {99})
        self.assertTrue(telegram.notifications_paused())

        resume_update = {
            "update_id": 8,
            "message": {
                "chat": {"id": -42},
                "from": {"id": 99},
                "text": "/resume",
            },
        }
        with patch("rosmaster_assist.telegram._send_message"):
            service._handle_update(resume_update, "123", "-42", {99})
        self.assertFalse(telegram.notifications_paused())

    def test_authorized_user_is_required(self):
        service = telegram.CommandService()
        update = {
            "update_id": 8,
            "message": {
                "chat": {"id": -42},
                "from": {"id": 100},
                "text": "/stop",
            },
        }
        with patch("rosmaster_assist.telegram._send_message") as send_message:
            service._handle_update(update, "123", "-42", {99})
            send_message.assert_not_called()


class TelegramPhotoTests(unittest.TestCase):
    @patch("rosmaster_assist.telegram.urlopen")
    def test_photo_caption_and_png_filename(self, open_url):
        open_url.return_value.__enter__.return_value = io.BytesIO(b'{"ok": true}')
        with patch("rosmaster_assist.telegram._credentials", return_value=("555:secret", "-42")):
            telegram.send_photo(b"\x89PNG", "image/png", caption="Karte")
        body = open_url.call_args.args[0].data
        self.assertIn(b'name="caption"\r\n\r\nKarte\r\n', body)
        self.assertIn(b'filename="bild.png"', body)


class ChatMirrorTests(unittest.TestCase):
    """The presenter page shows what the bot sent and read since the start."""

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        for name, value in (
            ("TELEGRAM_STATE_PATH", pathlib.Path(self.directory.name) / "state.json"),
            ("TELEGRAM_SECRETS_PATH", pathlib.Path("does-not-exist.json")),
        ):
            patcher = patch.object(telegram.config, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        log = patch.object(telegram, "_log", telegram.deque(maxlen=3))
        log.start()
        self.addCleanup(log.stop)
        self.addCleanup(telegram.set_simulated, False)
        environment = patch.dict("os.environ", {"TELEGRAM_BOT_TOKEN": "123:secret", "TELEGRAM_CHAT_ID": "-42"})
        environment.start()
        self.addCleanup(environment.stop)

    @patch("rosmaster_assist.telegram.urlopen")
    def test_sent_text_and_photo_are_mirrored(self, open_url):
        open_url.side_effect = lambda *args, **kwargs: unittest.mock.MagicMock(
            __enter__=lambda self: io.BytesIO(b'{"ok": true}'))
        before = telegram.latest_id()
        telegram.send_message("Hallo")
        telegram.send_photo(b"\x89PNG", "image/png", caption="Karte")
        entries = telegram.chat_log(before)
        self.assertEqual([(e["von"], e["text"]) for e in entries], [("robi", "Hallo"), ("robi", "Karte")])
        self.assertIsNone(entries[0]["bild"])
        self.assertEqual(entries[1]["bild"], f"/telegram/bild/{entries[1]['id']}")
        self.assertEqual(telegram.chat_image(entries[1]["id"]), (b"\x89PNG", "image/png"))
        self.assertFalse(any(key.startswith("_") for key in entries[1]))

    @patch("rosmaster_assist.telegram.urlopen")
    def test_failed_sends_are_not_mirrored(self, open_url):
        open_url.side_effect = URLError("offline")
        before = telegram.latest_id()
        with self.assertRaises(telegram.TelegramError):
            telegram.send_message("Hallo")
        self.assertEqual(telegram.chat_log(before), [])

    @patch("rosmaster_assist.telegram._send_message")
    def test_messages_of_the_chat_are_mirrored_with_sender_name(self, send):
        service = telegram.CommandService()
        service._username = "testbot"
        before = telegram.latest_id()
        for number, chat in ((1, -42), (2, -7)):
            service._handle_update({"update_id": number, "message": {
                "chat": {"id": chat}, "from": {"id": 5, "is_bot": False, "first_name": "Lea"},
                "text": "/help"}}, "555", "-42", {123})
        self.assertEqual([(e["von"], e["name"], e["text"]) for e in telegram.chat_log(before)],
                         [("mensch", "Lea", "/help")])

    def test_old_entries_drop_out_with_their_images(self):
        telegram.set_simulated(True)
        with patch.dict("os.environ", {}, clear=True):
            self.assertTrue(telegram.is_simulated())
            first = telegram.latest_id() + 1
            telegram.send_photo(b"jpg", caption=None)
            for text in ("a", "b", "c"):
                telegram.send_message(text)
        self.assertIsNone(telegram.chat_image(first))
        entries = telegram.chat_log(first - 1)
        self.assertEqual([e["text"] for e in entries], ["a", "b", "c"])
        self.assertTrue(all(e["simuliert"] for e in entries))

    @patch("rosmaster_assist.telegram.urlopen")
    def test_simulation_only_steps_in_without_credentials(self, open_url):
        open_url.return_value.__enter__.return_value = io.BytesIO(b'{"ok": true}')
        telegram.set_simulated(True)
        self.assertFalse(telegram.is_simulated())
        telegram.send_message("echt")
        open_url.assert_called_once()
        self.assertFalse(telegram.chat_log(telegram.latest_id() - 1)[0]["simuliert"])


class MapImageTests(unittest.TestCase):
    def test_person_marker_lands_on_its_map_point(self):
        import numpy as np
        from rosmaster_assist.mapping import map_image
        from rosmaster_assist.mapping.occ_map import OccupancyMap

        grid = np.zeros((40, 60), np.int8)
        occ_map = OccupancyMap(grid, 0.05, (0.0, 0.0))
        captured = {}
        with patch.object(map_image, "encode_png", side_effect=lambda image: captured.setdefault("img", image)):
            map_image.render_png(occ_map, person=(1.0, 0.5))
        image = captured["img"]
        scale = image.shape[1] // 60
        # x = 1.0 m -> column 20 cells, y = 0.5 m -> 10 cells up from the bottom
        row = image.shape[0] - 1 - int(0.5 / 0.05 * scale)
        column = int(1.0 / 0.05 * scale)
        self.assertEqual(tuple(image[row, column]), map_image._PERSON)

    def test_png_has_scaled_size_and_valid_crc(self):
        import struct
        import zlib
        import numpy as np
        from rosmaster_assist.mapping.map_image import render_png
        from rosmaster_assist.mapping.occ_map import OccupancyMap

        grid = np.full((40, 60), -1, np.int8)
        grid[5:35, 5:55] = 0
        grid[5, 5:55] = 100
        occ_map = OccupancyMap(grid, 0.05, (-1.0, -1.0))
        png = render_png(occ_map, pose=(0.0, 0.0, 1.0), trail=[[0, 0], [0.3, 0.2]], start=(0, 0, 0))
        self.assertTrue(png.startswith(b"\x89PNG\r\n\x1a\n"))
        width, height = struct.unpack(">II", png[16:24])
        scale = min(telegram.config.MAP_IMAGE_MAX_SCALE, telegram.config.MAP_IMAGE_TARGET_PX // 60)
        self.assertEqual((width, height), (60 * scale, 40 * scale))
        # every chunk checksum must match, otherwise telegram rejects the file
        offset = 8
        while offset < len(png):
            length = struct.unpack(">I", png[offset:offset + 4])[0]
            kind_and_data = png[offset + 4:offset + 8 + length]
            crc = struct.unpack(">I", png[offset + 8 + length:offset + 12 + length])[0]
            self.assertEqual(zlib.crc32(kind_and_data), crc)
            offset += 12 + length


if __name__ == "__main__":
    unittest.main()