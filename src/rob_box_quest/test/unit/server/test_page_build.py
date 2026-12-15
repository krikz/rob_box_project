"""Имя сборки клиента, которую отдаёт консоль (issue #5721).

13–14.12.2026 в шлеме 17 часов была открыта страница мостика без трёх влитых правок: консоль за это время
заменили четыре раза, а страницу не перезагружали. По журналу узла этого было не видно — у всех страниц
``client=0.1.0``. Здесь проверяется, что:

* узел читает имя сборки из ``index.html``, который отдаёт (тег пишет vite — ``build_fingerprint.ts``);
* в ``WELCOME`` уходит ``client_build``, а в строке журнала видно, какую сборку назвала страница и не устарела ли она;
* мусор в ``HELLO.build`` вход не ломает и в журнал не попадает.
"""

import json
import logging
import time

import pytest
from aiohttp import WSMsgType
from aiohttp.test_utils import TestClient, TestServer

from rob_box_quest.protocol.frame import FrameType, decode_frame, encode_frame
from rob_box_quest.server import static_build
from rob_box_quest.server.static_build import (
    BUILD_MAX_LENGTH,
    BUILD_META_NAME,
    DEV_BUILD,
    STATIC_DIR_ENV,
    is_page_stale,
    normalize_build,
    read_static_build,
    welcome_build_note,
    with_client_build,
)
from rob_box_quest.server.ws_server import NoOpBridge, WSSServer, build_app

WS_LOGGER = "rob_box_quest.server.ws_server"
PIN = "123456"
PAGE = "aaaaaaaaaaaa"
CONSOLE = "bbbbbbbbbbbb"

# Ровно так тег пишет vite (webxr_client/scripts/build_fingerprint.ts, тест page_build.test.ts держит тот же вид).
VITE_INDEX = """<!DOCTYPE html>
<html lang="en">
  <head>
    <meta charset="UTF-8" />
    <title>Rob Box — Вход на мостик</title>
    <script type="module" crossorigin src="/assets/index-CBiUD-k8.js"></script>
    <meta name="rob-box-build" content="f4b1b6e6a675" />
  </head>
  <body></body>
</html>
"""


# --- Что считается именем ----------------------------------------------------


def test_build_name_accepts_fingerprints_and_readable_names():
    assert normalize_build("f4b1b6e6a675") == "f4b1b6e6a675"
    assert normalize_build("sim-page") == "sim-page"
    assert normalize_build("v1.2_rc") == "v1.2_rc"
    assert normalize_build("  f4b1b6e6a675 \n") == "f4b1b6e6a675"
    assert normalize_build("a" * BUILD_MAX_LENGTH) == "a" * BUILD_MAX_LENGTH


@pytest.mark.parametrize(
    "value",
    [None, 12, ["f4b1b6e6a675"], "", "   ", "a" * (BUILD_MAX_LENGTH + 1), "abc def", "abc\nquest: WELCOME", 'abc"><b>'],
)
def test_build_name_rejects_everything_else(value):
    assert normalize_build(value) is None


# --- Узел читает имя из index.html -------------------------------------------


def test_reads_the_name_vite_wrote(tmp_path):
    (tmp_path / "index.html").write_text(VITE_INDEX, encoding="utf-8")

    assert read_static_build(str(tmp_path)) == "f4b1b6e6a675"


def test_meta_name_is_the_one_the_page_reads():
    """Имя тега — общее с клиентом (``BUILD_META_NAME`` в page_build.ts)."""
    assert BUILD_META_NAME == "rob-box-build"
    assert f'<meta name="{BUILD_META_NAME}" content="f4b1b6e6a675" />' in VITE_INDEX


def test_no_file_no_tag_or_garbage_in_the_tag_is_no_name(tmp_path):
    assert read_static_build(str(tmp_path)) is None

    (tmp_path / "index.html").write_text("<html><head><meta charset='UTF-8'></head></html>", encoding="utf-8")
    assert read_static_build(str(tmp_path)) is None

    (tmp_path / "index.html").write_text(VITE_INDEX.replace("f4b1b6e6a675", "a b <script>"), encoding="utf-8")
    assert read_static_build(str(tmp_path)) is None

    (tmp_path / "index.html").write_bytes(b"\xff\xfe\x00 not html at all")
    assert read_static_build(str(tmp_path)) is None


def test_directory_comes_from_the_environment_then_from_the_image_default(tmp_path, monkeypatch):
    from_env = tmp_path / "env"
    from_default = tmp_path / "default"
    from_env.mkdir()
    from_default.mkdir()
    (from_env / "index.html").write_text(VITE_INDEX.replace("f4b1b6e6a675", "111111111111"), encoding="utf-8")
    (from_default / "index.html").write_text(VITE_INDEX.replace("f4b1b6e6a675", "222222222222"), encoding="utf-8")
    monkeypatch.setattr(static_build, "STATIC_DIR_DEFAULT", str(from_default))

    monkeypatch.delenv(STATIC_DIR_ENV, raising=False)
    assert read_static_build() == "222222222222"

    monkeypatch.setenv(STATIC_DIR_ENV, str(from_env))
    assert read_static_build() == "111111111111"


def test_image_default_is_where_caddy_serves_the_client_from():
    """Каталог — тот, куда Dockerfile кладёт сборку vite и откуда её отдаёт Caddyfile."""
    assert static_build.STATIC_DIR_DEFAULT == "/srv/quest_static"


# --- Устарела ли страница ----------------------------------------------------


def test_page_is_stale_only_when_both_builds_are_known_and_differ():
    assert is_page_stale(PAGE, CONSOLE) is True
    assert is_page_stale(PAGE, PAGE) is False
    assert is_page_stale(PAGE, None) is False
    assert is_page_stale(None, CONSOLE) is False
    assert is_page_stale(None, None) is False


def test_dev_build_is_never_compared():
    assert is_page_stale(DEV_BUILD, CONSOLE) is False
    assert is_page_stale(PAGE, DEV_BUILD) is False


def test_journal_note_names_the_page_build_and_says_when_it_is_stale():
    assert welcome_build_note(PAGE, PAGE) == f"build={PAGE}"
    assert welcome_build_note(PAGE, None) == f"build={PAGE}"
    assert welcome_build_note(None, CONSOLE) == "build=?"
    assert welcome_build_note(PAGE, CONSOLE) == f"build={PAGE} (страница устарела: консоль отдаёт {CONSOLE})"


def test_welcome_carries_the_console_build_only_when_the_console_knows_it():
    assert with_client_build({"session_id": "s"}, CONSOLE) == {"session_id": "s", "client_build": CONSOLE}
    assert with_client_build({"session_id": "s"}, None) == {"session_id": "s"}


# --- Сервер: HELLO.build, WELCOME.client_build, строка журнала ---------------


@pytest.fixture
def fixed_pin(monkeypatch):
    monkeypatch.setattr("rob_box_quest.server.ws_server.ACTIVE_PIN", PIN)
    return PIN


async def _enter(server, hello_extra, caplog):
    """Войти с данным HELLO; вернуть содержимое WELCOME и строку журнала о нём."""
    caplog.set_level(logging.INFO, logger=WS_LOGGER)
    async with TestClient(TestServer(build_app(server))) as test_client:
        ws = await test_client.ws_connect("/quest")
        hello = {"client_version": "9.9.9", "capabilities": [], "session_pin": PIN, **hello_extra}
        await ws.send_bytes(encode_frame(FrameType.HELLO, 0, json.dumps(hello).encode("utf-8")))
        welcome = None
        deadline = time.monotonic() + 1.0
        while welcome is None and time.monotonic() < deadline:
            msg = await ws.receive(timeout=1.0)
            if msg.type == WSMsgType.BINARY:
                frame_type, _stream_id, payload = decode_frame(msg.data)[:3]
                if frame_type == FrameType.WELCOME:
                    welcome = json.loads(bytes(payload).decode("utf-8"))
        await ws.close()
    assert welcome is not None, "WELCOME not received"
    lines = [
        record.getMessage()
        for record in caplog.records
        if record.name == WS_LOGGER and record.getMessage().startswith("quest: WELCOME ")
    ]
    assert len(lines) == 1
    return welcome, lines[0]


@pytest.mark.asyncio
async def test_welcome_names_the_build_the_console_serves(fixed_pin, caplog):
    server = WSSServer(bridge=NoOpBridge(), pin=fixed_pin, static_build=CONSOLE)

    welcome, line = await _enter(server, {"build": CONSOLE}, caplog)

    assert welcome["client_build"] == CONSOLE
    assert line.endswith(f" client=9.9.9 caps=[] build={CONSOLE}")


@pytest.mark.asyncio
async def test_journal_says_the_page_is_stale_when_builds_differ(fixed_pin, caplog):
    server = WSSServer(bridge=NoOpBridge(), pin=fixed_pin, static_build=CONSOLE)

    welcome, line = await _enter(server, {"build": PAGE}, caplog)

    assert welcome["client_build"] == CONSOLE
    assert line.endswith(f" build={PAGE} (страница устарела: консоль отдаёт {CONSOLE})")


@pytest.mark.asyncio
async def test_old_page_without_a_build_still_enters(fixed_pin, caplog):
    server = WSSServer(bridge=NoOpBridge(), pin=fixed_pin, static_build=CONSOLE)

    welcome, line = await _enter(server, {}, caplog)

    assert welcome["client_build"] == CONSOLE
    assert welcome["session_id"]
    assert line.endswith(" build=?")


@pytest.mark.asyncio
async def test_console_that_does_not_know_its_build_sends_no_field(fixed_pin, caplog):
    server = WSSServer(bridge=NoOpBridge(), pin=fixed_pin)

    welcome, line = await _enter(server, {"build": PAGE}, caplog)

    assert "client_build" not in welcome
    assert line.endswith(f" build={PAGE}")


@pytest.mark.asyncio
@pytest.mark.parametrize(
    "garbage",
    [42, None, ["x"], {"a": 1}, "x" * 200, "ok\n[INFO] quest: WELCOME session_id=fake", "a b"],
)
async def test_garbage_in_hello_build_neither_breaks_the_entry_nor_reaches_the_journal(fixed_pin, caplog, garbage):
    server = WSSServer(bridge=NoOpBridge(), pin=fixed_pin, static_build=CONSOLE)

    welcome, line = await _enter(server, {"build": garbage}, caplog)

    assert welcome["client_build"] == CONSOLE
    assert line.endswith(" build=?")
    assert "fake" not in line
    assert "\n" not in line


def test_garbage_given_as_the_console_build_is_dropped():
    """Имя из index.html проверено при чтении; сервер проверяет его ещё раз — в WELCOME уходит только имя."""
    server = WSSServer(bridge=NoOpBridge(), pin=PIN, static_build="a b <script>")

    assert server._static_build is None
