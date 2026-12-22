"""Таблицы обзора и сети в ``docs/architecture`` = compose-файлы и настройка ``twist_mux``.

Зачем. Прежний обзор отстал от робота: лидар числился на Vision Pi, третьей платы не было, служб названо меньше
половины, а роутеры Zenoh назывались ``peer`` и ``client``. Такие списки руками не удержать, поэтому их сверяет этот
тест: поменял службу, приоритет или адрес - поправь строку в том же PR.

Таблица стоит между метками ``<!-- вид: имя -->`` и ``<!-- /вид -->``:

* ``SYSTEM_OVERVIEW.md``, ``services: <путь к compose>`` - службы: имя, контейнер, профили;
* ``SYSTEM_OVERVIEW.md``, ``twist_mux: topics`` и ``twist_mux: locks`` - имя, топик, приоритет, таймаут;
* ``NETWORK_TOPOLOGY.md``, ``network: addresses`` - плата и её проводной адрес, его слушает роутер Zenoh платы;
* ``NETWORK_TOPOLOGY.md``, ``network: routers`` - что слушает роутер платы и куда соединяется.

Последний столбец («Что делает», «Кто пишет», «Заметка») - для человека, его тест не читает.
"""

import re
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
OVERVIEW = ROOT / "docs/architecture/SYSTEM_OVERVIEW.md"
NETWORK = ROOT / "docs/architecture/NETWORK_TOPOLOGY.md"
TWIST_MUX = ROOT / "docker/main/config/twist_mux/twist_mux.yaml"

#: Платы робота: как названы в таблицах → каталог compose.
BOARDS = {"Main Pi": "main", "Vision Pi": "vision", "Sound Pi": "sound"}
#: Каталоги, из которых поднимают робота, площадку и мониторинг.
STACKS = (*BOARDS.values(), "site", "monitoring")
#: Compose-файлы стенда HIL и пробных стеков: службы в них те же, в обзоре системы им не место.
NOT_THE_SYSTEM = ("hil", "trial")
#: Прочерк в столбце «Профиль»: служба поднимается всегда.
NO_PROFILE = "—"

Rows = list[tuple[str, ...]]


def _compose_files() -> list[str]:
    """Пути compose-файлов системы от корня репозитория."""
    found = []
    for stack in STACKS:
        for path in sorted((ROOT / "docker" / stack).glob("*compose*.yaml")):
            if not any(word in path.name for word in NOT_THE_SYSTEM):
                found.append(path.relative_to(ROOT).as_posix())
    return found


def _services(compose: str) -> dict[str, dict]:
    return yaml.safe_load((ROOT / compose).read_text(encoding="utf-8"))["services"]


def _tables(document: Path, kind: str) -> dict[str, Rows]:
    """Таблицы вида ``kind``: имя → строки без последнего столбца и без обратных кавычек."""
    text = document.read_text(encoding="utf-8")
    blocks = re.findall(rf"<!-- {kind}: (\S+) -->\n(.*?)<!-- /{kind} -->", text, flags=re.DOTALL)
    tables: dict[str, Rows] = {}
    for name, block in blocks:
        assert name not in tables, f"{document.name}: таблица «{kind}: {name}» встречается дважды"
        lines = [line.replace("`", "") for line in block.splitlines() if line.startswith("|")]
        # Первые две строки - заголовок и черта под ним.
        tables[name] = [tuple(cell.strip() for cell in line.strip("|").split("|")[:-1]) for line in lines[2:]]
    return tables


def _router_defaults(board: str) -> tuple[str, list[str]]:
    """Роутер Zenoh платы: проводной адрес и куда соединяется - умолчания ``${ИМЯ:-значение}`` из compose."""
    environment = _services(f"docker/{board}/docker-compose.yaml")["zenoh-router"]["environment"]
    values = dict(line.split("=", 1) for line in environment)
    listen, connect = (
        re.fullmatch(rf"\$\{{{name}:-(.+)\}}", values[name])[1]
        for name in ("ZENOH_LISTEN_IP", "ZENOH_CONNECT_ENDPOINTS")
    )
    return listen, connect.split(",")


def _assert_same(document: Path, table: Rows, source: Rows, where: str) -> None:
    missing = sorted(set(source) - set(table))
    extra = sorted(set(table) - set(source))
    assert not missing and not extra, (
        f"{document.relative_to(ROOT).as_posix()} разошёлся с {where}.\n"
        f"Есть в файле, нет в таблице: {missing}\n"
        f"Есть в таблице, нет в файле: {extra}"
    )
    assert len(table) == len(source), f"{where}: в таблице есть повторы"


def test_every_compose_file_has_its_table():
    """Новый compose-файл робота, площадки или мониторинга описан в обзоре; таблиц пропавших файлов нет."""
    assert sorted(_tables(OVERVIEW, "services")) == sorted(_compose_files())


@pytest.mark.parametrize("compose", _compose_files())
def test_services_table(compose):
    source = [
        (name, body.get("container_name", name), ", ".join(body.get("profiles", [])) or NO_PROFILE)
        for name, body in _services(compose).items()
    ]
    _assert_same(OVERVIEW, _tables(OVERVIEW, "services")[compose], source, compose)


@pytest.mark.parametrize("section", ["topics", "locks"])
def test_twist_mux_table(section):
    """Кто старше у колёс: приоритеты и таймауты в обзоре те же, с которыми работает ``twist_mux``."""
    inputs = yaml.safe_load(TWIST_MUX.read_text(encoding="utf-8"))["twist_mux"]["ros__parameters"][section]
    source = [
        (name, body["topic"], str(body["priority"]), str(float(body["timeout"]))) for name, body in inputs.items()
    ]
    where = f"{TWIST_MUX.relative_to(ROOT).as_posix()}, {section}"
    _assert_same(OVERVIEW, _tables(OVERVIEW, "twist_mux")[section], source, where)


def test_board_addresses():
    """Проводной адрес платы - тот, что слушает её роутер Zenoh."""
    table = [row[:2] for row in _tables(NETWORK, "network")["addresses"]]
    source = [(board, _router_defaults(directory)[0]) for board, directory in BOARDS.items()]
    _assert_same(NETWORK, table, source, "ZENOH_LISTEN_IP в docker/<плата>/docker-compose.yaml")


def test_router_links():
    """Кто с кем соединяет роутеры плат."""
    source = []
    for board, directory in BOARDS.items():
        address, connect = _router_defaults(directory)
        source.append((board, f"tcp/{address}:7447", ", ".join(connect)))
    where = "умолчаниями zenoh-router в docker/<плата>/docker-compose.yaml"
    _assert_same(NETWORK, _tables(NETWORK, "network")["routers"], source, where)
