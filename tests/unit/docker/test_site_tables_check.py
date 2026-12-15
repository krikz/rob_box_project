"""Сверка таблиц шлюза робота и роутера площадки (#5772): scripts/quest/site_tables_check.py.

Скрипт отвечает оператору на вопрос «дошли ли до площадки службы робота» после перезапуска шлюза или ворот.
Ошибиться ему можно в две стороны, и обе дорогие: промолчать, когда площадка осталась без служб (мостик без руля),
и сказать «всё на месте», когда один из роутеров просто не ответил.
"""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "scripts" / "quest" / "site_tables_check.py"

GATEWAY_ZID = "4d5a5f99291eb19eaa638c29a4921e48"
SITE_ZID = "cbb59ec7348f0243e7ce6d5ea273f881"
MAIN_ZID = "68ccb966fcad57e9809d5d3b300f64b1"
SOUND_ZID = "ca50bdced4d407c50082190067a9c583"

EXECUTE = "robots/RBXU100001/0/supervisor/execute/rob_box_supervisor_msgs::srv::dds_::Execute_/TypeHashNotSupported"
HEALTH = "robots/RBXU100001/0/health_monitor/{}/rcl_interfaces::srv::dds_::{}_/TypeHashNotSupported"
SITE_OWN = "robots/RBXU100001/0/quest_node/get_parameters/rcl_interfaces::srv::dds_::GetParameters_/TypeHashNotSupported"
VOICE_PIPELINE = "robots/RBXU100001/0/avatar/voice_pipeline/std_msgs::msg::dds_::String_/TypeHashNotSupported"
CMD_VEL = "robots/RBXU100001/0/cmd_vel_quest/geometry_msgs::msg::dds_::Twist_/TypeHashNotSupported"


def _load():
    spec = importlib.util.spec_from_file_location("site_tables_check", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


check = _load()


def _table(zid: str, kind: str, entries: dict[str, list[str]]) -> str:
    """Ответ REST роутера: как его отдаёт zenohd 1.10.2."""
    return json.dumps(
        [
            {
                "key": f"@/{zid}/router/{kind}/{key}",
                "value": {"clients": [], "peers": [], "routers": routers},
                "encoding": "application/json",
                "timestamp": None,
            }
            for key, routers in entries.items()
        ]
    )


def _health_services() -> dict[str, list[str]]:
    services = ("describe_parameters", "get_parameters", "list_parameters")
    types = ("DescribeParameters", "GetParameters", "ListParameters")
    return {HEALTH.format(service, type_): [MAIN_ZID] for service, type_ in zip(services, types)}


def test_table_keys_lose_the_router_prefix() -> None:
    table = check.parse_table(_table(GATEWAY_ZID, "queryable", {EXECUTE: [SOUND_ZID]}), "queryable")
    assert table == {EXECUTE: (SOUND_ZID,)}


def test_site_that_has_everything_is_clean() -> None:
    entries = {EXECUTE: [SOUND_ZID], SITE_OWN: [SITE_ZID], **_health_services()}
    gateway = check.parse_table(_table(GATEWAY_ZID, "queryable", entries), "queryable")
    site = check.parse_table(_table(SITE_ZID, "queryable", entries), "queryable")
    assert check.missing_at_site(gateway, site) == []
    count, text = check.report("queryable", gateway, site)
    assert count == 0
    assert text == "службы: у шлюза 5, у площадки 5, нет у площадки 0"


def test_services_lost_at_the_site_are_named_by_node() -> None:
    """Случай 14.12.2026: у площадки остались только свои службы, служб робота нет ни одной."""
    gateway = check.parse_table(
        _table(GATEWAY_ZID, "queryable", {EXECUTE: [SOUND_ZID], SITE_OWN: [SITE_ZID], **_health_services()}),
        "queryable",
    )
    site = check.parse_table(_table(SITE_ZID, "queryable", {SITE_OWN: [SITE_ZID]}), "queryable")
    count, text = check.report("queryable", gateway, site)
    assert count == 4
    lines = text.splitlines()
    assert lines[0] == "службы: у шлюза 5, у площадки 1, нет у площадки 4"
    assert lines[1].split() == ["3", "health_monitor"]
    assert lines[2].split() == ["1", "supervisor"]


def test_extra_entries_at_the_site_are_not_a_loss() -> None:
    """Площадка знает больше шлюза — так бывает секунду после остановки узла робота; мостику это не мешает."""
    gateway = check.parse_table(_table(GATEWAY_ZID, "queryable", {EXECUTE: [SOUND_ZID]}), "queryable")
    site = check.parse_table(
        _table(SITE_ZID, "queryable", {EXECUTE: [SOUND_ZID], **_health_services()}), "queryable"
    )
    assert check.missing_at_site(gateway, site) == []


def test_lost_subscriptions_are_listed_by_topic() -> None:
    """Без подписки робота у площадки тема с мостика до робота не доходит: 14.12 так молчал /avatar/voice_pipeline."""
    gateway = check.parse_table(
        _table(GATEWAY_ZID, "subscriber", {VOICE_PIPELINE: [SOUND_ZID], CMD_VEL: [MAIN_ZID]}), "subscriber"
    )
    site = check.parse_table(_table(SITE_ZID, "subscriber", {CMD_VEL: [MAIN_ZID]}), "subscriber")
    count, text = check.report("subscriber", gateway, site)
    assert count == 1
    assert text.splitlines() == ["подписки: у шлюза 2, у площадки 1, нет у площадки 1", f"        {VOICE_PIPELINE}"]


@pytest.mark.parametrize(
    "answer",
    [
        "",  # роутер не ответил: curl -m вернул пусто
        "<html>502</html>",
        json.dumps({"error": "not a list"}),
        json.dumps([{"key": "@/abc/router/subscriber/x/y/z", "value": {}}]),  # таблица другого вида
        json.dumps(["строка вместо записи"]),
    ],
)
def test_broken_answer_is_an_error_not_an_empty_table(answer: str) -> None:
    with pytest.raises(check.TableError):
        check.parse_table(answer, "queryable")


def _write(path: Path, text: str) -> Path:
    path.write_text(text, encoding="utf-8")
    return path


def test_exit_code_says_clean_lost_or_unreadable(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    full = {EXECUTE: [SOUND_ZID], **_health_services()}
    gateway_file = _write(tmp_path / "gateway.json", _table(GATEWAY_ZID, "queryable", full))
    same_site = _write(tmp_path / "site_ok.json", _table(SITE_ZID, "queryable", full))
    empty_site = _write(tmp_path / "site_lost.json", "[]")
    silent_site = _write(tmp_path / "site_silent.json", "")
    arguments = ["--kind", "queryable", "--gateway-file", str(gateway_file), "--site-file"]

    assert check.main([*arguments, str(same_site)]) == 0
    assert "нет у площадки 0" in capsys.readouterr().out

    assert check.main([*arguments, str(empty_site)]) == 1
    captured = capsys.readouterr()
    assert "у площадки 0, нет у площадки 4" in captured.out
    assert "раздел 3.8" in captured.err

    assert check.main([*arguments, str(silent_site)]) == 2
    assert "ОШИБКА" in capsys.readouterr().err


def test_empty_gateway_table_is_not_reported_as_clean(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Шлюз без робота (роутер платы не поднят): «у площадки всё есть» было бы правдой по форме и ложью по сути."""
    gateway_file = _write(tmp_path / "gateway.json", "[]")
    site_file = _write(tmp_path / "site.json", "[]")
    code = check.main(["--kind", "queryable", "--gateway-file", str(gateway_file), "--site-file", str(site_file)])
    assert code == 2
    assert "шлюза пуста" in capsys.readouterr().err


def test_files_need_both_sides_and_one_kind(tmp_path: Path) -> None:
    gateway_file = _write(tmp_path / "gateway.json", "[]")
    with pytest.raises(SystemExit):
        check.main(["--gateway-file", str(gateway_file)])
    with pytest.raises(SystemExit):
        check.main(["--gateway-file", str(gateway_file), "--site-file", str(gateway_file)])


def test_tables_are_asked_through_ssh_from_the_router_host(monkeypatch: pytest.MonkeyPatch) -> None:
    """REST обоих роутеров слушает петлевой адрес своей машины: запрос идёт через ssh, по одному на таблицу."""
    commands: list[list[str]] = []

    def fake_run(command: list[str], timeout: float) -> str:
        commands.append(command)
        kind = "queryable" if "queryable" in command[-1] else "subscriber"
        zid = GATEWAY_ZID if "8001" in command[-1] else SITE_ZID
        entry = EXECUTE if kind == "queryable" else CMD_VEL
        return _table(zid, kind, {entry: [SOUND_ZID]})

    monkeypatch.setattr(check, "_run", fake_run)
    assert check.main(["--gateway-ssh", "ros2@main", "--site-ssh", "ros2@site"]) == 0
    assert [command[0] for command in commands] == ["ssh"] * 4
    hosts = [command[-2] for command in commands]
    assert hosts == ["ros2@main", "ros2@site", "ros2@main", "ros2@site"]
    assert "http://127.0.0.1:8001/@/*/router/queryable/**" in commands[0][-1]
    assert "http://127.0.0.1:8002/@/*/router/subscriber/**" in commands[3][-1]


def test_ports_match_the_router_configs() -> None:
    """Порты REST в скрипте — те же, что в конфигах шлюза и роутера площадки."""
    gateway_config = (REPO / "docker/main/config/site_gateway/zenoh_site_gateway.template.json5").read_text("utf-8")
    site_config = (REPO / "docker/site/config/zenoh_site_router.json5").read_text("utf-8")
    assert f'http_port: "{check.GATEWAY_REST.removeprefix("http://")}"' in gateway_config
    assert f'http_port: "{check.SITE_REST.removeprefix("http://")}"' in site_config
