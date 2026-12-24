"""Выкатка пересоздаёт только изменившиеся контейнеры: scripts/deploy/plan_recreate.py и up_changed.sh.

План проверяется на собранных вручную состояниях платы (`State`). Чтение платы (`collect`) — с подставным docker в
PATH и настоящим git во временном каталоге. Оболочка up_changed.sh — с подставными docker и планом: проверяется
порядок вызовов compose, отчёт и отказ без единого вызова compose, когда план не составлен.
"""

from __future__ import annotations

import importlib.util
import json
import os
import re
import shutil
import subprocess
import sys
import textwrap
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = REPO_ROOT / "scripts" / "deploy" / "plan_recreate.py"
UP_CHANGED = REPO_ROOT / "scripts" / "deploy" / "up_changed.sh"
STOP_REPORT = REPO_ROOT / "scripts" / "deploy" / "stop_report.sh"

spec = importlib.util.spec_from_file_location("plan_recreate", SCRIPT)
plan_recreate = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = plan_recreate  # dataclasses ищут модуль класса в sys.modules
spec.loader.exec_module(plan_recreate)

needs_posix = pytest.mark.skipif(
    os.name != "posix" or shutil.which("bash") is None or shutil.which("git") is None,
    reason="нужны bash, git и POSIX",
)

NOW = datetime(2026, 12, 17, 12, 0, tzinfo=timezone.utc)
CREATED = NOW - timedelta(hours=2)
PREFIX = "192.168.2.122:5000/krikz/rob_box"


def _raw(name: str, var: str) -> str:
    """Строка образа, как в docker/*/docker-compose.yaml: пин сервиса в конце, по умолчанию — тег канала."""
    return "${SERVICE_IMAGE_PREFIX:-ghcr.io/krikz/rob_box}:" + name + "-${ROS_DISTRO:-humble}-${" + var + ":-${IMAGE_TAG}}"


def _ref(name: str, tag: str) -> str:
    return f"{PREFIX}:{name}-humble-{tag}"


def _container(service: str, image: str, tag: str, image_id: str, created=CREATED, running=True):
    return plan_recreate.Container(service, service, _ref(image, tag), image_id, created, running)


def _state(**overrides) -> "plan_recreate.State":
    """Плата: nav2 (образ тот же под новым тегом), voice-assistant (образ сменился), zenoh-router (тег постоянный)."""
    state = plan_recreate.State(
        project="main",
        images={
            "nav2": _ref("nav2", "dev-new"),
            "voice-assistant": _ref("voice-assistant", "dev-new"),
            "zenoh-router": f"{PREFIX}:zenoh-router-1.10.2",
        },
        raw_images={
            "nav2": _raw("nav2", "NAV2_TAG"),
            "voice-assistant": _raw("voice-assistant", "VOICE_ASSISTANT_TAG"),
            "zenoh-router": "${SERVICE_IMAGE_PREFIX:-ghcr.io/krikz/rob_box}:zenoh-router-1.10.2",
        },
        bind_sources={"nav2": ["/repo/docker/main/config/nav2"], "voice-assistant": ["/repo/docker/sound/config"]},
        containers={
            "nav2": _container("nav2", "nav2", "dev-old", "sha256:nav2"),
            "voice-assistant": _container("voice-assistant", "voice-assistant", "dev-old", "sha256:va-old"),
            "zenoh-router": plan_recreate.Container(
                "zenoh-router", "zenoh-router", f"{PREFIX}:zenoh-router-1.10.2", "sha256:z", CREATED, True
            ),
        },
        image_ids={
            _ref("nav2", "dev-new"): "sha256:nav2",
            _ref("nav2", "dev-old"): "sha256:nav2",
            _ref("voice-assistant", "dev-new"): "sha256:va-new",
            _ref("voice-assistant", "dev-old"): "sha256:va-old",
            f"{PREFIX}:zenoh-router-1.10.2": "sha256:z",
        },
    )
    for key, value in overrides.items():
        setattr(state, key, value)
    return state


ENV = {"NAV2_TAG": "dev-new", "VOICE_ASSISTANT_TAG": "dev-new", "IMAGE_TAG": "dev"}


def _plan(state=None, env=None, max_age_hours=24.0):
    return plan_recreate.plan_for(state or _state(), env or ENV, NOW, max_age_hours)


# ── переменная-пин сервиса ────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(
    ("raw", "expected"),
    [
        (_raw("nav2", "NAV2_TAG"), "NAV2_TAG"),
        ("${P}:telegram-bot-${ROS_DISTRO:-humble}-${TELEGRAM_BOT_TAG:-${IMAGE_TAG}}", "TELEGRAM_BOT_TAG"),
        ("${P}:supercollider-${IMAGE_TAG:-local}", None),
        ("${P}:zenoh-router-1.10.2-pr2835", None),
        ("ghcr.io/google/cadvisor:v0.60.6", None),
        ("${P}:x-${A_TAG}-${B_TAG}", None),
        ("${P}:x-${A_TAG}-suffix", None),
    ],
)
def test_pin_variable_is_the_single_service_tag_at_the_end(raw, expected):
    assert plan_recreate.pin_variable(raw) == expected


# ── план ──────────────────────────────────────────────────────────────────────────────────────


def test_same_image_under_a_new_tag_keeps_the_old_tag_and_a_changed_image_does_not():
    plan = _plan()
    assert plan.keep == {"NAV2_TAG": "dev-old"}
    assert plan.force == {}
    assert any("VOICE_ASSISTANT_TAG" in note and "образ сменился" in note for note in plan.notes)


def test_same_content_under_a_new_id_keeps_the_old_tag():
    """20.12.2026: `telegram-bot` наборов `test-0f996a7` и `test-f067df2` — 35 одинаковых слоёв, отличие только в
    `history[53].created`, а ID другой. Выкатка с `restart_scope=changed` пересоздавала его зря."""
    state = _state()
    state.image_contents = {"sha256:va-new": "same", "sha256:va-old": "same"}
    plan = _plan(state)
    assert plan.keep == {"NAV2_TAG": "dev-old", "VOICE_ASSISTANT_TAG": "dev-old"}
    assert plan.force == {}
    assert any(
        "voice-assistant: ID образа под dev-new другой (va-new против va-old), содержимое то же" in note
        for note in plan.notes
    )


def test_twin_of_the_running_image_gives_up_the_set_tag():
    """Набор №15, 24.12.2026: `ros2-control` под тегом набора — близнец работающего образа. Уборка образов удалила
    близнеца вместе с тегом набора, и проверка набора на плате дала ложный отказ. Тег набора — работающему образу.
    """
    state = _state()
    assert _plan(state).retag == [], "тот же ID — переставлять нечего, сменившийся образ не трогаем"
    state.image_contents = {"sha256:va-new": "same", "sha256:va-old": "same"}
    plan = _plan(state)
    assert plan.retag == [("sha256:va-old", _ref("voice-assistant", "dev-new"))]
    assert plan.restore == []


def test_removed_old_tag_of_a_twin_returns_to_the_running_image():
    """Прежний тег на близнеце — для compose другой образ: контейнер пересоздался бы зря."""
    state = _state()
    state.image_contents = {"sha256:va-new": "same", "sha256:va-old": "same"}
    state.image_ids[_ref("voice-assistant", "dev-old")] = None
    state.image_ids[_ref("nav2", "dev-old")] = None
    assert _plan(state).restore == [
        (_ref("nav2", "dev-new"), _ref("nav2", "dev-old")),
        ("sha256:va-old", _ref("voice-assistant", "dev-old")),
    ]


@pytest.mark.parametrize(
    "contents",
    [{"sha256:va-new": "a", "sha256:va-old": "b"}, {"sha256:va-new": "a"}, {"sha256:va-old": "a"}, {}],
)
def test_different_or_unknown_content_is_a_changed_image(contents):
    state = _state()
    state.image_contents = dict(contents)
    plan = _plan(state)
    assert "VOICE_ASSISTANT_TAG" not in plan.keep
    assert any("VOICE_ASSISTANT_TAG" in note and "образ сменился" in note for note in plan.notes)


def test_router_rebuilt_with_the_same_content_is_not_recreated():
    state = _state()
    state.image_ids[f"{PREFIX}:zenoh-router-1.10.2"] = "sha256:z-rebuilt"
    assert any("роутер zenoh-router пересоздаётся" in note for note in _plan(state).notes), "ID другой, содержимое неизвестно"
    state.image_contents = {"sha256:z-rebuilt": "k", "sha256:z": "k"}
    plan = _plan(state)
    assert not any("пересоздаётся" in note for note in plan.notes)
    assert plan.force == {}


def _inspect_item(**overrides):
    """Ответ `docker image inspect` на один образ — только поля, которые читает сверка, и время сборки."""
    item = {
        "Id": "sha256:aaa",
        "Created": "2026-12-20T08:48:14.322977223Z",
        "RootFS": {"Type": "layers", "Layers": ["sha256:l1", "sha256:l2"]},
        "Config": {"Env": ["A=1"], "Cmd": ["run"], "WorkingDir": "/ws", "Labels": {"rob-box.source-hash": "h"}},
        "Os": "linux",
        "Architecture": "arm64",
        "Variant": "v8",
    }
    item.update(overrides)
    return item


def test_content_key_ignores_build_time_and_id_but_not_layers_or_settings():
    base = plan_recreate.content_key(_inspect_item())
    assert plan_recreate.content_key(_inspect_item(Id="sha256:bbb", Created="2026-12-20T08:49:21.30039723Z")) == base
    noisy = dict(_inspect_item()["Config"], Hostname="buildkitsandbox", Image="sha256:parent", Domainname="")
    assert plan_recreate.content_key(_inspect_item(Config=noisy)) == base
    assert plan_recreate.content_key(_inspect_item(RootFS={"Type": "layers", "Layers": ["sha256:l1", "sha256:l3"]})) != base
    assert plan_recreate.content_key(_inspect_item(RootFS={"Type": "layers", "Layers": ["sha256:l2", "sha256:l1"]})) != base
    changed_env = dict(_inspect_item()["Config"], Env=["A=2"])
    assert plan_recreate.content_key(_inspect_item(Config=changed_env)) != base
    changed_label = dict(_inspect_item()["Config"], Labels={"rob-box.source-hash": "other"})
    assert plan_recreate.content_key(_inspect_item(Config=changed_label)) != base
    assert plan_recreate.content_key(_inspect_item(Architecture="amd64")) != base


def test_container_already_on_the_new_tag_needs_nothing():
    state = _state()
    state.containers["nav2"] = _container("nav2", "nav2", "dev-new", "sha256:nav2")
    assert "NAV2_TAG" not in _plan(state).keep


def test_shared_pin_is_kept_only_when_every_container_agrees():
    state = _state()
    state.images["health-agent"] = _ref("nav2", "dev-new")
    state.raw_images["health-agent"] = _raw("nav2", "NAV2_TAG")
    state.containers["health-agent"] = _container("health-agent", "nav2", "dev-older", "sha256:nav2")
    state.image_ids[_ref("nav2", "dev-older")] = "sha256:nav2"
    plan = _plan(state)
    assert "NAV2_TAG" not in plan.keep
    assert any("разные теги" in note for note in plan.notes)


def test_pin_missing_from_the_environment_is_left_to_compose():
    assert _plan(env={"VOICE_ASSISTANT_TAG": "dev-new"}).keep == {}


def test_stopped_container_does_not_decide():
    state = _state()
    state.containers["nav2"].running = False
    assert _plan(state).keep == {}


def test_old_tag_removed_by_cleanup_is_restored_on_the_same_image():
    state = _state()
    del state.image_ids[_ref("nav2", "dev-old")]
    plan = _plan(state)
    assert plan.keep == {"NAV2_TAG": "dev-old"}
    assert plan.restore == [(_ref("nav2", "dev-new"), _ref("nav2", "dev-old"))]


def test_tracked_file_newer_than_the_container_forces_a_recreate():
    state = _state(
        tracked_mtimes={
            "/repo/docker/main/config/nav2/nav2_params.yaml": NOW - timedelta(minutes=1),
            "/repo/docker/main/config/nav2/old.yaml": CREATED - timedelta(days=1),
            "/repo/docker/main/config/rtabmap/rtabmap.yaml": NOW - timedelta(minutes=1),
        }
    )
    plan = _plan(state)
    assert list(plan.force) == ["nav2"]
    assert "nav2_params.yaml" in plan.force["nav2"][0]
    assert "old.yaml" not in plan.force["nav2"][0]


def test_bind_source_prefix_does_not_match_a_sibling_directory():
    state = _state(tracked_mtimes={"/repo/docker/main/config/nav2_extra/a.yaml": NOW})
    assert _plan(state).force == {}


def test_container_older_than_the_limit_is_recreated():
    state = _state()
    state.containers["voice-assistant"].created = NOW - timedelta(hours=30)
    plan = _plan(state)
    assert list(plan.force) == ["voice-assistant"]
    assert "30 ч" in plan.force["voice-assistant"][0]
    assert _plan(state, max_age_hours=0).force == {}


def test_age_counts_from_the_last_start_not_from_creation():
    """Выкатка №100 (19.12.2026): `hil.sh off` запустил `ros2-control` и `lslidar` командой `docker start` (`Created` —
    сутки назад), и план пересоздал их «по возрасту» через полчаса после старта — под живыми rtabmap и nav2."""
    state = _state()
    state.containers["voice-assistant"].created = NOW - timedelta(hours=30)
    state.containers["voice-assistant"].started = NOW - timedelta(minutes=30)
    assert _plan(state).force == {}

    state.containers["voice-assistant"].started = NOW - timedelta(hours=26)
    plan = _plan(state)
    assert list(plan.force) == ["voice-assistant"]
    assert "26 ч" in plan.force["voice-assistant"][0]


def test_file_read_at_the_last_start_is_not_a_reason():
    """Файл тома сменился после создания контейнера, но до его последнего старта: процесс прочитал файл при старте."""
    state = _state(tracked_mtimes={"/repo/docker/main/config/nav2/nav2_params.yaml": NOW - timedelta(hours=1)})
    state.containers["nav2"].started = NOW - timedelta(minutes=30)
    assert _plan(state).force == {}

    state.containers["nav2"].started = NOW - timedelta(hours=1, minutes=30)
    plan = _plan(state)
    assert list(plan.force) == ["nav2"]
    assert "nav2_params.yaml" in plan.force["nav2"][0]


def test_start_earlier_than_creation_is_ignored():
    state = _state()
    state.containers["voice-assistant"].created = NOW - timedelta(hours=30)
    state.containers["voice-assistant"].started = NOW - timedelta(hours=40)
    plan = _plan(state)
    assert list(plan.force) == ["voice-assistant"]
    assert "30 ч" in plan.force["voice-assistant"][0]


@pytest.mark.parametrize(
    ("value", "expected"),
    [
        ("2026-12-19T14:10:05.123456789Z", datetime(2026, 12, 19, 14, 10, 5, 123456, tzinfo=timezone.utc)),
        ("0001-01-01T00:00:00Z", None),
        ("", None),
        ("вчера", None),
    ],
)
def test_started_at_from_docker_inspect(value, expected):
    assert plan_recreate._parse_started(value) == expected


def test_recreated_router_takes_every_service_of_the_board_with_it():
    """Роутер zenoh пересоздаётся (новый образ или повод из плана) — узлы платы пересоздаются вместе с ним."""
    state = _state()
    state.images["zenoh-router"] = f"{PREFIX}:zenoh-router-1.10.3"
    state.image_ids[f"{PREFIX}:zenoh-router-1.10.3"] = "sha256:z2"
    plan = _plan(state)
    assert sorted(plan.force) == ["nav2", "voice-assistant", "zenoh-router"]
    assert any("роутер zenoh-router пересоздаётся" in note for note in plan.notes)



def test_router_with_the_same_image_keeps_the_board_running():
    assert _plan().force == {}


def test_aged_router_does_not_restart_the_board():
    """Выкатка №74 (18.12.2026): роутеры «работает 25 ч (> 24 ч)» — и все 36 контейнеров трёх плат пересозданы."""
    aged = _state()
    aged.containers["zenoh-router"].created = NOW - timedelta(hours=30)
    plan = _plan(aged)
    assert plan.force == {}
    assert not any("роутер zenoh-router пересоздаётся" in note for note in plan.notes)


def test_aged_service_next_to_an_aged_router_is_recreated_alone():
    aged = _state()
    aged.containers["zenoh-router"].created = NOW - timedelta(hours=30)
    aged.containers["voice-assistant"].created = NOW - timedelta(hours=30)
    assert list(_plan(aged).force) == ["voice-assistant"]


def _with_rtabmap(state, created):
    """Плата с `rtabmap`: образ тот же под новым тегом, как после сборки без изменений в нём."""
    state.images["rtabmap"] = _ref("rtabmap", "dev-new")
    state.raw_images["rtabmap"] = _raw("rtabmap", "RTABMAP_TAG")
    state.bind_sources["rtabmap"] = ["/repo/docker/main/config/rtabmap"]
    state.containers["rtabmap"] = _container("rtabmap", "rtabmap", "dev-old", "sha256:rtab", created=created)
    state.image_ids[_ref("rtabmap", "dev-new")] = "sha256:rtab"
    state.image_ids[_ref("rtabmap", "dev-old")] = "sha256:rtab"
    return state


def test_aged_rtabmap_keeps_running():
    """`rtabmap` по возрасту не пересоздаётся: суточный перезапуск рвёт локализацию на ходу (`vector`, 18.12.2026)."""
    state = _with_rtabmap(_state(), created=NOW - timedelta(hours=30))
    state.containers["voice-assistant"].created = NOW - timedelta(hours=30)
    plan = _plan(state, env={**ENV, "RTABMAP_TAG": "dev-new"})
    assert list(plan.force) == ["voice-assistant"]
    assert plan.keep["RTABMAP_TAG"] == "dev-old"


def test_aged_rtabmap_is_recreated_when_its_files_change():
    state = _with_rtabmap(
        _state(tracked_mtimes={"/repo/docker/main/config/rtabmap/rtabmap.yaml": NOW}),
        created=NOW - timedelta(hours=30),
    )
    plan = _plan(state, env={**ENV, "RTABMAP_TAG": "dev-new"})
    assert list(plan.force) == ["rtabmap"]
    assert "rtabmap.yaml" in plan.force["rtabmap"][0]
    assert not any("работает" in reason for reason in plan.force["rtabmap"])


def test_recreated_router_still_takes_rtabmap_with_it():
    state = _with_rtabmap(_state(), created=CREATED)
    state.images["zenoh-router"] = f"{PREFIX}:zenoh-router-1.10.3"
    state.image_ids[f"{PREFIX}:zenoh-router-1.10.3"] = "sha256:z2"
    plan = _plan(state, env={**ENV, "RTABMAP_TAG": "dev-new"})
    assert "rtabmap" in plan.force


def _pin(service: str) -> str:
    return service.upper().replace("-", "_") + "_TAG"


def _with_service(state, service, created):
    """Плата со службой `service`: образ тот же под новым тегом, свой каталог настроек под томом."""
    state.images[service] = _ref(service, "dev-new")
    state.raw_images[service] = _raw(service, _pin(service))
    state.bind_sources[service] = [f"/repo/docker/main/config/{service}"]
    state.containers[service] = _container(service, service, "dev-old", f"sha256:{service}", created=created)
    state.image_ids[_ref(service, "dev-new")] = f"sha256:{service}"
    state.image_ids[_ref(service, "dev-old")] = f"sha256:{service}"
    return state


@pytest.mark.parametrize("service", sorted(plan_recreate.AGE_EXEMPT))
def test_drive_chain_service_is_not_recreated_by_age_but_is_by_its_files(service):
    """Выкатка №100 (19.12.2026): `ros2-control` и `lslidar` пересозданы по возрасту под живыми rtabmap и nav2 —
    10 с ошибок TF. Цепочку езды Main правило возраста не трогает; смена файлов под томом — по-прежнему повод."""
    state = _with_service(_state(), service, created=NOW - timedelta(hours=30))
    env = {**ENV, _pin(service): "dev-new"}
    plan = _plan(state, env=env)
    assert plan.force == {}
    assert plan.keep[_pin(service)] == "dev-old"

    state.tracked_mtimes = {f"/repo/docker/main/config/{service}/params.yaml": NOW}
    plan = _plan(state, env=env)
    assert list(plan.force) == [service]
    assert not any("работает" in reason for reason in plan.force[service])


def test_age_exempt_services_are_services_of_the_main_stack():
    """Опечатка или переименованная служба молча вернула бы суточный перезапуск."""
    compose = (REPO_ROOT / "docker" / "main" / "docker-compose.yaml").read_text(encoding="utf-8")
    services = set(re.findall(r"^  ([a-z0-9][a-z0-9_.-]*):\s*$", compose, flags=re.MULTILINE))
    assert plan_recreate.AGE_EXEMPT <= services, sorted(plan_recreate.AGE_EXEMPT - services)


def test_services_outside_the_drive_chain_still_age():
    for service in ("teleop", "perception", "health-agent", "cadvisor", "promtail", "supercollider"):
        state = _with_service(_state(), service, created=NOW - timedelta(hours=30))
        plan = _plan(state, env={**ENV, _pin(service): "dev-new"})
        assert list(plan.force) == [service], service
        assert "30 ч" in plan.force[service][0]


def test_plan_reports_how_long_the_age_exempt_services_have_been_running():
    """Суточного перезапуска у этих служб нет — «живёт N суток» видно строкой плана (`vector`, 19.12.2026)."""
    state = _with_service(_state(), "ros2-control", created=NOW - timedelta(hours=75))
    state.containers["ros2-control"].started = NOW - timedelta(hours=50)
    state.containers["zenoh-router"].created = NOW - timedelta(minutes=30)
    env = {**ENV, "ROS2_CONTROL_TAG": "dev-new"}
    plan = _plan(state, env=env)
    line = "без правила возраста работают: nav2 2 ч, ros2-control 2 сут, zenoh-router 30 мин"
    assert [note for note in plan.notes if note.startswith("без правила возраста")] == [line]
    assert plan.force == {}
    assert "# " + line in plan_recreate.render_env(plan, "main").splitlines()
    assert not any("без правила возраста" in note for note in _plan(state, env=env, max_age_hours=0).notes)


def test_render_env_is_safe_for_eval():
    state = _state(tracked_mtimes={"/repo/docker/main/config/nav2/a.yaml": NOW})
    text = plan_recreate.render_env(_plan(state), "main")
    exports = [line for line in text.splitlines() if not line.startswith("#")]
    assert exports == [
        "export NAV2_TAG=dev-old",
        "export ROBBOX_FORCE_RECREATE='nav2'",
        "export ROBBOX_COMPOSE_PROJECT='main'",
    ]


def test_hostile_tag_from_a_container_is_never_exported():
    state = _state()
    hostile = "dev-old;touch$IFS/tmp/x"
    state.containers["nav2"].config_image = _ref("nav2", hostile)
    state.image_ids[_ref("nav2", hostile)] = "sha256:nav2"
    plan = _plan(state)
    assert plan.keep == {}
    rendered = plan_recreate.render_env(plan, "main")
    assert all(hostile not in line for line in rendered.splitlines() if not line.startswith("#"))


def test_notes_cannot_break_out_of_their_comment_line():
    plan = plan_recreate.Plan(notes=["первая\nexport EVIL=1"])
    rendered = plan_recreate.render_env(plan, "main")
    assert "\nexport EVIL" not in rendered


# ── недостающие образы работающих сервисов (--pull-missing) ───────────────────────────────────


def test_only_missing_images_of_running_pinned_services_are_pulled():
    """Скачать стоит только то, что даёт плану решение: образ сервиса с пином, сервис работает, образа нет."""
    state = _state()
    del state.image_ids[_ref("voice-assistant", "dev-new")]
    state.images["zenoh-router"] = f"{PREFIX}:zenoh-router-1.10.3"
    state.images["health-agent"] = _ref("health-agent", "dev-new")
    state.raw_images["health-agent"] = _raw("health-agent", "HEALTH_AGENT_TAG")
    state.containers["health-agent"] = _container("health-agent", "health-agent", "dev-old", "sha256:ha", running=False)
    assert plan_recreate.references_to_pull(state) == [_ref("voice-assistant", "dev-new")]


def test_pull_that_takes_too_long_is_reported_and_skipped(monkeypatch):
    state = _state()
    del state.image_ids[_ref("voice-assistant", "dev-new")]

    def slow(command, **kwargs):
        raise subprocess.TimeoutExpired(command, kwargs.get("timeout"))

    monkeypatch.setattr(plan_recreate.subprocess, "run", slow)
    notes = plan_recreate.pull_missing(state, timeout_s=5)
    assert notes == [f"образ {_ref('voice-assistant', 'dev-new')} не скачан за 5 с — сверка без него"]
    assert state.image_ids.get(_ref("voice-assistant", "dev-new")) is None


# ── чтение платы: подставной docker, настоящий git ────────────────────────────────────────────

FAKE_DOCKER = r"""#!/usr/bin/env bash
echo "docker $*" >> "$FAKE_LOG"
case "$*" in
  *"config --format json --no-interpolate"*) cat "$FAKE_DIR/raw.json" ;;
  *"config --format json"*) cat "$FAKE_DIR/resolved.json" ;;
  "ps -aq --no-trunc"*) echo c1; echo c2 ;;
  "inspect c1 c2") cat "$FAKE_DIR/inspect.json" ;;
  "image inspect --format {{.Id}} "*)
    ref="${*: -1}"
    if grep -qxF "$ref" "$FAKE_DIR/missing" 2>/dev/null; then exit 1; fi
    case "$ref" in *voice-assistant*dev-new) echo sha256:va-new ;; *voice-assistant*) echo sha256:va-old ;; *) echo sha256:nav2 ;; esac ;;
  "image inspect sha256:"*)
    if [ -f "$FAKE_DIR/images.json" ]; then cat "$FAKE_DIR/images.json"; else echo "[]"; echo "Error: No such image" >&2; exit 1; fi ;;
  "tag "*) if [ -f "$FAKE_DIR/tag_fails" ]; then echo "no such image" >&2; exit 1; fi ;;
  "pull --quiet "*)
    ref="${*: -1}"
    if grep -qxF "$ref" "$FAKE_DIR/unpullable" 2>/dev/null; then echo "manifest unknown" >&2; exit 1; fi
    grep -vxF "$ref" "$FAKE_DIR/missing" > "$FAKE_DIR/missing.new" 2>/dev/null
    mv "$FAKE_DIR/missing.new" "$FAKE_DIR/missing"
    echo "$ref" ;;
  *) echo "fake docker: $*" >&2; exit 9 ;;
esac
"""


def _git(root: Path, *arguments: str) -> None:
    subprocess.run(
        ["git", "-c", "user.name=t", "-c", "user.email=t@example.invalid", *arguments],
        cwd=root,
        check=True,
        capture_output=True,
    )


def _board(
    tmp_path: Path,
    nav2_created: datetime,
    voice_volumes: list | None = None,
    voice_created: datetime | None = None,
    voice_started: str | None = None,
) -> tuple[Path, dict[str, str]]:
    repo = tmp_path / "repo"
    project = repo / "docker" / "main"
    (project / "config" / "nav2").mkdir(parents=True)
    (project / "config" / "nav2" / "nav2_params.yaml").write_text("a: 1\n", encoding="utf-8")
    (project / "data").mkdir()
    (project / "data" / "runtime.db").write_text("x", encoding="utf-8")
    _git(repo, "init", "--quiet")
    _git(repo, "add", "docker/main/config")
    _git(repo, "commit", "--quiet", "-m", "config")
    old = (NOW - timedelta(days=2)).timestamp()
    os.utime(project / "config" / "nav2" / "nav2_params.yaml", (old, old))

    fake = tmp_path / "fake"
    fake.mkdir()
    resolved = {
        "name": "main",
        "services": {
            "nav2": {
                "image": _ref("nav2", "dev-new"),
                "volumes": [
                    {"type": "bind", "source": str(project / "config" / "nav2"), "target": "/config"},
                    {"type": "bind", "source": str(project / "data"), "target": "/data"},
                    {"type": "bind", "source": "/dev/shm", "target": "/dev/shm"},
                    {"type": "volume", "source": "maps", "target": "/maps"},
                ],
            },
            "voice-assistant": {"image": _ref("voice-assistant", "dev-new"), "volumes": voice_volumes or []},
        },
    }
    raw = {
        "services": {
            "nav2": {"image": _raw("nav2", "NAV2_TAG")},
            "voice-assistant": {"image": _raw("voice-assistant", "VOICE_ASSISTANT_TAG")},
        }
    }

    def item(identifier, service, tag, image_id, created, started=None):
        record = {
            "Id": identifier,
            "Name": "/" + service,
            "Image": image_id,
            "Created": created.strftime("%Y-%m-%dT%H:%M:%S.123456789Z"),
            "State": {"Running": True},
            "Config": {"Image": _ref(service, tag), "Labels": {"com.docker.compose.service": service}},
        }
        if started is not None:
            record["State"]["StartedAt"] = started
        return record

    inspect = [
        item("c1", "nav2", "dev-old", "sha256:nav2", nav2_created),
        # От настоящих часов: план меряет возраст контейнера по ним (старше суток — пересоздать).
        item(
            "c2",
            "voice-assistant",
            "dev-old",
            "sha256:va-old",
            voice_created or datetime.now(timezone.utc) - timedelta(hours=1),
            voice_started,
        ),
    ]
    (fake / "resolved.json").write_text(json.dumps(resolved), encoding="utf-8")
    (fake / "raw.json").write_text(json.dumps(raw), encoding="utf-8")
    (fake / "inspect.json").write_text(json.dumps(inspect), encoding="utf-8")
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    (bin_dir / "docker").write_text(FAKE_DOCKER, encoding="utf-8")
    (bin_dir / "docker").chmod(0o755)
    env = {
        **os.environ,
        "PATH": f"{bin_dir}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
        "FAKE_DIR": str(fake),
        "FAKE_LOG": str(tmp_path / "docker.log"),
        "NAV2_TAG": "dev-new",
        "VOICE_ASSISTANT_TAG": "dev-new",
    }
    return project, env


def _run_planner(project: Path, env: dict[str, str], *extra: str) -> subprocess.CompletedProcess:
    return subprocess.run(
        ["python3", str(SCRIPT), "env", "--project-dir", str(project), *extra],
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
    )


@needs_posix
def test_board_read_keeps_the_same_image_and_ignores_untracked_files(tmp_path):
    project, env = _board(tmp_path, nav2_created=datetime.now(timezone.utc) - timedelta(hours=1))
    (project / "data" / "runtime.db").write_text("written by the container", encoding="utf-8")
    result = _run_planner(project, env)
    assert result.returncode == 0, result.stderr
    exports = [line for line in result.stdout.splitlines() if line.startswith("export ")]
    assert exports == [
        "export NAV2_TAG=dev-old",
        "export ROBBOX_FORCE_RECREATE=''",
        "export ROBBOX_COMPOSE_PROJECT='main'",
    ]
    calls = (tmp_path / "docker.log").read_text(encoding="utf-8")
    assert "docker tag" not in calls, "без --restore-tags план ничего не меняет на плате"


@needs_posix
def test_board_read_forces_a_service_whose_tracked_config_changed(tmp_path):
    project, env = _board(tmp_path, nav2_created=datetime.now(timezone.utc) - timedelta(hours=1))
    (project / "config" / "nav2" / "nav2_params.yaml").write_text("a: 2\n", encoding="utf-8")
    result = _run_planner(project, env)
    assert result.returncode == 0, result.stderr
    assert "export ROBBOX_FORCE_RECREATE='nav2'" in result.stdout
    assert "nav2_params.yaml" in result.stdout


@needs_posix
def test_board_read_measures_age_from_the_last_start(tmp_path):
    """Выкатка №100: контейнер создан сутки назад, `docker start` полчаса назад — по возрасту не пересоздаётся."""
    real_now = datetime.now(timezone.utc)
    started = (real_now - timedelta(minutes=30)).strftime("%Y-%m-%dT%H:%M:%S.123456789Z")
    aged = real_now - timedelta(hours=30)
    fresh = real_now - timedelta(hours=1)
    project, env = _board(tmp_path, nav2_created=fresh, voice_created=aged, voice_started=started)
    result = _run_planner(project, env)
    assert result.returncode == 0, result.stderr
    assert "export ROBBOX_FORCE_RECREATE=''" in result.stdout

    never = tmp_path / "never"
    never.mkdir()
    project, env = _board(never, nav2_created=fresh, voice_created=aged, voice_started="0001-01-01T00:00:00Z")
    result = _run_planner(project, env)
    assert result.returncode == 0, result.stderr
    assert "export ROBBOX_FORCE_RECREATE='voice-assistant'" in result.stdout, "без StartedAt — от создания, как раньше"
    assert "работает 30 ч" in result.stdout


@needs_posix
def test_board_read_ignores_a_bind_of_the_whole_disk(tmp_path):
    """Выкатка №48: cadvisor с томом `/:/rootfs:ro` пересоздавался из-за правки настроек соседнего сервиса."""
    rootfs = [{"type": "bind", "source": "/", "target": "/rootfs", "read_only": True}]
    project, env = _board(tmp_path, nav2_created=datetime.now(timezone.utc) - timedelta(hours=1), voice_volumes=rootfs)
    (project / "config" / "nav2" / "nav2_params.yaml").write_text("a: 2\n", encoding="utf-8")
    result = _run_planner(project, env)
    assert result.returncode == 0, result.stderr
    assert "export ROBBOX_FORCE_RECREATE='nav2'" in result.stdout, "свой файл настроек — повод, том диска — нет"


@needs_posix
def test_board_read_skips_files_the_stack_does_not_read(tmp_path):
    """Выкатка №56: правка config/site_gateway/ (шлюз — отдельный проект) пересоздала службы Main с томом ./config."""
    project, env = _board(tmp_path, nav2_created=datetime.now(timezone.utc) - timedelta(hours=1))
    (project / "config" / "nav2" / "gateway_only.yaml").write_text("x: 1\n", encoding="utf-8")
    _git(project.parents[1], "add", "docker/main/config/nav2/gateway_only.yaml")
    (project / plan_recreate.IGNORE_FILE).write_text("# комментарий\n\nconfig/nav2/gateway_only.yaml\n", encoding="utf-8")
    result = _run_planner(project, env)
    assert result.returncode == 0, result.stderr
    assert "export ROBBOX_FORCE_RECREATE=''" in result.stdout, "файл, который стек не читает, — не повод"

    (project / "config" / "nav2" / "nav2_params.yaml").write_text("a: 2\n", encoding="utf-8")
    result = _run_planner(project, env)
    assert "export ROBBOX_FORCE_RECREATE='nav2'" in result.stdout
    assert "gateway_only.yaml" not in result.stdout


def test_ignore_patterns_match_nested_paths_from_the_project_dir(tmp_path):
    (tmp_path / plan_recreate.IGNORE_FILE).write_text("config/site_gateway/*\n", encoding="utf-8")
    patterns = plan_recreate.read_ignore(tmp_path)
    assert plan_recreate._ignored(tmp_path / "config" / "site_gateway" / "whitelist.yaml", tmp_path, patterns)
    assert plan_recreate._ignored(tmp_path / "config" / "site_gateway" / "sub" / "a.json5", tmp_path, patterns)
    assert not plan_recreate._ignored(tmp_path / "config" / "nav2" / "nav2_params.yaml", tmp_path, patterns)
    assert not plan_recreate._ignored(Path("/elsewhere/config/site_gateway/x"), tmp_path, patterns)
    assert plan_recreate.read_ignore(tmp_path / "missing") == []


def test_main_stack_ignores_the_site_gateway_settings():
    patterns = plan_recreate.read_ignore(REPO_ROOT / "docker" / "main")
    main = REPO_ROOT / "docker" / "main"
    assert plan_recreate._ignored(main / "config" / "site_gateway" / "whitelist.yaml", main, patterns)
    assert not plan_recreate._ignored(main / "config" / "nav2" / "nav2_params.yaml", main, patterns)


@needs_posix
def test_board_read_restores_a_removed_old_tag_only_when_asked(tmp_path):
    project, env = _board(tmp_path, nav2_created=datetime.now(timezone.utc) - timedelta(hours=1))
    (tmp_path / "fake" / "missing").write_text(_ref("nav2", "dev-old") + "\n", encoding="utf-8")
    result = _run_planner(project, env, "--restore-tags")
    assert result.returncode == 0, result.stderr
    calls = (tmp_path / "docker.log").read_text(encoding="utf-8").splitlines()
    assert f"docker tag {_ref('nav2', 'dev-new')} {_ref('nav2', 'dev-old')}" in calls


@needs_posix
def test_board_read_pulls_a_missing_image_of_a_running_service_before_comparing(tmp_path):
    """Выкатка №46: образа perception под новым тегом на Sound не было (профиль sensors вне preflight) —
    план счёл образ сменившимся. С --pull-missing образ скачивается до сверки, и тег остаётся."""
    project, env = _board(tmp_path, nav2_created=datetime.now(timezone.utc) - timedelta(hours=1))
    (tmp_path / "fake" / "missing").write_text(_ref("nav2", "dev-new") + "\n", encoding="utf-8")

    without = _run_planner(project, env)
    assert without.returncode == 0, without.stderr
    assert "export NAV2_TAG" not in without.stdout
    assert "NAV2_TAG: образ сменился" in without.stdout
    assert "docker pull" not in (tmp_path / "docker.log").read_text(encoding="utf-8"), "без флага план ничего не качает"

    result = _run_planner(project, env, "--pull-missing")
    assert result.returncode == 0, result.stderr
    assert "export NAV2_TAG=dev-old" in result.stdout
    assert f"# скачан образ {_ref('nav2', 'dev-new')}" in result.stdout
    calls = (tmp_path / "docker.log").read_text(encoding="utf-8").splitlines()
    assert [call for call in calls if call.startswith("docker pull")] == [f"docker pull --quiet {_ref('nav2', 'dev-new')}"]


@needs_posix
def test_board_read_keeps_a_rebuilt_image_with_the_same_content(tmp_path):
    """Новый ID, те же слои и настройки запуска: тег остаётся, в отчёте — почему. Сменились слои — образ другой."""
    project, env = _board(tmp_path, nav2_created=datetime.now(timezone.utc) - timedelta(hours=1))
    same = {"RootFS": {"Type": "layers", "Layers": ["sha256:l1"]}, "Config": {"Cmd": ["run"]}, "Os": "linux"}
    images = [
        {"Id": "sha256:va-old", "Created": "2026-12-20T08:48:14Z", **same},
        {"Id": "sha256:va-new", "Created": "2026-12-20T12:40:02Z", **same},
        {"Id": "sha256:nav2", "Created": "2026-12-19T10:00:00Z", **dict(same, RootFS={"Layers": ["sha256:n1"]})},
    ]
    (tmp_path / "fake" / "images.json").write_text(json.dumps(images), encoding="utf-8")
    result = _run_planner(project, env)
    assert result.returncode == 0, result.stderr
    assert "export VOICE_ASSISTANT_TAG=dev-old" in result.stdout
    assert "export NAV2_TAG=dev-old" in result.stdout
    assert "# voice-assistant: ID образа под dev-new другой (va-new против va-old), содержимое то же" in result.stdout

    images[1]["RootFS"] = {"Type": "layers", "Layers": ["sha256:l2"]}
    (tmp_path / "fake" / "images.json").write_text(json.dumps(images), encoding="utf-8")
    result = _run_planner(project, env)
    assert result.returncode == 0, result.stderr
    assert "export VOICE_ASSISTANT_TAG" not in result.stdout
    assert "VOICE_ASSISTANT_TAG: образ сменился (dev-old → dev-new)" in result.stdout
    assert "docker tag" not in (tmp_path / "docker.log").read_text(encoding="utf-8"), "без --restore-tags теги целы"


@needs_posix
@pytest.mark.parametrize("tag_fails", [False, True])
def test_board_read_moves_the_set_tag_to_the_running_image(tmp_path, tag_fails):
    """Тег набора переставляется с близнеца на работающий образ; не вышло — план тот же, причина в отчёте."""
    project, env = _board(tmp_path, nav2_created=datetime.now(timezone.utc) - timedelta(hours=1))
    same = {"RootFS": {"Type": "layers", "Layers": ["sha256:l1"]}, "Config": {"Cmd": ["run"]}, "Os": "linux"}
    images = [{"Id": "sha256:va-old", **same}, {"Id": "sha256:va-new", **same}]
    (tmp_path / "fake" / "images.json").write_text(json.dumps(images), encoding="utf-8")
    if tag_fails:
        (tmp_path / "fake" / "tag_fails").touch()
    result = _run_planner(project, env, "--restore-tags")
    assert result.returncode == 0, result.stderr
    assert "export VOICE_ASSISTANT_TAG=dev-old" in result.stdout
    set_tag = _ref("voice-assistant", "dev-new")
    calls = (tmp_path / "docker.log").read_text(encoding="utf-8").splitlines()
    assert [call for call in calls if call.startswith("docker tag")] == [f"docker tag sha256:va-old {set_tag}"]
    outcome = "остался на близнеце" if tag_fails else "переставлен на работающий образ va-old"
    assert f"# тег {set_tag} {outcome}" in result.stdout


@needs_posix
def test_failed_pull_leaves_the_plan_as_without_the_flag(tmp_path):
    project, env = _board(tmp_path, nav2_created=datetime.now(timezone.utc) - timedelta(hours=1))
    for name in ("missing", "unpullable"):
        (tmp_path / "fake" / name).write_text(_ref("nav2", "dev-new") + "\n", encoding="utf-8")
    result = _run_planner(project, env, "--pull-missing")
    assert result.returncode == 0, result.stderr
    assert "export NAV2_TAG" not in result.stdout
    assert f"# образ {_ref('nav2', 'dev-new')} не скачан (код 1: manifest unknown) — сверка без него" in result.stdout
    assert "NAV2_TAG: образ сменился" in result.stdout


@needs_posix
def test_failed_board_read_is_exit_1_and_prints_no_plan(tmp_path):
    project, env = _board(tmp_path, nav2_created=NOW)
    (tmp_path / "fake" / "resolved.json").write_text("not json", encoding="utf-8")
    result = _run_planner(project, env)
    assert result.returncode == 1
    assert result.stdout == ""
    assert "план не составлен" in result.stderr


# ── up_changed.sh ─────────────────────────────────────────────────────────────────────────────

FAKE_COMPOSE_DOCKER = r"""#!/usr/bin/env bash
echo "docker $*" >> "$FAKE_LOG"
case "$*" in
  "compose --dry-run up -d --pull never --remove-orphans")
    echo " Container nav2 Running"
    [ -n "${FAKE_DRY_ROUTER:-}" ] || { echo " Container zenoh-router Running"; exit 0; }
    echo " Container zenoh-router  Recreate"
    sleep 0.3  # настоящий compose пишет и после «Recreate»: читатель, ушедший на этой строке, обрывает его
    for step in Recreated Starting Started; do echo " Container zenoh-router  $step" || exit 255; done ;;
  "ps --filter label=com.docker.compose.project=main --format {{.Label \"com.docker.compose.service\"}}")
    printf 'nav2\nvoice-assistant\nzenoh-router\n' ;;
  "ps --no-trunc --filter label=com.docker.compose.project=main --format {{.ID}} {{.Names}}")
    if [ -f "$FAKE_STATE/upped" ]; then printf 'id-nav2 nav2\nid-va-2 voice-assistant\nid-z zenoh-router\n';
    else printf 'id-nav2 nav2\nid-va-1 voice-assistant\nid-z zenoh-router\n'; fi ;;
  "ps --no-trunc --format {{.ID}} {{.Names}}") printf 'id-nav2 nav2\nid-va-1 voice-assistant\nid-z zenoh-router\n' ;;
  "ps --no-trunc --format {{.ID}}") printf 'id-nav2\nid-va-2\nid-z\n' ;;
  "compose up -d --pull never --remove-orphans") touch "$FAKE_STATE/upped"; exit "${FAKE_UP_RC:-0}" ;;
  "compose --profile * up -d --force-recreate --no-deps --pull never"*) ;;
  *) echo "fake docker: $*" >&2; exit 9 ;;
esac
"""


def _deploy_dir(tmp_path: Path, plan_output: str, plan_rc: int = 0) -> tuple[Path, dict[str, str]]:
    scripts = tmp_path / "scripts" / "deploy"
    scripts.mkdir(parents=True)
    shutil.copy(UP_CHANGED, scripts / "up_changed.sh")
    shutil.copy(STOP_REPORT, scripts / "stop_report.sh")
    (scripts / "plan_recreate.py").write_text(
        "import os, sys\n"
        "with open(os.environ['FAKE_LOG'], 'a', encoding='utf-8') as log:\n"
        "    log.write('plan ' + ' '.join(sys.argv[1:]) + '\\n')\n"
        f"sys.stdout.write({plan_output!r})\nsys.exit({plan_rc})\n",
        encoding="utf-8",
    )
    (scripts / "deployed_env.sh").write_text('echo "record NAV2_TAG=${NAV2_TAG:-}" >> "$FAKE_LOG"\n', encoding="utf-8")
    project = tmp_path / "docker" / "main"
    project.mkdir(parents=True)
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    (bin_dir / "docker").write_text(FAKE_COMPOSE_DOCKER, encoding="utf-8")
    (bin_dir / "docker").chmod(0o755)
    state = tmp_path / "state"
    state.mkdir()
    env = {
        "PATH": f"{bin_dir}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
        "FAKE_LOG": str(tmp_path / "docker.log"),
        "FAKE_STATE": str(state),
        "HOME": str(tmp_path),
    }
    return project, env


PLAN = textwrap.dedent(
    """\
    # plan_recreate: проект main
    # тег NAV2_TAG=dev-old остаётся: под dev-new тот же образ — nav2
    export NAV2_TAG=dev-old
    export ROBBOX_FORCE_RECREATE='voice-assistant'
    export ROBBOX_COMPOSE_PROJECT='main'
    """
)


def _up(project: Path, env: dict[str, str]) -> subprocess.CompletedProcess:
    return subprocess.run(
        ["bash", str(project.parents[1] / "scripts" / "deploy" / "up_changed.sh"), "--label", "Main Pi"],
        cwd=project,
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
    )


@needs_posix
def test_up_changed_records_the_kept_tags_then_lets_compose_decide_then_forces_the_list(tmp_path):
    project, env = _deploy_dir(tmp_path, PLAN)
    result = _up(project, env)
    assert result.returncode == 0, result.stdout + result.stderr
    calls = [
        line
        for line in (tmp_path / "docker.log").read_text(encoding="utf-8").splitlines()
        if line.startswith(("plan", "record", "docker compose"))
    ]
    assert calls == [
        "plan env --restore-tags --pull-missing",
        "record NAV2_TAG=dev-old",
        "docker compose --dry-run up -d --pull never --remove-orphans",
        "docker compose --profile * up -d --force-recreate --no-deps --pull never voice-assistant",
        "docker compose up -d --pull never --remove-orphans",
    ]
    assert "# тег NAV2_TAG=dev-old остаётся" in result.stdout
    assert "up_changed [Main Pi]: пересозданы: voice-assistant; не тронуто: 2" in result.stdout


@needs_posix
def test_up_changed_recreates_the_whole_board_when_compose_would_recreate_the_router(tmp_path):
    project, env = _deploy_dir(tmp_path, PLAN.replace("'voice-assistant'", "''"))
    env["FAKE_DRY_ROUTER"] = "1"
    result = _up(project, env)
    assert result.returncode == 0, result.stdout + result.stderr
    calls = [line for line in (tmp_path / "docker.log").read_text(encoding="utf-8").splitlines() if "--force-recreate" in line]
    assert calls == [
        "docker compose --profile * up -d --force-recreate --no-deps --pull never nav2 voice-assistant zenoh-router"
    ]
    assert "роутер zenoh пересоздаётся (настройки compose)" in result.stdout


@needs_posix
def test_up_changed_without_a_plan_touches_nothing_and_says_so(tmp_path):
    project, env = _deploy_dir(tmp_path, "", plan_rc=1)
    result = _up(project, env)
    assert result.returncode == 3
    assert "выкатка перезапустит стек целиком" in result.stdout
    log = tmp_path / "docker.log"
    assert not log.exists() or "compose" not in log.read_text(encoding="utf-8")


@needs_posix
def test_up_changed_returns_the_compose_code(tmp_path):
    project, env = _deploy_dir(tmp_path, PLAN.replace("'voice-assistant'", "''"))
    env["FAKE_UP_RC"] = "17"
    result = _up(project, env)
    assert result.returncode == 17
    assert "--force-recreate" not in (tmp_path / "docker.log").read_text(encoding="utf-8")
