"""План переключения одной роли по digest: офлайн, без docker и без compose up."""

from __future__ import annotations

import copy

import pytest
from chuangong import release_format as rf
from chuangong.role_switch import (
    CHECK_CONTAINER_LOGS,
    CHECK_CONTAINER_STATUS,
    CHECK_ROS2_TOPICS,
    ROLE_ACTIONS,
    ROLE_CHECKS,
    HealthResult,
    RoleSwitchError,
    execute_role,
    plan_role,
)
from fakes import FakeDocker


def _release_fixture(name: str = "2026.11.09-1") -> dict:
    """Изолированная фикстура подписанного по схеме release.yaml (без сети/реестра)."""
    roles = {}
    for role in rf.ROLES:
        # digest зависит от имени релиза: прежний бандл отличим от нового (#4917).
        seed = format(abs(hash(name)) % 10**16, "016d")
        if role == "vision":
            digest0, digest1 = (seed + "1" * 48), (seed + "2" * 48)
        elif role == "sound":
            digest0, digest1 = (seed + "3" * 48), (seed + "4" * 48)
        else:
            digest0, digest1 = (seed + "5" * 48), (seed + "6" * 48)
        roles[role] = {
            "bundle": {
                "file": rf.bundle_file_name(role, name),
                "sha256": "d" * 64,
                "size": 128,
            },
            "images": {
                f"{role}-svc0": f"registry.example/krikz/rob_box@sha256:{digest0}",
                f"{role}-svc1": f"registry.example/krikz/rob_box@sha256:{digest1}",
            },
            "external_images": [],
            "resource_pack": None,
            "migrations": ([f"scripts/setup/ensure_{role}.sh"] if role == "vision" else []),
        }
    release = {
        "schema": 1,
        "release": name,
        "channel": "dev",
        "git": "abc1234",
        "created": "2026-11-09T12:00:00Z",
        "image_tag": "dev-abc1234",
        "docker_tag": "dev",
        "roles": roles,
        "compat": {"min_previous": None},
    }
    rf.validate(release)
    return release


def test_plan_role_uses_digest_images_and_deploy_checks():
    release = _release_fixture()
    plan = plan_role(release, "vision")

    assert plan["state"] == "role_switch_planned"
    assert plan["execute"] is False
    assert plan["role"] == "vision"
    assert plan["release"] == release["release"]
    assert plan["checks"] == list(ROLE_CHECKS)
    assert CHECK_CONTAINER_STATUS in plan["checks"]
    assert CHECK_CONTAINER_LOGS in plan["checks"]
    assert CHECK_ROS2_TOPICS in plan["checks"]
    assert plan["expected_topics"] == ["/camera/camera/color/image_raw/compressed"]

    assert set(plan["images"]) == {"vision-svc0", "vision-svc1"}
    for ref in plan["images"].values():
        assert "@sha256:" in ref
        assert ":" + release["image_tag"] not in ref
        assert not ref.endswith(":" + release["docker_tag"])

    assert len(plan["plan"]) == 1
    step = plan["plan"][0]
    assert step["op"] == "switch_role"
    assert step["execute"] is False
    assert step["actions"] == list(ROLE_ACTIONS)
    # switch_current — последним: указатели двигаются после compose_up и проверок (#4917).
    assert step["actions"] == [
        "compose_down",
        "host_migrations",
        "compose_up",
        "switch_current",
    ]
    assert step["images"] == plan["images"]
    assert step["checks"] == list(ROLE_CHECKS)
    assert step["migrations"] == ["scripts/setup/ensure_vision.sh"]
    assert "compose up" not in str(plan).lower() or step["execute"] is False


def test_plan_role_sound_and_main_topic_expectations():
    release = _release_fixture()
    sound = plan_role(release, "sound")
    main = plan_role(release, "main")

    assert sound["expected_topics"] == ["/voice/stt/utterance"]
    assert (
        sound["images"]["sound-svc0"].split("@sha256:")[1]
        != plan_role(_release_fixture("2026.11.01-9"), "sound")["images"]["sound-svc0"].split("@sha256:")[1]
    )
    assert main["expected_topics"] == []
    assert "@sha256:" in main["images"]["main-svc0"]
    assert sound["plan"][0]["op"] == "switch_role"
    assert main["plan"][0]["op"] == "switch_role"


def test_unhealthy_health_plans_rollback_to_previous_not_success():
    release = _release_fixture("2026.11.10-1")
    previous = "2026.11.09-1"
    health = HealthResult("unhealthy", "check_container_status: vision-svc0 restarting")

    plan = plan_role(release, "vision", previous=previous, health=health)

    assert plan["state"] == "rollback_planned"
    assert plan["state"] != "role_switch_planned"
    assert plan["reason"] == "health_check_failed"
    assert plan["detail"] == health.detail
    assert plan["release"] == previous
    assert plan["failed_release"] == "2026.11.10-1"
    assert plan["previous"] == previous
    assert plan["execute"] is False
    assert plan["health"] == {"status": "unhealthy", "detail": health.detail}
    assert len(plan["plan"]) == 1
    step = plan["plan"][0]
    assert step["op"] == "rollback"
    assert step["release"] == previous
    assert step["from_release"] == "2026.11.10-1"
    assert step["execute"] is False
    assert step["actions"] == list(ROLE_ACTIONS)
    assert step["checks"] == list(ROLE_CHECKS)
    # Не «успех»: нет switch_role на failed release.
    assert all(s["op"] != "switch_role" for s in plan["plan"])


def test_unhealthy_without_previous_is_blocked_not_success():
    release = _release_fixture()
    plan = plan_role(release, "vision", health=HealthResult("unhealthy", "no topics"))

    assert plan["state"] == "blocked"
    assert plan["reason"] == "no_previous"
    assert plan["plan"] == []
    assert plan["execute"] is False


def test_tag_image_rejected_even_if_schema_bypassed():
    release = _release_fixture()
    broken = copy.deepcopy(release)
    broken["roles"]["vision"]["images"]["vision-svc0"] = "registry.example/krikz/rob_box:dev-abc1234"
    # validate не пропустит — обходим через подмену после validate в plan_role:
    # plan_role сам валидирует, поэтому ловим bad_release/image_not_digest.
    with pytest.raises(RoleSwitchError) as exc:
        plan_role(broken, "vision")
    assert exc.value.reason in ("bad_release", "image_not_digest")


def test_unknown_role_rejected():
    release = _release_fixture()
    with pytest.raises(RoleSwitchError, match="bad_role"):
        plan_role(release, "katana")


def test_execute_role_records_compose_by_digest_and_marks_switched(tmp_path):
    release = _release_fixture()
    # topics = ROLE_EXPECTED_TOPICS["vision"]; фейк «видит» список, не ros2.
    docker = FakeDocker(topics=["/camera/camera/color/image_raw/compressed"])
    project = tmp_path / "docker" / "vision"
    project.mkdir(parents=True)
    state_dir = tmp_path / "var" / "chuangong"
    state_dir.mkdir(parents=True)

    result = execute_role(
        release,
        "vision",
        docker=docker,
        project_dir=project,
        state_dir=state_dir,
        previous="2026.11.08-1",
        health_after=HealthResult("healthy", "check_container_status: ok"),
    )

    assert result["state"] == "role_switched"
    assert result["execute"] is True
    assert result["health"]["status"] == "healthy"
    assert result["plan"][0]["op"] == "switch_role"
    assert result["plan"][0]["execute"] is True
    images = release["roles"]["vision"]["images"]
    assert ("compose_down", str(project)) in docker.commands
    assert ("compose_up", str(project), images) in docker.commands
    actions = [c["action"] for c in result["commands"]]
    # Указатель current меняется последним: после compose_up и всех проверок роли (#4917).
    assert actions == [
        "compose_down",
        "host_migrations",
        "compose_up",
        CHECK_CONTAINER_STATUS,
        CHECK_CONTAINER_LOGS,
        CHECK_ROS2_TOPICS,
        "switch_current",
    ]
    assert result["commands"][1]["migrations"] == ["scripts/setup/ensure_vision.sh"]
    # digest, не тег канала
    up = next(c for c in result["commands"] if c["action"] == "compose_up")
    for ref in up["images"].values():
        assert "@sha256:" in ref
    # ROLE_CHECKS реально вызваны на FakeDocker после compose_up
    assert ("check_container_status", "vision-svc0") in docker.commands
    assert ("check_container_logs", "vision-svc0") in docker.commands
    assert (
        "check_ros2_topics",
        ["/camera/camera/color/image_raw/compressed"],
        "vision-svc0",
    ) in docker.commands


def test_compose_up_applies_digest_images_env_not_tags(tmp_path):
    """FakeDocker.compose_up запоминает service→digest; пустой images не становится тегом."""
    release = _release_fixture()
    # topics — ROLE_CHECKS после up; иначе check fail, не role_switched
    docker = FakeDocker(topics=["/camera/camera/color/image_raw/compressed"])
    project = tmp_path / "docker" / "vision"
    project.mkdir(parents=True)
    state_dir = tmp_path / "var" / "chuangong"
    state_dir.mkdir(parents=True)
    # фиктивный digest (формат is_pinned_ref / _PINNED_REF), не боевой sha
    zero_digest = "sha256:" + ("0" * 64)
    pinned = {
        "vision-svc0": f"registry.example/krikz/rob_box@{zero_digest}",
        "vision-svc1": f"registry.example/krikz/rob_box@sha256:{'1' * 64}",
    }
    release["roles"]["vision"]["images"] = pinned
    rf.validate(release)

    result = execute_role(
        release,
        "vision",
        docker=docker,
        project_dir=project,
        state_dir=state_dir,
        previous="2026.11.08-1",
        health_after=HealthResult("healthy", "ok"),
    )

    assert result["state"] == "role_switched"
    # один и тот же словарь: журнал commands и атрибут фейка
    up = next(c for c in result["commands"] if c["action"] == "compose_up")
    assert up["images"] == pinned
    assert docker.compose_up_images == pinned
    assert ("compose_up", str(project), pinned) in docker.commands
    for ref in docker.compose_up_images.values():
        assert "@sha256:" in ref
        # формат name@sha256:64hex (как _PINNED_REF / is_pinned_ref)
        _name, dig = ref.split("@", 1)
        assert dig.startswith("sha256:") and len(dig) == 7 + 64
        hexpart = dig.removeprefix("sha256:")
        assert len(hexpart) == 64 and all(c in "0123456789abcdef" for c in hexpart)
    # пустой/None — пустой dict, без подстановки тегов канала
    docker.compose_up(project, images=None)
    assert docker.compose_up_images == {}
    docker.compose_up(project, images={})
    assert docker.compose_up_images == {}
    assert "dev" not in str(docker.compose_up_images)
    assert "latest" not in str(docker.compose_up_images)


def test_execute_role_unhealthy_after_up_runs_rollback_not_success(tmp_path):
    release = _release_fixture("2026.11.10-1")
    previous = "2026.11.09-1"
    # checks forward pass (topics ok), health_after unhealthy → rollback + checks again
    docker = FakeDocker(topics=["/camera/camera/color/image_raw/compressed"])
    project = tmp_path / "docker" / "vision"
    project.mkdir(parents=True)
    state_dir = tmp_path / "var" / "chuangong"
    state_dir.mkdir(parents=True)
    health = HealthResult("unhealthy", "check_container_status: vision-svc0 restarting")

    # project_dir — чекаут (legacy_root/docker/role). Без releases_root откат шёл бы
    # в чекаут/<релиз>/docker/role, а не в бандл. С releases_root — в бандл (#5202).
    releases_root = tmp_path / "opt" / "rob_box" / "releases"
    result = execute_role(
        release,
        "vision",
        docker=docker,
        project_dir=project,
        state_dir=state_dir,
        previous=previous,
        health_after=health,
        previous_release=_release_fixture(previous),
        releases_root=releases_root,
    )

    # Откат исполнен и проверен: это role_rolled_back, а не план (rollback_planned — только dry-run).
    assert result["state"] == "role_rolled_back", (result.get("reason"), result.get("detail"))
    assert result["state"] != "role_switched"
    assert result["state"] != "role_switch_planned"
    assert result["reason"] == "health_check_failed"
    assert result["release"] == previous
    assert result["failed_release"] == "2026.11.10-1"
    assert result["execute"] is True
    assert len(result["plan"]) == 1
    assert result["plan"][0]["op"] == "rollback"
    assert result["plan"][0]["release"] == previous
    # Откат поднимает прежний бандл по его digest и из каталога бандла, не из чекаута (#5202).
    bundle_compose = releases_root / previous / "vision" / "docker" / "vision"
    ups = [c for c in result["commands"] if c["action"] == "compose_up"]
    assert len(ups) == 2
    assert ups[1]["images"] != ups[0]["images"]
    assert ups[1]["dir"] == str(bundle_compose)
    assert str(project) not in ups[1]["dir"]
    assert all(s["op"] != "switch_role" for s in result["plan"])
    # switch attempt + rollback: compose_down/up twice
    downs = [c for c in docker.commands if c[0] == "compose_down"]
    ups = [c for c in docker.commands if c[0] == "compose_up"]
    assert len(downs) == 2 and len(ups) == 2
    actions = [c["action"] for c in result["commands"]]
    assert actions.count("compose_down") == 2
    assert actions.count("compose_up") == 2
    assert "switch_current" in actions
    # ROLE_CHECKS на forward и на rollback
    assert actions.count(CHECK_CONTAINER_STATUS) == 2
    assert actions.count(CHECK_CONTAINER_LOGS) == 2
    assert actions.count(CHECK_ROS2_TOPICS) == 2


def test_execute_role_role_checks_pass_all_called(tmp_path):
    """PASS: после compose_up все ROLE_CHECKS вызваны на FakeDocker → role_switched."""
    release = _release_fixture()
    docker = FakeDocker(topics=["/camera/camera/color/image_raw/compressed"])
    project = tmp_path / "docker" / "vision"
    project.mkdir(parents=True)
    state_dir = tmp_path / "var" / "chuangong"
    state_dir.mkdir(parents=True)

    result = execute_role(
        release,
        "vision",
        docker=docker,
        project_dir=project,
        state_dir=state_dir,
        previous="2026.11.08-1",
        health_after=HealthResult("healthy", "ok"),
    )

    assert result["state"] == "role_switched"
    assert result["state"] != "blocked"
    assert result.get("reason") != "role_check_failed"
    check_actions = [c["action"] for c in result["commands"] if c["action"] in ROLE_CHECKS]
    assert check_actions == list(ROLE_CHECKS)
    assert all(c.get("ok") is True for c in result["commands"] if c["action"] in ROLE_CHECKS)
    # запись на docker-фейке (не только в plan.checks)
    assert ("check_container_status", "vision-svc0") in docker.commands
    assert ("check_container_logs", "vision-svc0") in docker.commands
    assert (
        "check_ros2_topics",
        ["/camera/camera/color/image_raw/compressed"],
        "vision-svc0",
    ) in docker.commands
    # compose_up images по-прежнему digest
    up = next(c for c in result["commands"] if c["action"] == "compose_up")
    for ref in up["images"].values():
        assert "@sha256:" in ref


def test_execute_role_asks_real_docker_for_the_container_not_the_directory(tmp_path):
    """Реальный DockerCli проверяет контейнер по имени. Каталог — не health.

    #4930: check_container_status(container) читает docker inspect. execute_role
    передавал project_dir, и на живом docker проверка падала до всякого health.
    """
    from chuangong.role_switch import execute_role
    from chuangong.stage import DockerCli

    project = tmp_path / "proj"
    project.mkdir()
    seen = []
    docker = DockerCli()
    docker.check_container_status = lambda container: seen.append(("status", container)) or None
    docker.check_container_logs = lambda container: seen.append(("logs", container)) or None
    docker.check_ros2_topics = lambda topics, container=None: seen.append(("topics", container)) or None
    docker.compose_down = lambda project_dir: None
    docker.compose_up = lambda project_dir, images=None, image_tag=None: None

    execute_role(_release_fixture(), "vision", docker=docker, project_dir=project, state_dir=tmp_path / "state")

    assert seen, "проверок не было"
    assert all(isinstance(arg, str) and arg != str(project) for _, arg in seen), seen


def test_execute_role_role_check_fail_is_blocked_not_success(tmp_path):
    """FAIL path: check_container_status fail → blocked, не role_switched."""
    release = _release_fixture()
    docker = FakeDocker(
        topics=["/camera/camera/color/image_raw/compressed"],
        check_errors={CHECK_CONTAINER_STATUS: "vision-svc0 restarting"},
    )
    project = tmp_path / "docker" / "vision"
    project.mkdir(parents=True)
    state_dir = tmp_path / "var" / "chuangong"
    state_dir.mkdir(parents=True)

    result = execute_role(
        release,
        "vision",
        docker=docker,
        project_dir=project,
        state_dir=state_dir,
        previous="2026.11.08-1",
        health_after=HealthResult("healthy", "would-be-ok"),
    )

    assert result["state"] == "blocked"
    assert result["state"] != "role_switched"
    assert result["reason"] == "role_check_failed"
    assert CHECK_CONTAINER_STATUS in result["detail"]
    assert "vision-svc0 restarting" in result["detail"]
    assert result["execute"] is True
    # status вызван и упал; logs/topics после fail не идут
    actions = [c["action"] for c in result["commands"]]
    assert CHECK_CONTAINER_STATUS in actions
    assert CHECK_CONTAINER_LOGS not in actions
    assert CHECK_ROS2_TOPICS not in actions
    status_cmd = next(c for c in result["commands"] if c["action"] == CHECK_CONTAINER_STATUS)
    assert status_cmd["ok"] is False
    assert ("check_container_status", "vision-svc0") in docker.commands
    # health_after не применялся: fail checks раньше; health из plan (not_verified)
    assert result["health"]["status"] != "healthy"
    # previous назван, а его релиз (digest) не передан: откат не начинается — иначе
    # compose_down остановил бы стек, а поднять прежний было бы нечем.
    assert result["rollback_unavailable"] == "previous_release_missing"
    assert [c[0] for c in docker.commands].count("compose_down") == 1


def test_execute_role_topics_check_reads_fake_list_not_ros2(tmp_path):
    """topics-check: фейк читает заранее заданный список; mismatch → FAIL (не живой ros2)."""
    release = _release_fixture()
    # expected vision topic есть в ROLE_EXPECTED_TOPICS; фейк «видит» другой набор
    docker = FakeDocker(topics=["/other/topic"])
    project = tmp_path / "docker" / "vision"
    project.mkdir(parents=True)
    state_dir = tmp_path / "var" / "chuangong"
    state_dir.mkdir(parents=True)

    result = execute_role(
        release,
        "vision",
        docker=docker,
        project_dir=project,
        state_dir=state_dir,
        health_after=HealthResult("healthy", "ok"),
    )

    assert result["state"] == "blocked"
    assert result["reason"] == "role_check_failed"
    assert CHECK_ROS2_TOPICS in result["detail"]
    assert "/camera/camera/color/image_raw/compressed" in result["detail"]
    topics_cmd = next(c for c in result["commands"] if c["action"] == CHECK_ROS2_TOPICS)
    assert topics_cmd["ok"] is False
    assert topics_cmd["expected_topics"] == ["/camera/camera/color/image_raw/compressed"]
    assert (
        "check_ros2_topics",
        ["/camera/camera/color/image_raw/compressed"],
        "vision-svc0",
    ) in docker.commands


def test_activate_dry_run_uses_plan_role_steps(tmp_path, world):
    """Штатный activate dry-run зовёт plan_role — шаги switch_role с digest, не второй список."""
    import json

    from chuangong import state as st
    from chuangong.agent import Config, Deps
    from chuangong.stage import RoleStager
    from chuangong.state import Mode
    from fakes import FakeZenoh

    cfg = Config(
        robot_id="RBXU100001",
        node="vision",
        pubkey=world.pubkey,
        state_dir=tmp_path / "var" / "chuangong",
        releases_root=tmp_path / "opt" / "releases",
        legacy_root=tmp_path / "legacy",
        docker_root=tmp_path,
        hil_lock=tmp_path / "hil.lock",
        reserve_bytes=0,
    )
    docker = FakeDocker()
    deps = Deps(world.registry, docker, FakeZenoh(), disk_free=lambda p: 1 << 40)
    RoleStager(
        deps.registry,
        deps.docker,
        cfg.releases_root,
        cfg.docker_root,
        cfg.reserve_bytes,
        deps.disk_free,
    ).run(world.release, cfg.node)
    rec = st.new_record(cfg.robot_id, cfg.node, cfg.channel, Mode.OBSERVE, None)
    rec["current"] = "2026.11.08-1"
    st.save(cfg.state_file, rec)

    from chuangong.activation import ActivationMachine

    out = ActivationMachine(cfg, deps).activate(world.release["release"])

    assert out["state"] == "activation_planned"
    assert [s["op"] for s in out["plan"]] == [
        "switch_role",
        "switch_role",
        "switch_role",
    ]
    assert [s["role"] for s in out["plan"]] == ["vision", "sound", "main"]
    # actions/images пришли из plan_role, не из локальной копии в activation
    from chuangong.role_switch import ROLE_ACTIONS, plan_role

    direct = plan_role(world.release, "vision", previous="2026.11.08-1")
    assert out["plan"][0]["actions"] == list(ROLE_ACTIONS) == direct["plan"][0]["actions"]
    assert out["plan"][0]["images"] == direct["plan"][0]["images"]
    assert out["plan"][0]["checks"] == direct["plan"][0]["checks"]
    assert json.loads(cfg.state_file.read_text(encoding="utf-8"))["current"] == "2026.11.08-1"


def test_execute_role_switch_current_advances_pointers(tmp_path):
    """switch_current реально двигает current/previous через pointers.advance."""
    from chuangong import pointers

    release = _release_fixture("2026.11.10-1")
    previous = "2026.11.09-1"
    state_dir = tmp_path / "var" / "chuangong"
    state_dir.mkdir(parents=True)
    (state_dir / "current").write_text(previous + "\n", encoding="utf-8")
    # topics — ROLE_CHECKS после up; advance сам по switch_current, checks не мешают
    docker = FakeDocker(topics=["/camera/camera/color/image_raw/compressed"])
    project = tmp_path / "docker" / "vision"
    project.mkdir(parents=True)

    result = execute_role(
        release,
        "vision",
        docker=docker,
        project_dir=project,
        state_dir=state_dir,
        previous=previous,
        health_after=HealthResult("healthy", "ok"),
    )

    assert result["state"] == "role_switched"
    assert pointers.load(state_dir) == ("2026.11.10-1", previous)
    switch = next(c for c in result["commands"] if c["action"] == "switch_current")
    assert switch["release"] == "2026.11.10-1"
    assert switch["current"] == "2026.11.10-1"
    assert switch["previous"] == previous


def test_rollback_compose_up_uses_bundle_dir_under_releases_root(tmp_path):
    """Откат: docker.compose_up получает каталог бандла, не чекаут (#5202).

    Раскладка: releases_root/<релиз>/<role>/docker/<role>. Точный путь пинится,
    чтобы сдвиг parent.parent снова не прошёл незамеченным.
    """
    release = _release_fixture("2026.11.10-1")
    previous = "2026.11.09-1"
    docker = FakeDocker(topics=["/camera/camera/color/image_raw/compressed"])
    # Чекаут, как ActivationMachine передаёт legacy_root/docker/<role>.
    project = tmp_path / "home" / "ros2" / "rob_box_project" / "docker" / "vision"
    project.mkdir(parents=True)
    state_dir = tmp_path / "var" / "chuangong"
    state_dir.mkdir(parents=True)
    releases_root = tmp_path / "opt" / "rob_box" / "releases"

    result = execute_role(
        release,
        "vision",
        docker=docker,
        project_dir=project,
        state_dir=state_dir,
        previous=previous,
        health_after=HealthResult("unhealthy", "vision-svc0 restarting"),
        previous_release=_release_fixture(previous),
        releases_root=releases_root,
    )

    expected = "/opt/rob_box/releases/2026.11.09-1/vision/docker/vision"
    # Путь относительно tmp, но хвост — ровно раскладка бандла, не чекаут.
    assert str(releases_root / previous / "vision" / "docker" / "vision").endswith(expected)
    ups = [c for c in docker.commands if c[0] == "compose_up"]
    assert len(ups) == 2
    assert ups[0][1] == str(project)
    assert ups[1][1] == str(releases_root / previous / "vision" / "docker" / "vision")
    assert "rob_box_project" not in ups[1][1]
    assert result["state"] == "role_rolled_back"
    # main-роль: тот же закон, другой узел бандла.
    main_docker = FakeDocker(topics=[])
    execute_role(
        release,
        "main",
        docker=main_docker,
        project_dir=tmp_path / "checkout" / "docker" / "main",
        state_dir=state_dir,
        previous=previous,
        health_after=HealthResult("unhealthy", "main restarting"),
        previous_release=_release_fixture(previous),
        releases_root=releases_root,
    )
    main_ups = [c for c in main_docker.commands if c[0] == "compose_up"]
    assert main_ups[1][1] == str(releases_root / previous / "main" / "docker" / "main")


def test_rollback_without_releases_root_keeps_legacy_project_dir_path(tmp_path):
    """Без releases_root путь отката прежний: project_dir.parent.parent/<релиз>/docker/<role>.

    Дефолт keyword не ломает текущий вызов. Это не каталог бандла — задокументировано
    в docstring ``execute_role`` / ``_rollback_compose_dir``.
    """
    from chuangong.role_switch import execute_role as fn

    assert "releases_root" in fn.__doc__
    assert "None" in fn.__doc__
    release = _release_fixture("2026.11.10-1")
    previous = "2026.11.09-1"
    docker = FakeDocker(topics=["/camera/camera/color/image_raw/compressed"])
    project = tmp_path / "legacy" / "docker" / "vision"
    project.mkdir(parents=True)
    state_dir = tmp_path / "var"
    state_dir.mkdir()

    execute_role(
        release,
        "vision",
        docker=docker,
        project_dir=project,
        state_dir=state_dir,
        previous=previous,
        health_after=HealthResult("unhealthy", "restarting"),
        previous_release=_release_fixture(previous),
    )

    legacy = project.parent.parent / previous / "docker" / "vision"
    ups = [c for c in docker.commands if c[0] == "compose_up"]
    assert ups[1][1] == str(legacy)
    assert ups[1][1] != str(tmp_path / "opt" / "rob_box" / "releases" / previous / "vision" / "docker" / "vision")


def test_plan_role_does_not_advance_pointers(tmp_path):
    """dry-run plan_role не трогает указатели на диске."""
    from chuangong import pointers

    release = _release_fixture("2026.11.10-1")
    previous = "2026.11.09-1"
    state_dir = tmp_path / "var" / "chuangong"
    state_dir.mkdir(parents=True)
    (state_dir / "current").write_text(previous + "\n", encoding="utf-8")

    plan = plan_role(release, "vision", previous=previous)

    assert plan["execute"] is False
    assert plan["state"] == "role_switch_planned"
    assert pointers.load(state_dir) == (previous, None)
    assert not (state_dir / "previous").exists()


def test_execute_role_switch_current_advance_error_is_not_success(tmp_path):
    """Падение advance — не «успех» и не трассировка: итог роли называет действие и причину."""
    release = _release_fixture("2026.11.10-1")
    state_dir = tmp_path / "var" / "chuangong"
    state_dir.mkdir(parents=True)
    # symlink current → advance обязан упасть compose_symlink_untouched
    (state_dir / "current").symlink_to(tmp_path / "elsewhere")
    # topics заданы: проверки роли проходят, и исполнитель доходит до switch_current —
    # он идёт последним (#4917).
    docker = FakeDocker(topics=["/camera/camera/color/image_raw/compressed"])
    project = tmp_path / "docker" / "vision"
    project.mkdir(parents=True)

    result = execute_role(
        release,
        "vision",
        docker=docker,
        project_dir=project,
        state_dir=state_dir,
        previous="2026.11.09-1",
        health_after=HealthResult("healthy", "ok"),
    )

    assert result["state"] == "blocked"
    assert result["state"] != "role_switched"
    assert result["reason"] == "step_failed"
    assert result["detail"]["action"] == "switch_current"
    assert result["detail"]["error"] == "compose_symlink_untouched"
    # Релиз прежнего стека не передан — откатываться нечем, исполнитель говорит это прямо.
    assert result["rollback_unavailable"] == "previous_release_missing"
    failed = result["commands"][-1]
    assert failed["action"] == "switch_current" and failed["ok"] is False


# --- #4917: current меняется только после проверок; сбой после начала переключения → откат ---

VISION_TOPIC = "/camera/camera/color/image_raw/compressed"


def _pointer_case(tmp_path, *, docker):
    """Роль vision, current = прежний релиз, previous пуст. Возвращает всё нужное тесту."""
    release = _release_fixture("2026.11.10-1")
    previous = "2026.11.09-1"
    state_dir = tmp_path / "var" / "chuangong"
    state_dir.mkdir(parents=True)
    (state_dir / "current").write_text(previous + "\n", encoding="utf-8")
    project = tmp_path / "docker" / "vision"
    project.mkdir(parents=True)
    kwargs = {
        "docker": docker,
        "project_dir": project,
        "state_dir": state_dir,
        "previous": previous,
        "previous_release": _release_fixture(previous),
        "releases_root": tmp_path / "opt" / "rob_box" / "releases",
    }
    return release, previous, state_dir, kwargs


def _bundle_dir(kwargs, previous):
    return str(kwargs["releases_root"] / previous / "vision" / "docker" / "vision")


class _FailsOn(FakeDocker):
    """Фейк с отказами, как у DockerCli: StageError из compose_*, строка из check_*.

    ``bad_images`` — образы релиза, который «не поднимается»: compose_up с ними падает
    (``up=True``) или проверка статуса после него не проходит (``check=True``).
    ``down_fails`` — сколько первых compose_down упадёт; ``up_always`` — падает любой compose_up.
    """

    def __init__(self, bad_images=None, *, up=False, check=False, down_fails=0, up_always=False, **kwargs):
        super().__init__(**kwargs)
        self.bad_images = dict(bad_images or {})
        self.up = up
        self.check = check
        self.down_fails = down_fails
        self.up_always = up_always

    def compose_down(self, project_dir):
        from chuangong.stage import StageError

        super().compose_down(project_dir)
        if self.down_fails > 0:
            self.down_fails -= 1
            raise StageError("compose_down_failed", "демон не отвечает (фейк)", dir=str(project_dir))

    def compose_up(self, project_dir, images=None):
        from chuangong.stage import StageError

        super().compose_up(project_dir, images=images)
        if self.up_always or (self.up and dict(images or {}) == self.bad_images):
            raise StageError("compose_up_failed", "нет образа (фейк)", dir=str(project_dir))

    def check_container_status(self, container):
        forced = super().check_container_status(container)
        if forced is None and self.check and self.compose_up_images == self.bad_images:
            return f"{container} restarting"
        return forced


def test_compose_up_failure_restores_the_previous_release(tmp_path):
    """compose_up нового релиза упал — роль не остаётся без стека: поднят прежний бандл.

    До правки StageError уходил наверх: compose_down уже прошёл, стек стоял, а cmd_c1
    ловит только ValueError — процесс падал с трассировкой.
    """
    from chuangong import pointers

    release = _release_fixture("2026.11.10-1")
    docker = _FailsOn(release["roles"]["vision"]["images"], up=True, topics=[VISION_TOPIC])
    release, previous, state_dir, kwargs = _pointer_case(tmp_path, docker=docker)

    result = execute_role(release, "vision", health_after=HealthResult("healthy", "ok"), **kwargs)

    assert result["state"] == "role_rolled_back", result
    assert result["reason"] == "step_failed"
    assert result["detail"] == {"action": "compose_up", "error": "compose_up_failed", "detail": "нет образа (фейк)"}
    assert result["failed_release"] == "2026.11.10-1"
    assert result["release"] == previous
    # Сбойное действие осталось в журнале, а не пропало вместе с исключением.
    failed = [c for c in result["commands"] if c.get("ok") is False]
    assert failed == [
        {"action": "compose_up", "ok": False, "error": "compose_up_failed", "detail": "нет образа (фейк)"}
    ]
    # Прежний стек поднят из своего бандла по своим digest и прошёл проверки.
    ups = [c for c in docker.commands if c[0] == "compose_up"]
    assert len(ups) == 2
    assert ups[1][1] == _bundle_dir(kwargs, previous)
    assert ups[1][2] == _release_fixture(previous)["roles"]["vision"]["images"]
    actions = [c["action"] for c in result["commands"]]
    assert actions[-4:] == [CHECK_CONTAINER_STATUS, CHECK_CONTAINER_LOGS, CHECK_ROS2_TOPICS, "switch_current"]
    # Указатели: current прежний, previous не называет релиз, который не поднялся.
    assert pointers.load(state_dir) == (previous, None)
    assert not (state_dir / "previous").exists()


def test_role_check_failure_restores_the_previous_release(tmp_path):
    """Проверка роли не прошла — роль не остаётся на релизе, который не прошёл свои проверки."""
    from chuangong import pointers

    release = _release_fixture("2026.11.10-1")
    docker = _FailsOn(release["roles"]["vision"]["images"], check=True, topics=[VISION_TOPIC])
    release, previous, state_dir, kwargs = _pointer_case(tmp_path, docker=docker)

    result = execute_role(release, "vision", health_after=HealthResult("healthy", "would-be-ok"), **kwargs)

    assert result["state"] == "role_rolled_back", result
    assert result["reason"] == "role_check_failed"
    assert result["detail"] == f"{CHECK_CONTAINER_STATUS}: vision-svc0 restarting"
    # Health не исполнялся: проверка упала раньше. В записи — «не проверен», не выдуманный unhealthy.
    assert result["health"]["status"] == "not_verified"
    assert docker.compose_up_images == _release_fixture(previous)["roles"]["vision"]["images"]
    assert pointers.load(state_dir) == (previous, None)


def test_unhealthy_rollback_leaves_current_on_the_previous_release(tmp_path):
    """Unhealthy → откат: current остаётся прежним релизом, previous не называет упавший.

    До правки порядка указатели успевали сдвинуться вперёд и назад: после отката previous
    называл релиз, который не прошёл health.
    """
    from chuangong import pointers

    docker = FakeDocker(topics=[VISION_TOPIC])
    release, previous, state_dir, kwargs = _pointer_case(tmp_path, docker=docker)

    result = execute_role(release, "vision", health_after=HealthResult("unhealthy", "vision-svc0 restarting"), **kwargs)

    assert result["state"] == "role_rolled_back"
    assert result["reason"] == "health_check_failed"
    assert result["health"] == {"status": "unhealthy", "detail": "vision-svc0 restarting"}
    assert result["execute"] is True
    assert pointers.load(state_dir) == (previous, None)
    # Указатель подтверждён один раз — после проверок поднятого прежнего стека.
    switches = [c for c in result["commands"] if c["action"] == "switch_current"]
    assert [c["release"] for c in switches] == [previous]
    assert switches[0]["current"] == previous
    actions = [c["action"] for c in result["commands"]]
    assert actions[-1] == "switch_current"
    assert actions.index("switch_current") > max(i for i, a in enumerate(actions) if a == CHECK_ROS2_TOPICS)


def test_current_is_untouched_when_health_is_not_a_known_status(tmp_path):
    """Health вернул статус вне списка — blocked, указатели не тронуты."""
    from chuangong import pointers

    docker = FakeDocker(topics=[VISION_TOPIC])
    release, previous, state_dir, kwargs = _pointer_case(tmp_path, docker=docker)

    result = execute_role(release, "vision", health_after=HealthResult("degraded", "half of nodes"), **kwargs)

    assert result["state"] == "blocked"
    assert result["reason"] == "health_check_not_verified"
    assert "switch_current" not in [c["action"] for c in result["commands"]]
    assert pointers.load(state_dir) == (previous, None)


def test_healthy_switch_commits_current_after_every_check(tmp_path):
    """Успех: switch_current — последняя команда, после compose_up и трёх проверок."""
    from chuangong import pointers

    docker = FakeDocker(topics=[VISION_TOPIC])
    release, previous, state_dir, kwargs = _pointer_case(tmp_path, docker=docker)
    seen_at_health = {}

    def _health():
        # В момент health указатели ещё прежние: новый релиз не подтверждён.
        seen_at_health["pointers"] = pointers.load(state_dir)
        return HealthResult("healthy", "ok")

    result = execute_role(release, "vision", health_after=_health, **kwargs)

    assert result["state"] == "role_switched"
    assert seen_at_health["pointers"] == (previous, None)
    assert pointers.load(state_dir) == ("2026.11.10-1", previous)
    assert [c["action"] for c in result["commands"]][-1] == "switch_current"


def test_failed_rollback_is_reported_not_raised(tmp_path):
    """Прежний стек тоже не поднялся — rollback_failed с обеими причинами, без исключения."""
    from chuangong import pointers

    docker = _FailsOn(up_always=True, topics=[VISION_TOPIC])
    release, previous, state_dir, kwargs = _pointer_case(tmp_path, docker=docker)

    result = execute_role(release, "vision", health_after=HealthResult("healthy", "ok"), **kwargs)

    assert result["state"] == "rollback_failed", result
    assert result["state"] not in ("role_switched", "role_rolled_back")
    assert result["reason"] == "step_failed"
    assert result["detail"]["action"] == "compose_up"
    assert result["rollback_detail"] == {
        "action": "compose_up",
        "error": "compose_up_failed",
        "detail": "нет образа (фейк)",
    }
    assert [c["action"] for c in result["commands"] if c.get("ok") is False] == ["compose_up", "compose_up"]
    assert pointers.load(state_dir) == (previous, None)


def test_rollback_whose_checks_fail_is_rollback_failed(tmp_path):
    """Прежний стек поднят, но не прошёл проверки — это не «откат удался»."""
    from chuangong import pointers

    # check_errors действует на любой стек: новый релиз не проходит проверку, прежний — тоже.
    docker = FakeDocker(topics=[VISION_TOPIC], check_errors={CHECK_CONTAINER_LOGS: "docker logs exited 1"})
    release, previous, state_dir, kwargs = _pointer_case(tmp_path, docker=docker)

    result = execute_role(release, "vision", health_after=HealthResult("healthy", "ok"), **kwargs)

    assert result["state"] == "rollback_failed", result
    assert result["reason"] == "role_check_failed"
    assert result["rollback_detail"] == f"{CHECK_CONTAINER_LOGS}: docker logs exited 1"
    assert "switch_current" not in [c["action"] for c in result["commands"]]
    assert pointers.load(state_dir) == (previous, None)


def test_compose_down_failure_is_reported_not_raised(tmp_path):
    """Первый же compose_down упал: исключения нет, исполнитель пробует вернуть прежний стек."""
    docker = _FailsOn(down_fails=1, topics=[VISION_TOPIC])
    release, previous, state_dir, kwargs = _pointer_case(tmp_path, docker=docker)

    result = execute_role(release, "vision", health_after=HealthResult("healthy", "ok"), **kwargs)

    assert result["state"] == "role_rolled_back", result
    assert result["reason"] == "step_failed"
    assert result["detail"]["action"] == "compose_down"
    assert result["detail"]["error"] == "compose_down_failed"
    # Новый релиз не поднимали вовсе: единственный compose_up — прежнего бандла.
    ups = [c for c in docker.commands if c[0] == "compose_up"]
    assert [c[1] for c in ups] == [_bundle_dir(kwargs, previous)]


def test_step_failure_without_previous_is_blocked_and_does_not_touch_the_stack_again(tmp_path):
    """previous неизвестен — откатываться не на что: blocked с причиной, без второго compose_down."""
    release = _release_fixture("2026.11.10-1")
    docker = _FailsOn(release["roles"]["vision"]["images"], up=True, topics=[VISION_TOPIC])
    project = tmp_path / "docker" / "vision"
    project.mkdir(parents=True)
    state_dir = tmp_path / "var" / "chuangong"
    state_dir.mkdir(parents=True)

    result = execute_role(
        release,
        "vision",
        docker=docker,
        project_dir=project,
        state_dir=state_dir,
        health_after=HealthResult("healthy", "ok"),
    )

    assert result["state"] == "blocked"
    assert result["reason"] == "step_failed"
    assert result["detail"]["action"] == "compose_up"
    assert result["rollback_unavailable"] == "no_previous"
    assert [c[0] for c in docker.commands] == ["compose_down", "compose_up"]
    # Запись — в виде плана переключения: релиз и образы те, что пытались поднять.
    assert result["release"] == "2026.11.10-1"
    assert result["plan"][0]["op"] == "switch_role"


def test_unhealthy_without_previous_release_does_not_start_a_rollback(tmp_path):
    """previous назван, а его релиз не передан: откат не начинается, стек не останавливается.

    Раньше откат шёл с пустым набором образов: фейк его принимал, а DockerCli отказывает
    (compose_up_unpinned) уже после compose_down — роль осталась бы без стека.
    """
    docker = FakeDocker(topics=[VISION_TOPIC])
    release, previous, state_dir, kwargs = _pointer_case(tmp_path, docker=docker)
    kwargs["previous_release"] = None

    result = execute_role(release, "vision", health_after=HealthResult("unhealthy", "restarting"), **kwargs)

    assert result["state"] == "blocked"
    assert result["reason"] == "health_check_failed"
    assert result["detail"] == "restarting"
    assert result["health"]["status"] == "unhealthy"
    assert result["rollback_unavailable"] == "previous_release_missing"
    assert [c[0] for c in docker.commands].count("compose_down") == 1
    assert [c[0] for c in docker.commands].count("compose_up") == 1


def test_pointer_failure_after_a_verified_switch_rolls_the_stack_back(tmp_path):
    """Указатель не записался после успешных проверок — стек возвращается на прежний релиз.

    Иначе работал бы новый релиз, а current называл бы прежний. Указатель и у отката
    не запишется (тот же symlink), поэтому итог — rollback_failed, а не «успех».
    """
    docker = FakeDocker(topics=[VISION_TOPIC])
    release, previous, state_dir, kwargs = _pointer_case(tmp_path, docker=docker)
    (state_dir / "current").unlink()
    (state_dir / "current").symlink_to(tmp_path / "elsewhere")

    result = execute_role(release, "vision", health_after=HealthResult("healthy", "ok"), **kwargs)

    assert result["state"] == "rollback_failed", result
    assert result["reason"] == "step_failed"
    assert result["detail"]["action"] == "switch_current"
    assert result["detail"]["error"] == "compose_symlink_untouched"
    assert result["rollback_detail"]["action"] == "switch_current"
    # Стек при этом возвращён: последний compose_up — прежний бандл по его digest.
    assert docker.compose_up_images == _release_fixture(previous)["roles"]["vision"]["images"]
    assert result["health"] == {"status": "healthy", "detail": "ok"}


class _NeedsImageTag(FakeDocker):
    """compose_up, как у DockerCli: без image_tag релиза — отказ compose_up_unpinned."""

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.tags = []

    def compose_up(self, project_dir, images=None, image_tag=None):
        from chuangong.stage import StageError

        self.tags.append(image_tag)
        super().compose_up(project_dir, images=images)
        if not image_tag:
            raise StageError("compose_up_unpinned", "нужен image_tag релиза", dir=str(project_dir))


def test_rollback_hands_the_previous_image_tag_to_the_adapter(tmp_path):
    """Откат передаёт адаптеру image_tag прежнего релиза.

    DockerCli.compose_up без image_tag отказывает. Шаг отката его не нёс, поэтому на
    настоящем адаптере откат падал бы после compose_down.
    """
    docker = _NeedsImageTag(topics=[VISION_TOPIC])
    release, previous, state_dir, kwargs = _pointer_case(tmp_path, docker=docker)
    kwargs["previous_release"]["image_tag"] = "dev-0ld7a61"

    result = execute_role(release, "vision", health_after=HealthResult("unhealthy", "restarting"), **kwargs)

    assert result["state"] == "role_rolled_back", result
    assert docker.tags == [release["image_tag"], "dev-0ld7a61"]


# --- #4917: сверка до compose_down — бандлы и образы обоих релизов на плате ---


def _ready_case(tmp_path):
    """Плата, готовая к переключению vision: оба бандла распакованы, все образы на месте."""
    from chuangong.stage import MARKER

    release = _release_fixture("2026.11.10-1")
    previous_release = _release_fixture("2026.11.09-1")
    releases_root = tmp_path / "opt" / "rob_box" / "releases"
    present = []
    for data in (release, previous_release):
        bundle = releases_root / data["release"] / "vision"
        compose_dir = bundle / "docker" / "vision"
        compose_dir.mkdir(parents=True)
        (compose_dir / "docker-compose.yaml").write_text("services: {}\n", encoding="utf-8")
        (bundle / MARKER).write_text(data["roles"]["vision"]["bundle"]["sha256"] + "\n", encoding="utf-8")
        present.extend(data["roles"]["vision"]["images"].values())
    docker = FakeDocker(present=present, topics=[VISION_TOPIC])
    # Идентификатор образа — по его ссылке; сейчас работают образы прежнего релиза.
    docker.image_ids = {ref: f"sha256:id-of-{ref[-12:]}" for ref in present}
    docker.compose_images = {
        service: {docker.image_ids[ref]} for service, ref in previous_release["roles"]["vision"]["images"].items()
    }
    state_dir = tmp_path / "var" / "chuangong"
    state_dir.mkdir(parents=True)
    (state_dir / "current").write_text("2026.11.09-1\n", encoding="utf-8")
    project = tmp_path / "docker" / "vision"
    project.mkdir(parents=True)
    kwargs = {
        "docker": docker,
        "project_dir": project,
        "state_dir": state_dir,
        "previous": "2026.11.09-1",
        "previous_release": previous_release,
        "releases_root": releases_root,
        "require_ready": True,
        "health_after": HealthResult("healthy", "ok"),
    }
    return release, docker, kwargs


def _assert_not_ready(result, docker, *expected):
    assert result["state"] == "blocked", result
    assert result["reason"] == "not_ready"
    assert [p["what"] for p in result["detail"]["problems"]] == list(expected)
    assert result["detail"]["what"] == expected[0]
    # Стек не тронут: ни одной команды docker, плана никто не исполнял.
    assert docker.commands == []
    assert result["execute"] is False
    assert "commands" not in result


def test_ready_board_switches_the_role(tmp_path):
    """Всё на месте — сверка проходит молча, роль переключается как без неё."""
    release, docker, kwargs = _ready_case(tmp_path)

    result = execute_role(release, "vision", **kwargs)

    assert result["state"] == "role_switched", result
    assert [c[0] for c in docker.commands][:2] == ["compose_down", "compose_up"]


def test_missing_target_bundle_blocks_before_the_stack_is_stopped(tmp_path):
    from chuangong.stage import MARKER

    release, docker, kwargs = _ready_case(tmp_path)
    (kwargs["releases_root"] / "2026.11.10-1" / "vision" / MARKER).unlink()

    result = execute_role(release, "vision", **kwargs)

    _assert_not_ready(result, docker, "target_bundle_missing")
    assert result["detail"]["problems"][0]["release"] == "2026.11.10-1"


def test_bundle_with_another_sha_is_not_a_staged_bundle(tmp_path):
    """Маркер есть, но sha256 в нём не тот, что в подписанном релизе, — бандл не считается готовым."""
    from chuangong.stage import MARKER

    release, docker, kwargs = _ready_case(tmp_path)
    (kwargs["releases_root"] / "2026.11.10-1" / "vision" / MARKER).write_text("e" * 64 + "\n", encoding="utf-8")

    result = execute_role(release, "vision", **kwargs)

    _assert_not_ready(result, docker, "target_bundle_missing")


def test_missing_target_image_blocks_and_names_the_image(tmp_path):
    release, docker, kwargs = _ready_case(tmp_path)
    gone = release["roles"]["vision"]["images"]["vision-svc1"]
    docker.present.discard(gone)

    result = execute_role(release, "vision", **kwargs)

    _assert_not_ready(result, docker, "target_images_missing")
    assert result["detail"]["problems"][0]["images"] == [gone]


def test_missing_previous_image_blocks_because_rollback_could_not_start_it(tmp_path):
    """Образ прежнего релиза убран с платы — откат его не поднимет, значит и переключать нельзя."""
    release, docker, kwargs = _ready_case(tmp_path)
    gone = kwargs["previous_release"]["roles"]["vision"]["images"]["vision-svc0"]
    docker.present.discard(gone)

    result = execute_role(release, "vision", **kwargs)

    _assert_not_ready(result, docker, "previous_images_missing")
    assert result["detail"]["problems"][0]["images"] == [gone]


def test_missing_previous_bundle_blocks(tmp_path):
    import shutil

    release, docker, kwargs = _ready_case(tmp_path)
    shutil.rmtree(kwargs["releases_root"] / "2026.11.09-1")

    result = execute_role(release, "vision", **kwargs)

    _assert_not_ready(result, docker, "previous_bundle_missing", "previous_compose_missing")


def test_previous_named_without_its_release_blocks(tmp_path):
    release, docker, kwargs = _ready_case(tmp_path)
    kwargs["previous_release"] = None

    result = execute_role(release, "vision", **kwargs)

    _assert_not_ready(result, docker, "previous_release_missing")


def test_previous_release_of_another_name_blocks(tmp_path):
    """Передан release.yaml не того релиза, что назван прежним: откат поднял бы не то."""
    release, docker, kwargs = _ready_case(tmp_path)
    kwargs["previous_release"] = _release_fixture("2026.11.01-7")

    result = execute_role(release, "vision", **kwargs)

    _assert_not_ready(result, docker, "previous_release_mismatch")
    assert result["detail"]["problems"][0]["got"] == "2026.11.01-7"


def test_readiness_without_releases_root_blocks(tmp_path):
    release, docker, kwargs = _ready_case(tmp_path)
    kwargs["releases_root"] = None

    result = execute_role(release, "vision", **kwargs)

    _assert_not_ready(result, docker, "releases_root_missing")


def test_first_release_on_a_board_checks_only_the_target(tmp_path):
    """previous не назван — откатываться не на что, сверяется только новый релиз."""
    release, docker, kwargs = _ready_case(tmp_path)
    kwargs["previous"] = None
    kwargs["previous_release"] = None

    result = execute_role(release, "vision", **kwargs)

    assert result["state"] == "role_switched", result


def test_readiness_is_off_by_default(tmp_path):
    """Без require_ready исполнитель не сверяет раскладку: прежние вызовы работают как раньше."""
    release, docker, kwargs = _ready_case(tmp_path)
    del kwargs["require_ready"]
    docker.present.clear()

    result = execute_role(release, "vision", **kwargs)

    assert result["state"] == "role_switched", result


# --- #4917: до compose_down работают именно образы прежнего релиза ---


def test_stack_changed_by_a_deploy_since_adoption_blocks_the_switch(tmp_path):
    """После adopt стек сменил обычный деплой: работает не то, что называет current.

    Откат на «прежний релиз» вернул бы плату не туда, откуда она ушла, — переключать нельзя.
    """
    release, docker, kwargs = _ready_case(tmp_path)
    docker.compose_images["vision-svc1"] = {"sha256:id-of-a-later-deploy"}

    result = execute_role(release, "vision", **kwargs)

    _assert_not_ready(result, docker, "running_images_drift")
    problem = result["detail"]["problems"][0]
    assert problem["release"] == "2026.11.09-1"
    assert [entry["service"] for entry in problem["services"]] == ["vision-svc1"]
    assert problem["services"][0]["running"] == ["sha256:id-of-a-later-deploy"]
    assert problem["services"][0]["expected"].startswith("sha256:id-of-")


def test_role_service_that_is_not_running_counts_as_drift(tmp_path):
    release, docker, kwargs = _ready_case(tmp_path)
    del docker.compose_images["vision-svc0"]

    result = execute_role(release, "vision", **kwargs)

    _assert_not_ready(result, docker, "running_images_drift")
    assert result["detail"]["problems"][0]["services"] == [
        {
            "service": "vision-svc0",
            "expected": docker.image_ids[kwargs["previous_release"]["roles"]["vision"]["images"]["vision-svc0"]],
            "running": [],
        }
    ]


def test_services_outside_the_release_are_not_compared(tmp_path):
    """Сторонние сервисы compose (роутер zenoh, сборщики журналов) в образах релиза не названы."""
    release, docker, kwargs = _ready_case(tmp_path)
    docker.compose_images["zenoh-router"] = {"sha256:id-of-eclipse-zenoh"}

    result = execute_role(release, "vision", **kwargs)

    assert result["state"] == "role_switched", result


def test_docker_probe_failure_blocks_the_switch(tmp_path):
    """Что работает, узнать не удалось — ручаться за откат нельзя."""
    release, docker, kwargs = _ready_case(tmp_path)
    docker.compose_probe_errors["vision-svc0"] = "permission denied"

    result = execute_role(release, "vision", **kwargs)

    _assert_not_ready(result, docker, "running_probe_failed")
    assert result["detail"]["problems"][0]["error"] == "compose_probe_failed"


def test_missing_previous_image_is_reported_once_not_as_drift(tmp_path):
    """Образа прежнего релиза нет на плате: это previous_images_missing, дрейф по нему не считается."""
    release, docker, kwargs = _ready_case(tmp_path)
    gone = kwargs["previous_release"]["roles"]["vision"]["images"]["vision-svc0"]
    docker.present.discard(gone)

    result = execute_role(release, "vision", **kwargs)

    _assert_not_ready(result, docker, "previous_images_missing")
