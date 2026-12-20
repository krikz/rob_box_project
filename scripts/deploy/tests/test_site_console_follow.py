"""Консоль площадки следует за чекаутом: scripts/deploy/site_console_follow.py (#6302, ADR-0178).

Консоль площадки собирается отдельно от плат робота, и после выкатки её меняли руками. На Lyrical отставшая консоль
молча не слышит темы с изменённым сообщением. Скрипт ставит консоль на образ выкатываемого коммита, когда это
безопасно: образ есть, файлы стека те же, сеансов шлема нет; новая консоль не встала — откат.

docker и git подставные: «машина площадки» — состояние в памяти и файлы во временном каталоге. Время тоже
подставное: ожидание ``healthy`` идёт без сна. Отдельный тест сверяет имена в скрипте с настоящим
``docker/site/compose.site.yaml``.
"""

from __future__ import annotations

import importlib.util
import json
import os
import stat
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = REPO_ROOT / "scripts" / "deploy" / "site_console_follow.py"

PREFIX = "registry.example/krikz/rob_box"
OLD, NEW = "0123abc", "89def01"
COMMIT_NEW = NEW + "f" * 33
TAG_OLD, TAG_NEW = f"dev-{OLD}-amd64", f"dev-{NEW}-amd64"
IMAGE_OLD, IMAGE_NEW = f"{PREFIX}:quest-lyrical-{TAG_OLD}", f"{PREFIX}:quest-lyrical-{TAG_NEW}"
PIN = "246810"
STAMP = "20261220T030000Z"

# Что консоль и остальные службы площадки берут с диска томом: путь от корня клона стека.
CONSOLE_MOUNTS = ("docker/sound/config", "docker/common/scripts", "docker/common/config", "docker/sound/scripts/quest")
OTHER_MOUNTS = {
    "zenoh-site-router": ("docker/site/config",),
    "zenoh-site-gate": ("docker/site/config", "docker/site/scripts"),
}
STACK_FILES = {
    "docker/site/compose.site.yaml": "services: {quest: {}}\n",
    "docker/site/config/zenoh_site_router.json5": "{ mode: 'router' }\n",
    "docker/site/scripts/start_site_gate.sh": "#!/bin/sh\n",
    "docker/sound/config/voice_presets.yaml": "voices: []\n",
    "docker/sound/config/tool_catalog.json": "{}\n",
    "docker/common/scripts/ros_with_namespace.sh": "#!/bin/bash\n",
    "docker/common/config/zenoh_session_config.json5": "{ mode: 'client' }\n",
    "docker/sound/scripts/quest/start_quest.sh": "#!/bin/bash\n",
}
SITE_ENV = (
    "# стек площадки\n"
    f"SERVICE_IMAGE_PREFIX={PREFIX}\n"
    f"QUEST_TAG={TAG_OLD}\n"
    "ROBOT_ID=RBXU100001\n"
    f"QUEST_PIN={PIN}\n"
    "ZENOH_SITE_IP=192.168.2.122\n"
)
JOURNAL = (
    "2026-12-20T03:00:00Z [INFO] quest_node: listening on 127.0.0.1:8766\n"
    f"2026-12-20T03:00:01Z Quest PIN: {PIN}\n"
    "2026-12-20T03:00:02Z [INFO] quest: WELCOME session\n"
)


def _load():
    spec = importlib.util.spec_from_file_location("site_console_follow", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    import sys

    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


follow = _load()


def health(age_ms: int = 40, mismatch=(), status: str = "ok", sessions: int = 0) -> dict:
    robot: dict = {"age_ms": age_ms, "supervisor_service": "ok"}
    if mismatch is not None:
        robot["type_mismatch"] = list(mismatch)
    return {"status": status, "sessions_active": sessions, "robot": robot}


class FakeSite:
    """Машина площадки: контейнер консоли, образы, реестр и файлы стека."""

    def __init__(self, tmp_path: Path) -> None:
        self.site_home = tmp_path / "rob_box_site"
        self.clone = self.site_home / "repo"
        self.workspace = tmp_path / "workspace"
        for root in (self.clone, self.workspace):
            for name, body in STACK_FILES.items():
                (root / name).parent.mkdir(parents=True, exist_ok=True)
                (root / name).write_text(body, encoding="utf-8")
        self.env_file = self.site_home / "site.env"
        self.env_file.write_text(SITE_ENV, encoding="utf-8")
        if os.name == "posix":
            self.env_file.chmod(0o600)
        self.container: dict | None = {"status": "running", "image": IMAGE_OLD}
        self.images = {IMAGE_OLD, IMAGE_NEW}
        self.registry: set[str] = set()
        self.health_of = {IMAGE_OLD: health(), IMAGE_NEW: health()}
        # Сколько опросов консоль с этим образом ещё не healthy; None — не встаёт вовсе.
        self.unhealthy_polls: dict[str, int | None] = {IMAGE_OLD: 0, IMAGE_NEW: 2}
        self.up_fails_for: set[str] = set()
        self.up_failure = "Error response from daemon: no such image\n"
        # Метка коммита у образа; None — у образа меток нет вовсе (образы до метки).
        self.revision_label: dict[str, str | None] = {}
        self.logs_work = True
        self.head = COMMIT_NEW
        self.polls = 0
        self.now = 1000.0
        self.calls: list[list[str]] = []
        self.ups: list[str] = []
        # Имена стека, которые ждёт подставной docker: боевые; проба шага идёт на пробном стеке с другими.
        self.container_name, self.project, self.compose_file, self.service = (
            "rob-box-quest-site", "site", "compose.site.yaml", "quest",
        )

    # --- подставные git и docker ----------------------------------------------------------------------------------

    def run(self, args, *, cwd=None, env=None, timeout=300.0):
        self.calls.append(list(args))
        if args[0] == "git":
            assert args[-2:] == ["rev-parse", "HEAD"] and str(self.workspace) in args
            return (0, self.head + "\n") if self.head else (128, "fatal: not a git repository")
        assert args[0] == "docker", args
        verb = args[1]
        if verb == "inspect":
            assert args[-1] == self.container_name, args
            if self.container is None:
                return 1, f"Error: No such object: {self.container_name}"
            template = args[3]
            if "State.Status" in template:
                return 0, f"{self.container['status']}|{self.container['image']}\n"
            assert "State.Health" in template, template
            left = self.unhealthy_polls.get(self.container["image"], 0)
            self.polls += 1
            healthy = left is not None and self.polls > left
            return 0, f"{'healthy' if healthy else 'starting'}|{self.container['image']}\n"
        if verb == "compose":
            # Файл — полным путём: по нему compose узнаёт работающие контейнеры проекта своими.
            compose_path = str(self.clone / "docker" / "site" / self.compose_file)
            assert args[2:6] == ["-p", self.project, "-f", compose_path], args
            assert Path(cwd) == self.clone / "docker" / "site", cwd
            assert env["QUEST_PIN"] == PIN and env["ROBOT_ID"] == "RBXU100001", "compose получает окружение site.env"
            image = f"{env['SERVICE_IMAGE_PREFIX']}:quest-lyrical-{env['QUEST_TAG']}"
            if args[6:] == ["config", "--format", "json"]:
                return 0, json.dumps(self.model(image))
            assert args[6:] == ["up", "-d", "--no-deps", "--pull", "never", self.service], args
            assert env["QUEST_PLATFORM"] == "linux/amd64"
            self.ups.append(env["QUEST_TAG"])
            if env["QUEST_TAG"] in self.up_fails_for:
                return 1, self.up_failure
            self.container = {"status": "running", "image": image}
            self.polls = 0
            return 0, " Container rob-box-quest-site  Started\n"
        if verb == "image":
            if args[-1] not in self.images:
                return 1, "Error: No such image"
            if "Config.Labels" in args[4]:
                assert follow.REVISION_LABEL in args[4], args
                label = self.revision_label.get(args[-1])
                return (1, "template: index of untyped nil") if label is None else (0, label + "\n")
            return 0, "sha256:abc\n"
        if verb == "pull":
            if args[-1] in self.registry:
                self.images.add(args[-1])
                return 0, args[-1] + "\n"
            return 1, "manifest unknown"
        if verb == "exec":
            assert args[2:4] == [self.container_name, "curl"] and args[-1] == "http://127.0.0.1:8766/healthz", args
            body = self.health_of.get(self.container["image"]) if self.container else None
            if isinstance(body, list):  # ответы по очереди, последний повторяется
                body = body.pop(0) if len(body) > 1 else body[0]
            return (0, json.dumps(body)) if body is not None else (7, "")
        if verb == "logs":
            assert args[-1] == self.container_name, args
            return (0, JOURNAL) if self.logs_work else (1, "Error response from daemon")
        raise AssertionError(f"неожиданная команда: {args}")

    def model(self, console_image: str) -> dict:
        def binds(paths):
            return [
                {"type": "bind", "source": str(self.clone / path), "target": "/x", "read_only": True} for path in paths
            ]

        services = {
            self.service: {
                "image": console_image,
                "volumes": binds(CONSOLE_MOUNTS) + [{"type": "volume", "source": "certs"}],
            },
        }
        for name, paths in OTHER_MOUNTS.items():
            services[name] = {"image": f"{PREFIX}:other", "volumes": binds(paths)}
        return {"name": "site", "services": services}

    def sleep(self, seconds: float) -> None:
        self.now += seconds

    # --- запуск шага ----------------------------------------------------------------------------------------------

    def follow(self, sessions: str = "0", commit: str = COMMIT_NEW, **names):
        settings = follow.Settings(
            site_home=self.site_home, workspace=self.workspace, health_timeout_s=60.0, robot_timeout_s=30.0, poll_s=5.0,
            **names,
        )
        report = follow.Report()
        step = follow.ConsoleFollow(
            settings, run=self.run, report=report, sleep=self.sleep, clock=lambda: self.now, stamp=lambda: STAMP
        )
        step.follow(commit, sessions)
        return report

    @property
    def env_tag(self) -> str:
        return follow.read_env_file(self.env_file)["QUEST_TAG"]

    def change(self, root: Path, name: str, body: str = "изменено\n") -> None:
        (root / name).parent.mkdir(parents=True, exist_ok=True)
        (root / name).write_text(body, encoding="utf-8")


@pytest.fixture()
def site(tmp_path: Path) -> FakeSite:
    return FakeSite(tmp_path)


def warnings(report) -> list[str]:
    return [line for line in report.lines if line.startswith("::warning")]


def untouched(site: FakeSite) -> bool:
    return site.ups == [] and site.container == {"status": "running", "image": IMAGE_OLD} and site.env_tag == TAG_OLD


# --- замена ---------------------------------------------------------------------------------------------------------


def test_console_moves_to_the_image_of_the_commit_and_the_tag_is_recorded(site: FakeSite) -> None:
    report = site.follow()
    assert site.ups == [TAG_NEW]
    assert site.container["image"] == IMAGE_NEW
    assert site.env_tag == TAG_NEW
    assert warnings(report) == []
    assert "заменена" in report.lines[-1] and IMAGE_NEW in report.lines[-1]
    assert "робота слышит" in report.lines[-1] and "версии сообщений совпали" in report.lines[-1]
    # Только служба консоли и без зависимостей: роутер и ворота площадки не пересоздаются.
    up = next(call for call in site.calls if call[1] == "compose" and "up" in call)
    assert up[6:] == ["up", "-d", "--no-deps", "--pull", "never", "quest"]


def test_site_env_keeps_everything_but_the_tag_and_a_copy_of_the_old_file(site: FakeSite) -> None:
    site.follow()
    assert site.env_file.read_text(encoding="utf-8") == SITE_ENV.replace(TAG_OLD, TAG_NEW)
    backup = site.env_file.with_name(f"site.env.bak-{STAMP}")
    assert backup.read_text(encoding="utf-8") == SITE_ENV
    if os.name == "posix":
        assert stat.S_IMODE(site.env_file.stat().st_mode) == 0o600
        assert stat.S_IMODE(backup.stat().st_mode) == 0o600


def test_old_journal_is_saved_without_the_pin_and_the_pin_never_reaches_the_step_log(site: FakeSite) -> None:
    report = site.follow()
    saved = site.site_home / "logs" / f"rob-box-quest-site_{TAG_OLD}_{STAMP}.log"
    body = saved.read_text(encoding="utf-8")
    assert "listening on 127.0.0.1:8766" in body and "WELCOME" in body
    assert PIN not in body and "PIN" not in body
    assert all(PIN not in line for line in report.lines)
    assert str(saved) in "\n".join(report.lines)


def test_journal_is_saved_before_the_old_console_is_replaced(site: FakeSite) -> None:
    site.follow()
    verbs = [call[6] if call[1] == "compose" else call[1] for call in site.calls if call[0] == "docker"]
    assert verbs.index("logs") < verbs.index("up")


def test_image_missing_locally_is_pulled_from_the_registry(site: FakeSite) -> None:
    site.images.discard(IMAGE_NEW)
    site.registry.add(IMAGE_NEW)
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and warnings(report) == []


# --- когда шаг консоль не трогает -----------------------------------------------------------------------------------


def test_same_image_is_left_alone(site: FakeSite) -> None:
    report = site.follow(commit=OLD + "0" * 33)
    assert untouched(site) and warnings(report) == []
    assert "образ тот же" in report.lines[-1]


def test_no_container_or_a_stopped_one_is_left_alone(site: FakeSite) -> None:
    site.container = None
    report = site.follow()
    assert site.ups == [] and warnings(report) == [] and "нет" in report.lines[-1]
    site.container = {"status": "exited", "image": IMAGE_OLD}
    report = site.follow()
    assert site.ups == [] and warnings(report) == [] and "exited" in report.lines[-1]


@pytest.mark.parametrize("tag", ["stable", "dev-amd64", "", "mybuild-1"])
def test_a_tag_set_by_hand_is_left_alone(site: FakeSite, tag: str) -> None:
    site.env_file.write_text(SITE_ENV.replace(f"QUEST_TAG={TAG_OLD}", f"QUEST_TAG={tag}"), encoding="utf-8")
    report = site.follow()
    assert site.ups == [] and warnings(report) == []
    assert "руками" in report.lines[-1]


def test_console_started_not_from_site_env_needs_a_human(site: FakeSite) -> None:
    """В site.env один тег, а работает другой образ: куда откатываться, шаг не знает."""
    site.container["image"] = f"{PREFIX}:quest-lyrical-dev-7777777-amd64"
    report = site.follow()
    assert site.ups == [] and site.env_tag == TAG_OLD
    assert len(warnings(report)) == 1 and "нужен человек" in warnings(report)[0]


def test_no_image_for_the_commit_means_the_console_is_behind(site: FakeSite) -> None:
    site.images.discard(IMAGE_NEW)
    report = site.follow()
    assert untouched(site)
    (warning,) = warnings(report)
    assert "консоль отстала" in warning and IMAGE_NEW in warning and "build_site_image.py" in warning
    assert not any(call[1] == "logs" for call in site.calls)


@pytest.mark.parametrize(("sessions", "words"), [("2", "сеансов: 2"), ("unknown", "неизвестно")])
def test_console_waits_while_a_headset_is_in_or_unknown(site: FakeSite, sessions: str, words: str) -> None:
    report = site.follow(sessions=sessions)
    assert untouched(site)
    (warning,) = warnings(report)
    assert "консоль ждёт" in warning and words in warning


def test_console_waits_when_its_own_healthz_reports_a_session(site: FakeSite) -> None:
    """Счёт раннера — соединения на портах; сама консоль знает о сеансе точнее. Любой из двух — «ждёт»."""
    site.health_of[IMAGE_OLD] = health(sessions=1)
    report = site.follow(sessions="0")
    assert untouched(site)
    (warning,) = warnings(report)
    assert "консоль ждёт" in warning and "/healthz" in warning and "сеансов: 1" in warning


def test_old_console_that_does_not_answer_healthz_is_judged_by_the_runner_count(site: FakeSite) -> None:
    site.health_of[IMAGE_OLD] = None
    assert untouched(site) and "консоль ждёт" in warnings(site.follow(sessions="3"))[0]
    report = site.follow(sessions="0")
    assert site.container["image"] == IMAGE_NEW and "не слышала и прежняя" in report.lines[-1]


@pytest.mark.parametrize("label", [COMMIT_NEW, NEW, COMMIT_NEW.upper()])
def test_image_labelled_with_the_commit_is_accepted(site: FakeSite, label: str) -> None:
    site.revision_label[IMAGE_NEW] = label
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and warnings(report) == []


def test_image_labelled_with_another_commit_needs_a_human(site: FakeSite) -> None:
    """Тег назвал один коммит, метка — другой: образ переложили под чужим тегом."""
    site.revision_label[IMAGE_NEW] = OLD + "0" * 33
    report = site.follow()
    assert untouched(site)
    (warning,) = warnings(report)
    assert "нужен человек" in warning and "по метке" in warning and OLD in warning


@pytest.mark.parametrize("label", ["", "<no value>", "unknown", None])
def test_image_without_a_commit_label_is_judged_by_its_tag(site: FakeSite, label) -> None:
    site.revision_label[IMAGE_NEW] = label
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and warnings(report) == []


def test_files_the_step_creates_get_the_owner_of_the_site_directory(site: FakeSite, monkeypatch) -> None:
    """Раннер — root, каталог площадки — пользователя машины: без этого журнал и копию потом руками не тронуть."""
    chowned: dict[str, tuple[int, int]] = {}
    monkeypatch.setattr(
        follow.os, "chown", lambda path, uid, gid: chowned.update({Path(path).name: (uid, gid)}), raising=False
    )
    site.follow()
    logs_owner = (site.site_home / "logs").stat()
    env_owner = site.env_file.stat()
    assert chowned == {
        f"rob-box-quest-site_{TAG_OLD}_{STAMP}.log": (logs_owner.st_uid, logs_owner.st_gid),
        f"site.env.bak-{STAMP}": (env_owner.st_uid, env_owner.st_gid),
    }


def test_site_env_is_rewritten_in_place_not_replaced_by_a_new_file(site: FakeSite) -> None:
    """Новый файл на месте прежнего принадлежал бы root и потерял бы 0600 — меняется содержимое, а не файл."""
    if os.name != "posix":
        pytest.skip("номер inode есть только на POSIX")
    before = site.env_file.stat().st_ino
    site.follow()
    assert site.env_file.stat().st_ino == before and site.env_tag == TAG_NEW


def test_step_must_run_from_the_checkout_of_the_commit(site: FakeSite) -> None:
    site.head = OLD + "0" * 33
    report = site.follow()
    assert untouched(site)
    assert "не из чекаута" in warnings(report)[0]
    site.head = ""
    assert "git не ответил" in warnings(site.follow())[0] and untouched(site)


def test_stack_directory_the_runner_cannot_see_is_reported(site: FakeSite) -> None:
    site.env_file.unlink()
    report = site.follow()
    assert site.ups == [] and "не виден" in warnings(report)[0]


# --- файлы стека ----------------------------------------------------------------------------------------------------


def test_another_compose_file_in_the_commit_needs_a_human(site: FakeSite) -> None:
    site.change(site.workspace, "docker/site/compose.site.yaml", "services: {quest: {mem_limit: 2g}}\n")
    report = site.follow()
    assert untouched(site)
    (warning,) = warnings(report)
    assert "нужен человек" in warning and "compose.site.yaml" in warning


@pytest.mark.parametrize(
    "name",
    [
        "docker/sound/config/voice_presets.yaml",
        "docker/common/scripts/ros_with_namespace.sh",
        "docker/common/config/zenoh_session_config.json5",
        "docker/sound/scripts/quest/start_quest.sh",
    ],
)
def test_a_file_the_console_mounts_differs_in_the_commit_needs_a_human(site: FakeSite, name: str) -> None:
    site.change(site.workspace, name)
    report = site.follow()
    assert untouched(site)
    (warning,) = warnings(report)
    assert "нужен человек" in warning and name in warning


def test_new_and_removed_mounted_files_count_as_a_difference(site: FakeSite) -> None:
    site.change(site.workspace, "docker/common/scripts/new_helper.sh")
    report = site.follow()
    assert untouched(site) and "new_helper.sh" in warnings(report)[0]
    (site.workspace / "docker/common/scripts/new_helper.sh").unlink()
    (site.workspace / "docker/sound/scripts/quest/start_quest.sh").unlink()
    report = site.follow()
    assert untouched(site) and "start_quest.sh" in warnings(report)[0]


def test_many_differing_files_are_counted_and_only_the_first_are_named(site: FakeSite) -> None:
    for index in range(9):
        site.change(site.workspace, f"docker/sound/config/extra_{index}.yaml")
    (warning,) = warnings(site.follow())
    assert "(9: " in warning and "и ещё 4" in warning


def test_files_of_the_router_and_the_gate_differ_the_console_still_moves_with_a_warning(site: FakeSite) -> None:
    site.change(site.workspace, "docker/site/config/zenoh_site_router.json5")
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and site.env_tag == TAG_NEW
    (warning,) = warnings(report)
    assert "zenoh_site_router.json5" in warning and "консоль меняю" in warning


# --- новая консоль не встала ----------------------------------------------------------------------------------------


def test_console_that_never_gets_healthy_is_rolled_back(site: FakeSite) -> None:
    site.unhealthy_polls[IMAGE_NEW] = None
    report = site.follow()
    assert site.ups == [TAG_NEW, TAG_OLD]
    assert site.container["image"] == IMAGE_OLD and site.env_tag == TAG_OLD
    (warning,) = warnings(report)
    assert "замена не удалась" in warning and "не healthy" in warning and "Откатил" in warning
    assert not site.env_file.with_name(f"site.env.bak-{STAMP}").exists()
    failed = site.site_home / "logs" / f"rob-box-quest-site_{TAG_NEW}_failed_{STAMP}.log"
    assert failed.is_file() and str(failed) in warning


def test_health_wait_is_bounded_by_the_timeout_not_by_the_number_of_polls(site: FakeSite) -> None:
    site.unhealthy_polls[IMAGE_NEW] = None
    started = site.now
    site.follow()
    # Ждали новую консоль не дольше срока (60 с) плюс шаг опроса; откат встал сразу.
    assert 60.0 <= site.now - started <= 70.0


def test_healthz_that_is_not_ok_is_rolled_back(site: FakeSite) -> None:
    site.health_of[IMAGE_NEW] = health(status="degraded")
    report = site.follow()
    assert site.container["image"] == IMAGE_OLD and site.env_tag == TAG_OLD
    assert "/healthz" in warnings(report)[0] and "degraded" in warnings(report)[0]


def test_healthz_that_does_not_answer_is_rolled_back(site: FakeSite) -> None:
    site.health_of[IMAGE_NEW] = None
    report = site.follow()
    assert site.ups == [TAG_NEW, TAG_OLD] and site.container["image"] == IMAGE_OLD and site.env_tag == TAG_OLD
    assert "нет ответа" in warnings(report)[0]


def test_console_that_stopped_hearing_the_robot_is_rolled_back(site: FakeSite) -> None:
    site.health_of[IMAGE_NEW] = health(age_ms=-1)
    report = site.follow()
    assert site.ups == [TAG_NEW, TAG_OLD] and site.container["image"] == IMAGE_OLD and site.env_tag == TAG_OLD
    assert "робота слышала" in warnings(report)[0]


def test_console_is_given_time_to_hear_the_robot_again(site: FakeSite) -> None:
    """Подписки новой консоли доходят до робота через шлюз не сразу: первые ответы — «ещё не слышала»."""
    site.health_of[IMAGE_NEW] = [health(age_ms=-1), health(age_ms=-1), health(age_ms=35)]
    report = site.follow()
    assert site.ups == [TAG_NEW] and site.container["image"] == IMAGE_NEW and warnings(report) == []


@pytest.mark.parametrize("old_age", [-1, 999_999])
def test_robot_that_was_silent_before_is_not_demanded_after(site: FakeSite, old_age: int) -> None:
    """Робот выключен или линк лежит — это не вина нового образа: консоль меняется."""
    site.health_of[IMAGE_OLD] = health(age_ms=old_age)
    site.health_of[IMAGE_NEW] = health(age_ms=-1)
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and site.env_tag == TAG_NEW and warnings(report) == []
    assert "не слышала и прежняя" in report.lines[-1]


def test_message_version_mismatch_is_reported_but_the_new_console_stays(site: FakeSite) -> None:
    """Откат на образ старше плат версии не сведёт — оператору имена тем, образ остаётся."""
    site.health_of[IMAGE_NEW] = health(mismatch=["/voice/llm_status", "/supervisor/execute"])
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and site.env_tag == TAG_NEW
    (warning,) = warnings(report)
    assert "версии сообщений расходятся" in warning and "/voice/llm_status" in warning and "(2:" in warning
    assert "версии сообщений совпали" not in report.lines[-1]


def test_console_older_than_the_type_check_is_not_called_matching(site: FakeSite) -> None:
    site.health_of[IMAGE_NEW] = health(mismatch=None)
    report = site.follow()
    assert warnings(report) == [] and "совпали" not in report.lines[-1] and site.env_tag == TAG_NEW


def test_compose_up_that_fails_is_rolled_back(site: FakeSite) -> None:
    site.up_fails_for.add(TAG_NEW)
    report = site.follow()
    assert site.ups == [TAG_NEW, TAG_OLD] and site.container["image"] == IMAGE_OLD
    assert "docker compose up не прошёл" in warnings(report)[0] and "no such image" in warnings(report)[0]


def test_pin_in_docker_output_is_masked_in_the_step_log(site: FakeSite) -> None:
    site.up_fails_for.add(TAG_NEW)
    site.up_failure = f"invalid interpolation: QUEST_PIN={PIN}\n"
    report = site.follow()
    assert "docker compose up не прошёл" in warnings(report)[0]
    assert all(PIN not in line for line in report.lines)
    assert "<скрыто>" in warnings(report)[0]


def test_journal_that_cannot_be_read_does_not_stop_the_replacement(site: FakeSite) -> None:
    site.logs_work = False
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and site.env_tag == TAG_NEW
    assert any("сохранить не удалось" in line for line in report.lines)


def test_step_can_be_rehearsed_on_the_trial_stack_under_other_names(site: FakeSite) -> None:
    """Проба шага без боевой консоли: имена стека — из настроек (``compose.trial.yaml``, runbook 9.1)."""
    site.container_name, site.project, site.compose_file, site.service = (
        "site-trial-quest", "site-trial", "compose.trial.yaml", "trial-quest",
    )
    for root in (site.clone, site.workspace):
        site.change(root, "docker/site/compose.trial.yaml", "services: {trial-quest: {}}\n")
    trial_pin = "975310"
    site.env_file.write_text(SITE_ENV + f"TRIAL_PIN={trial_pin}\n", encoding="utf-8")
    site.up_fails_for.add(TAG_NEW)
    site.up_failure = f"invalid interpolation: TRIAL_PIN={trial_pin}\n"
    report = site.follow(
        container="site-trial-quest", project="site-trial", compose_file="compose.trial.yaml", service="trial-quest"
    )
    assert site.ups == [TAG_NEW, TAG_OLD]
    # Секрет пробы назван иначе, чем боевой, — и тоже не попадает в журнал шага.
    assert "docker compose up не прошёл" in warnings(report)[0] and "<скрыто>" in warnings(report)[0]
    assert all(trial_pin not in line and PIN not in line for line in report.lines)
    saved = site.site_home / "logs" / f"site-trial-quest_{TAG_OLD}_{STAMP}.log"
    assert saved.is_file()


def test_short_values_are_not_masked_as_secrets(site: FakeSite) -> None:
    """Секрет из одной цифры замазал бы её во всех именах образов — такие значения не трогаем."""
    site.env_file.write_text(SITE_ENV + "DEBUG_KEY=1\n", encoding="utf-8")
    report = site.follow()
    assert IMAGE_NEW in report.lines[-1] and "<скрыто>" not in "\n".join(report.lines)


def test_failed_rollback_is_loud(site: FakeSite) -> None:
    site.unhealthy_polls[IMAGE_NEW] = None
    site.up_fails_for.add(TAG_OLD)
    report = site.follow()
    (warning,) = warnings(report)
    assert "ОТКАТ НЕ ПРОШЁЛ" in warning and "не работает" in warning
    assert site.env_tag == TAG_OLD


def test_tag_that_cannot_be_written_is_reported_and_the_console_stays_new(site: FakeSite, monkeypatch) -> None:
    def refuse(*_args, **_kwargs):
        raise OSError("read-only file system")

    monkeypatch.setattr(follow.shutil, "copy2", refuse)
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and site.env_tag == TAG_OLD
    assert any(f"QUEST_TAG={TAG_NEW}" in line and "руками" in line for line in warnings(report))


# --- мелкие правила -------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("current", "expected"),
    [
        ("dev-0123abc-amd64", "dev-89def01-amd64"),
        ("dev-0123abc", "dev-89def01"),
        ("test-0123abc-amd64", "test-89def01-amd64"),
        ("0123abc-arm64", "89def01-arm64"),
        ("stable", None),
        ("dev-amd64", None),
        ("stable-20261220", None),
        ("dev-0123abcd-amd64", None),
        ("", None),
    ],
)
def test_tag_for_another_commit_keeps_the_shape(current: str, expected) -> None:
    assert follow.tag_for_commit(current, COMMIT_NEW) == expected


def test_env_file_reader_takes_plain_quoted_and_exported_values(tmp_path: Path) -> None:
    path = tmp_path / "site.env"
    path.write_text("# c\n\nA=1\nexport B='two words'\nC=\"x=y\"\nbroken line\n", encoding="utf-8")
    assert follow.read_env_file(path) == {"A": "1", "B": "two words", "C": "x=y"}


@pytest.mark.parametrize(
    "argv",
    [
        [],
        ["follow"],
        ["follow", "--commit", "89def01"],
        ["follow", "--commit", "xyz", "--headset-sessions", "0"],
        ["follow", "--commit", "89def01", "--headset-sessions", "many"],
        ["restart"],
    ],
)
def test_bad_arguments_are_code_2(argv, capsys) -> None:
    assert follow.main(argv) == 2
    capsys.readouterr()


def test_a_crash_inside_the_step_is_a_warning_and_code_0(monkeypatch, capsys) -> None:
    def boom(self, commit, sessions):
        raise RuntimeError("docker ушёл")

    monkeypatch.setattr(follow.ConsoleFollow, "follow", boom)
    assert follow.main(["follow", "--commit", COMMIT_NEW, "--headset-sessions", "0"]) == 0
    out = capsys.readouterr().out
    assert out.startswith("::warning") and "docker ушёл" in out


# --- скрипт и настоящий стек площадки говорят об одном --------------------------------------------------------------


def test_names_in_the_script_are_the_names_of_the_real_site_stack() -> None:
    compose = yaml.safe_load((REPO_ROOT / "docker" / "site" / follow.COMPOSE_FILE).read_text(encoding="utf-8"))
    console = compose["services"][follow.SERVICE]
    assert console["container_name"] == follow.CONTAINER
    assert "${QUEST_TAG" in console["image"], "тег образа консоли задаёт QUEST_TAG — его шаг и меняет"
    assert "curl" in " ".join(console["healthcheck"]["test"]), "в образе консоли есть curl — им шаг читает /healthz"
    assert f"WS_PORT=${{QUEST_WS_PORT:-{follow.DEFAULT_WS_PORT}}}" in console["environment"]
    # Тома консоли из клона стека — относительные пути compose-файла: по ним шаг сверяет файлы с коммитом.
    for volume in console.get("volumes", []):
        source = volume.split(":", 1)[0]
        if source.startswith("."):
            assert (REPO_ROOT / "docker" / "site" / source).resolve().is_relative_to(REPO_ROOT / "docker"), volume
    runbook = (REPO_ROOT / "docs" / "runbooks" / "quest-site-probe.md").read_text(encoding="utf-8")
    assert f"docker compose -p {follow.COMPOSE_PROJECT} -f {follow.COMPOSE_FILE}" in runbook
