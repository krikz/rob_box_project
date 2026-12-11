"""План и исполнитель переключения одной роли по digest.

Слот 3 фазы C (ADR-0168): ``plan_role`` строит шаги compose (digest, не тег) и
проверок из L: Deploy and Verify; ``execute_role`` прогоняет actions через
``docker.compose_*`` (реальный DockerCli или фейк, который пишет команды).
Штатный activate dry-run зовёт ``plan_role`` и кладёт шаги в план — список
сервисов/actions здесь один, не дублируется в activation.

Порядок шага: compose_down → host_migrations → compose_up → ROLE_CHECKS на docker →
health_after → switch_current. Указатели current/previous двигает только последнее
действие (pointers.advance), после подтверждённых проверок: при сбое compose_up или
проверок current не называет релиз, который не поднялся (#4917). host_migrations
пока только в журнале. Живой compose на роботе — следующий шаг.

Сбой после начала переключения — упало действие шага, не прошла проверка роли или health —
ведёт к одному и тому же: исполнитель поднимает прежний релиз из его бандла по его digest
и проверяет его. Итог — ``role_rolled_back`` или ``rollback_failed``; исключение наверх
не уходит, роль без стека не остаётся молча (#4917).

``require_ready=True`` — сверка до ``compose_down``: бандлы и образы нового и прежнего
релиза лежат на плате. Не готово — ``blocked`` / ``not_ready``, стек не тронут (#4917).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable

from . import pointers
from . import release_format as rf
from .stage import bundle_staged

# Единственный список actions роли (activation._planned берёт шаги из plan_role), в порядке исполнения.
# Между compose_up и COMMIT_ACTION исполнитель гоняет ROLE_CHECKS и health_after.
ROLE_ACTIONS = ("compose_down", "host_migrations", "compose_up", "switch_current")
# Действие, которое двигает указатели. Исполняется последним и только после проверок.
COMMIT_ACTION = "switch_current"

# Имена из L: Deploy and Verify (scripts/ci + шаги топиков).
CHECK_CONTAINER_STATUS = "check_container_status"
CHECK_CONTAINER_LOGS = "check_container_logs"
CHECK_ROS2_TOPICS = "check_ros2_topics"
ROLE_CHECKS = (CHECK_CONTAINER_STATUS, CHECK_CONTAINER_LOGS, CHECK_ROS2_TOPICS)

# Ожидаемые топики — ровно те, что названы в L: Deploy and Verify.
# main в workflow считает число топиков, без фиксированного списка имён.
ROLE_EXPECTED_TOPICS: dict[str, tuple[str, ...]] = {
    "vision": ("/camera/camera/color/image_raw/compressed",),
    "sound": ("/voice/stt/utterance",),
    "main": (),
}


@dataclass(frozen=True)
class HealthResult:
    """Результат health-проверки роли. Не исполняет проверки — только значение для плана."""

    status: str
    detail: str = ""


class RoleSwitchError(ValueError):
    """План роли нельзя построить: роль/релиз/образы не сходятся со схемой."""

    def __init__(self, reason: str, detail: str) -> None:
        super().__init__(f"{reason}: {detail}")
        self.reason = reason
        self.detail = detail


class RoleStepError(RuntimeError):
    """Действие шага упало. Исполнитель превращает это в откат, а не в трассировку."""

    def __init__(self, action: str, error: BaseException) -> None:
        self.action = action
        # StageError и PointerError несут машинную причину; у прочих причина — имя класса.
        self.reason = str(getattr(error, "reason", None) or type(error).__name__)
        self.detail = str(getattr(error, "detail", None) or error)
        super().__init__(f"{action}: {self.reason}: {self.detail}")

    def describe(self) -> dict[str, str]:
        return {"action": self.action, "error": self.reason, "detail": self.detail}


def _digest_images(role: str, entry: dict[str, Any]) -> dict[str, str]:
    """Образы роли только по digest (@sha256:…); тег канала/сборки в план не попадает."""
    images = entry.get("images")
    if not isinstance(images, dict) or not images:
        raise RoleSwitchError("images_missing", f"roles.{role}.images")
    pinned: dict[str, str] = {}
    for service, ref in images.items():
        if not isinstance(ref, str) or "@sha256:" not in ref:
            raise RoleSwitchError("image_not_digest", f"roles.{role}.images.{service}: {ref!r}")
        pinned[str(service)] = ref
    return pinned


def _role_entry(release: dict[str, Any], role: str) -> dict[str, Any]:
    if role not in rf.ROLES:
        raise RoleSwitchError("bad_role", f"{role!r}: ожидалось одно из {list(rf.ROLES)}")
    try:
        rf.validate(release)
    except rf.ReleaseError as exc:
        raise RoleSwitchError("bad_release", str(exc)) from exc
    entry = release["roles"][role]
    if not isinstance(entry, dict):
        raise RoleSwitchError("bad_role_entry", f"roles.{role}")
    return entry


def _switch_step(
    role: str,
    release_name: str,
    images: dict[str, str],
    migrations: list[Any],
    image_tag: str | None = None,
) -> dict[str, Any]:
    step = {
        "op": "switch_role",
        "role": role,
        "release": release_name,
        "execute": False,
        "actions": list(ROLE_ACTIONS),
        "migrations": list(migrations),
        "images": dict(images),
        "checks": list(ROLE_CHECKS),
        "expected_topics": list(ROLE_EXPECTED_TOPICS[role]),
    }
    if image_tag is not None:
        step["image_tag"] = image_tag
    return step


def _rollback_step(role: str, previous: str, failed_release: str) -> dict[str, Any]:
    return {
        "op": "rollback",
        "role": role,
        "release": previous,
        "from_release": failed_release,
        "execute": False,
        "actions": list(ROLE_ACTIONS),
        "checks": list(ROLE_CHECKS),
        "expected_topics": list(ROLE_EXPECTED_TOPICS[role]),
    }


def plan_role(
    release: dict[str, Any],
    role: str,
    *,
    previous: str | None = None,
    health: HealthResult | None = None,
) -> dict[str, Any]:
    """План переключения одной роли: compose по digest + проверки deploy.

    Вход — подписанный (уже проверенный вызывающим) release.yaml-словарь и имя роли.
    Выход — запись плана с ``execute=false``: шаги compose (digest-refs из
    ``roles.<role>.images``) и checks из L: Deploy and Verify.

    Если ``health.status == "unhealthy"`` — план содержит откат на ``previous``,
    а не «успех». Без ``previous`` при провале health — ``blocked`` / ``no_previous``.
    Живой compose up/down не вызывает.
    """
    entry = _role_entry(release, role)
    target = release["release"]
    images = _digest_images(role, entry)
    migrations = list(entry.get("migrations") or [])
    health = health or HealthResult("not_verified", f"health not executed: {role}/{target}")
    health_rec = asdict(health)

    base: dict[str, Any] = {
        "role": role,
        "release": target,
        "previous": previous,
        "execute": False,
        "health": health_rec,
        "images": images,
        "migrations": migrations,
        "checks": list(ROLE_CHECKS),
        "expected_topics": list(ROLE_EXPECTED_TOPICS[role]),
    }

    if health.status == "unhealthy":
        if previous is None:
            base.update(
                {
                    "state": "blocked",
                    "reason": "no_previous",
                    "detail": health.detail,
                    "plan": [],
                }
            )
            return base
        if previous == target:
            base.update(
                {
                    "state": "blocked",
                    "reason": "health_check_failed",
                    "detail": {"previous": previous, "health": health_rec},
                    "plan": [],
                }
            )
            return base
        try:
            rf.check_release_name(previous)
        except rf.ReleaseError as exc:
            raise RoleSwitchError("bad_previous", str(exc)) from exc
        base.update(
            {
                "state": "rollback_planned",
                "reason": "health_check_failed",
                "detail": health.detail,
                "failed_release": target,
                "release": previous,
                "plan": [_rollback_step(role, previous, target)],
            }
        )
        # Образы failed-релиза не подставляем как цель отката — digests previous
        # здесь неизвестны (вход — один signed release). checks остаются.
        base["images"] = {}
        base["migrations"] = []
        return base

    if health.status not in ("not_verified", "healthy"):
        base.update(
            {
                "state": "blocked",
                "reason": "health_check_not_verified",
                "detail": health_rec,
                "plan": [],
            }
        )
        return base

    image_tag = release.get("image_tag")
    image_tag_s = image_tag.strip() if isinstance(image_tag, str) else None
    base.update(
        {
            "state": "role_switch_planned",
            "plan": [_switch_step(role, target, images, migrations, image_tag=image_tag_s)],
        }
    )
    return base


def _compose_up(docker: Any, project_dir: Path, images: dict[str, str], image_tag: str | None) -> None:
    """DockerCli принимает image_tag (digest-env); FakeDocker — только images (TypeError → fallback)."""
    if image_tag is not None:
        try:
            docker.compose_up(project_dir, images=images, image_tag=image_tag)
            return
        except TypeError:
            pass
    docker.compose_up(project_dir, images=images)


def _apply_step(
    docker: Any,
    project_dir: Path,
    step: dict[str, Any],
    commands: list[dict[str, Any]],
    state_dir: Path,
    *,
    commit: bool,
) -> None:
    """Прогнать actions шага. compose_* — docker; switch_current — pointers.advance.

    ``commit=False`` — все действия, кроме COMMIT_ACTION: стек остановлен и поднят, указатели
    не тронуты. ``commit=True`` — только COMMIT_ACTION. Вызывающий ставит между ними проверки.

    Действие упало — в ``commands`` остаётся запись ``ok=False`` с причиной, наверх идёт
    ``RoleStepError``. Ловится любое ``Exception``: после ``compose_down`` роль стоит, и
    вызывающий обязан вернуть прежний стек, какой бы ни была ошибка.
    """
    for action in step["actions"]:
        if (action == COMMIT_ACTION) != commit:
            continue
        try:
            commands.append(_run_action(docker, project_dir, step, action, state_dir))
        except Exception as exc:  # noqa: BLE001 — причина уходит в итог роли, см. докстринг
            failed = RoleStepError(action, exc)
            commands.append({"action": action, "ok": False, "error": failed.reason, "detail": failed.detail})
            raise failed from exc


def _run_action(docker: Any, project_dir: Path, step: dict[str, Any], action: str, state_dir: Path) -> dict[str, Any]:
    """Одно действие шага. Возвращает запись для журнала ``commands``."""
    if action == "compose_down":
        docker.compose_down(project_dir)
        return {"action": "compose_down", "dir": str(project_dir)}
    if action == "compose_up":
        images = dict(step.get("images") or {})
        image_tag = step.get("image_tag") if isinstance(step.get("image_tag"), str) else None
        _compose_up(docker, project_dir, images, image_tag)
        return {"action": "compose_up", "dir": str(project_dir), "images": images}
    if action == "switch_current":
        advanced = pointers.advance(state_dir, step["release"])
        return {
            "action": "switch_current",
            "release": step["release"],
            "current": advanced["current"],
            "previous": advanced["previous"],
        }
    if action == "host_migrations":
        return {"action": "host_migrations", "migrations": list(step.get("migrations") or [])}
    raise RoleSwitchError("unknown_action", action)


def _run_role_checks(
    docker: Any,
    project_dir: Path,
    step: dict[str, Any],
    commands: list[dict[str, Any]],
) -> str | None:
    """ROLE_CHECKS после compose_up: узкий протокол docker.check_* (фейк пишет вызов, без сети).

    ``check_ros2_topics`` сравнивает expected_topics шага с заранее заданным списком
    на фейке — живой ``ros2 topic`` не вызывается. None = ok; иначе detail fail.
    """
    expected = list(step.get("expected_topics") or [])
    container = next(iter(step.get("images") or {}), None)
    for name in list(step.get("checks") or ROLE_CHECKS):
        if name == CHECK_CONTAINER_STATUS:
            err = docker.check_container_status(container)
            entry: dict[str, Any] = {"action": name, "container": container}
        elif name == CHECK_CONTAINER_LOGS:
            err = docker.check_container_logs(container)
            entry = {"action": name, "container": container}
        elif name == CHECK_ROS2_TOPICS:
            err = docker.check_ros2_topics(expected, container)
            entry = {"action": name, "expected_topics": list(expected), "container": container}
        else:
            raise RoleSwitchError("unknown_check", name)
        if err:
            entry["ok"] = False
            entry["detail"] = err
            commands.append(entry)
            return f"{name}: {err}"
        entry["ok"] = True
        commands.append(entry)
    return None


def _rollback_compose_dir(
    project_dir: Path,
    role: str,
    previous_release: dict[str, Any],
    releases_root: Path | str | None,
) -> Path:
    """Каталог compose прежнего релиза.

    С ``releases_root`` — раскладка бандла: ``releases_root/<релиз>/<role>/docker/<role>``
    (``pointers.verify_staged`` кладёт бандл в ``releases_root/<релиз>/<node>``, внутри
    бандла compose лежит в ``docker/<role>/``). Без ``releases_root`` — прежний расчёт от
    ``project_dir`` (``project_dir.parent.parent / <релиз> / docker / <role>``): вызов без
    нового keyword не меняет путь. Это не каталог бандла, если ``project_dir`` — чекаут.
    """
    release_name = previous_release["release"]
    if releases_root is None:
        return project_dir.parent.parent / release_name / "docker" / role
    return Path(releases_root) / release_name / role / "docker" / role


COMPOSE_FILE_NAME = "docker-compose.yaml"


def switch_readiness(
    release: dict[str, Any],
    role: str,
    *,
    docker: Any,
    releases_root: Path | str | None,
    previous: str | None,
    previous_release: dict[str, Any] | None,
) -> dict[str, Any] | None:
    """Готова ли плата переключить роль и, при сбое, вернуть прежний релиз. ``None`` — готова.

    Сверка идёт до ``compose_down`` и ничего не меняет: читает маркеры бандлов и спрашивает
    docker, есть ли образ. Иначе нехватка всплыла бы после остановки стека: новый релиз
    не поднять, а прежний — нечем.

    Проверяется:

    * бандл нового релиза распакован (маркер stage с тем же sha256) и его образы на плате;
    * если прежний релиз назван: его ``release.yaml`` передан и называет тот же релиз,
      бандл распакован, в нём есть compose роли, образы на плате;
    * сервисы роли сейчас работают на образах прежнего релиза (``running_images_drift``).
      Если после adopt стек сменил обычный деплой, «прежний релиз» уже не то, что работает:
      откат вернул бы плату не туда, откуда она ушла.

    Без ``previous`` (первый релиз на плате) проверяется только новый релиз: откатываться не на что.
    """
    if releases_root is None:
        # Корень бандлов не передан — сверить нечего, а значит и ручаться не за что.
        return {"what": "releases_root_missing", "problems": [{"what": "releases_root_missing"}]}
    root = Path(releases_root)
    problems: list[dict[str, Any]] = []

    def check_release(label: str, data: dict[str, Any]) -> None:
        entry = _role_entry(data, role)
        name = data["release"]
        bundle_dir = root / name / role
        if not bundle_staged(bundle_dir, entry["bundle"]["sha256"]):
            problems.append({"what": f"{label}_bundle_missing", "release": name, "dir": str(bundle_dir)})
        missing = sorted(ref for ref in _digest_images(role, entry).values() if not docker.image_present(ref))
        if missing:
            problems.append({"what": f"{label}_images_missing", "release": name, "images": missing})

    check_release("target", release)
    if previous is not None and previous != release["release"]:
        if previous_release is None:
            problems.append({"what": "previous_release_missing", "release": previous})
        elif previous_release.get("release") != previous:
            problems.append(
                {"what": "previous_release_mismatch", "release": previous, "got": previous_release.get("release")}
            )
        else:
            check_release("previous", previous_release)
            compose = _rollback_compose_dir(Path("."), role, previous_release, root) / COMPOSE_FILE_NAME
            if not compose.is_file():
                problems.append({"what": "previous_compose_missing", "release": previous, "file": str(compose)})
            problems.extend(_running_drift(docker, role, previous_release))
    if not problems:
        return None
    return {"what": problems[0]["what"], "problems": problems}


def _running_drift(docker: Any, role: str, previous_release: dict[str, Any]) -> list[dict[str, Any]]:
    """Сервисы роли, которые работают не на образах прежнего релиза. Пусто — расхождения нет.

    Сравниваются идентификаторы образов: ``docker.image_id(ref)`` прежнего релиза и образ работающего
    контейнера сервиса (``docker.running_compose_image_ids()``), как это делает adopt. Сервисы compose,
    которых в ``roles.<role>.images`` нет (сторонние образы), не сравниваются. Образ, которого нет на
    плате, уже назван в ``previous_images_missing`` и здесь пропускается.
    """
    expected = {
        service: docker.image_id(ref)
        for service, ref in _digest_images(role, _role_entry(previous_release, role)).items()
    }
    try:
        running = docker.running_compose_image_ids()
    except Exception as exc:  # noqa: BLE001 — что работает, узнать не удалось: ручаться за откат нельзя
        reason = str(getattr(exc, "reason", None) or type(exc).__name__)
        detail = str(getattr(exc, "detail", None) or exc)
        return [{"what": "running_probe_failed", "error": reason, "detail": detail}]
    drift = [
        {"service": service, "expected": image_id, "running": running.get(service) or []}
        for service, image_id in sorted(expected.items())
        if image_id is not None and running.get(service) != [image_id]
    ]
    if not drift:
        return []
    return [{"what": "running_images_drift", "release": previous_release["release"], "services": drift}]


def execute_role(
    release: dict[str, Any],
    role: str,
    *,
    docker: Any,
    project_dir: Path | str,
    state_dir: Path | str,
    previous: str | None = None,
    health_after: Callable[[], HealthResult] | HealthResult | None = None,
    previous_release: dict[str, Any] | None = None,
    releases_root: Path | str | None = None,
    require_ready: bool = False,
) -> dict[str, Any]:
    """Исполнить plan_role: compose_*, ROLE_CHECKS, health_after, pointers.advance.

    ``state_dir`` — каталог указателей current/previous (передаёт вызывающий;
    путь /var/lib на хосте теста не подставляется). После compose_up шага —
    ``docker.check_*`` из ROLE_CHECKS (FakeDocker пишет вызов). ``health_after`` —
    доп. проверка после checks (callable или HealthResult).
    Живой compose на роботе этим PR не гоняем: тесты — FakeDocker.

    Указатели двигает только ``switch_current``, и он идёт последним: после ROLE_CHECKS
    и ``health_after``. Сбой ``compose_up``, проверки роли или health оставляет current
    и previous такими, какими они были до вызова (#4917).

    Итог (``state``):

    * ``role_switched`` — стек поднят, проверки и health прошли, current = новый релиз.
    * ``role_rolled_back`` — после начала переключения случился сбой (``reason``:
      ``step_failed``, ``role_check_failed`` или ``health_check_failed``), прежний релиз
      поднят из своего бандла и прошёл проверки. current = прежний релиз.
    * ``rollback_failed`` — сбой, и прежний релиз поднять или проверить не удалось
      (``rollback_detail``). В каком состоянии стек роли, итог не обещает.
    * ``blocked`` — сбой, а откатываться не на что: ``rollback_unavailable`` называет
      причину (``no_previous``, ``previous_is_target``, ``previous_release_missing``).
      Откат без digest прежнего релиза не начинается: он остановил бы стек и не поднял его.
      Также ``blocked`` / ``health_check_not_verified`` — health вернул неизвестный статус.

    Исключение действия шага наверх не уходит: оно записано в ``commands`` и в ``detail``.

    ``require_ready=True`` — до ``compose_down`` идёт ``switch_readiness``: бандлы и образы
    нового и прежнего релиза на плате, сервисы роли работают на образах прежнего релиза.
    Не готово — ``blocked`` / ``not_ready`` с перечнем
    нехваток в ``detail``; ``execute`` остаётся ``False``, docker не тронут. Цепочка
    активации передаёт ``True``; дефолт ``False`` оставлен вызовам без раскладки бандлов.

    ``releases_root`` — корень распакованных бандлов. Откат (``compose_down`` /
    ``compose_up``) поднимается из ``releases_root/<прежний релиз>/<role>/docker/<role>``.
    ``None`` (дефолт) сохраняет прежний путь от ``project_dir`` — см. ``_rollback_compose_dir``.
    ``ROLE_CHECKS`` после отката читают контейнер по имени из образов шага, не каталог,
    поэтому остаются на исходном ``project_dir``: им нужен docker-адаптер, а не путь бандла.
    """
    project_dir = Path(project_dir)
    state_dir = Path(state_dir)
    planned = plan_role(release, role, previous=previous)
    if planned["state"] != "role_switch_planned":
        return planned

    if require_ready:
        not_ready = switch_readiness(
            release,
            role,
            docker=docker,
            releases_root=releases_root,
            previous=previous,
            previous_release=previous_release,
        )
        if not_ready is not None:
            planned["state"] = "blocked"
            planned["reason"] = "not_ready"
            planned["detail"] = not_ready
            return planned

    commands: list[dict[str, Any]] = []

    def recover(reason: str, detail: Any, health: HealthResult | None = None) -> dict[str, Any]:
        return _recover(
            release,
            role,
            planned,
            reason,
            detail,
            health,
            docker=docker,
            project_dir=project_dir,
            state_dir=state_dir,
            commands=commands,
            previous=previous,
            previous_release=previous_release,
            releases_root=releases_root,
        )

    for step in planned["plan"]:
        try:
            _apply_step(docker, project_dir, step, commands, state_dir, commit=False)
        except RoleStepError as exc:
            return recover("step_failed", exc.describe())
        step["execute"] = True
        check_fail = _run_role_checks(docker, project_dir, step, commands)
        if check_fail is not None:
            return recover("role_check_failed", check_fail)

    result = dict(planned)
    result["execute"] = True
    result["commands"] = commands
    result["plan"] = [dict(step) for step in planned["plan"]]

    checked: HealthResult | None = None
    if health_after is not None:
        checked = health_after() if callable(health_after) else health_after
        if not isinstance(checked, HealthResult):
            raise RoleSwitchError("bad_health_after", type(checked).__name__)
        result["health"] = asdict(checked)
        if checked.status == "unhealthy":
            return recover("health_check_failed", checked.detail, checked)
        if checked.status not in ("not_verified", "healthy"):
            result["state"] = "blocked"
            result["reason"] = "health_check_not_verified"
            result["detail"] = asdict(checked)
            return result

    # Проверки прошли: только теперь current называет новый релиз.
    for step in planned["plan"]:
        try:
            _apply_step(docker, project_dir, step, commands, state_dir, commit=True)
        except RoleStepError as exc:
            # Новый стек работает, но указатель не записан: состояние не согласовано — назад.
            return recover("step_failed", exc.describe(), checked)
    if checked is not None:
        result["state"] = "role_switched"
    return result


def _recover(
    release: dict[str, Any],
    role: str,
    planned: dict[str, Any],
    reason: str,
    detail: Any,
    health: HealthResult | None,
    *,
    docker: Any,
    project_dir: Path,
    state_dir: Path,
    commands: list[dict[str, Any]],
    previous: str | None,
    previous_release: dict[str, Any] | None,
    releases_root: Path | str | None,
) -> dict[str, Any]:
    """Сбой после начала переключения: вернуть прежний релиз или честно сказать, что нечем.

    ``health`` — результат health, если он исполнялся (любой статус), иначе ``None``.

    План отката строит ``plan_role`` (та же ветка, что у unhealthy), а поднимается бандл
    прежнего релиза по его digest и с его ``image_tag``, не каталог упавшего (#4917).
    Указатели к этому моменту не двигались: ``switch_current`` отката подтверждает
    current = прежний релиз после проверок и ничего не меняет, если он уже там.
    """
    # Health в записи — тот, что был на деле: исполненный или «не исполнялся» из плана.
    health_record = asdict(health) if health is not None else dict(planned["health"])

    def blocked(unavailable: str) -> dict[str, Any]:
        """Отката не будет: запись в виде плана переключения, как у прежнего ``blocked``."""
        out = dict(planned)
        out["execute"] = True
        out["commands"] = commands
        out["plan"] = [dict(step) for step in planned["plan"]]
        out["health"] = health_record
        out["state"] = "blocked"
        out["reason"] = reason
        out["detail"] = detail
        out["rollback_unavailable"] = unavailable
        return out

    rollback = plan_role(release, role, previous=previous, health=HealthResult("unhealthy", str(detail)))
    rollback["health"] = health_record

    def finish(state: str, **extra: Any) -> dict[str, Any]:
        out = dict(rollback)
        out["execute"] = True
        out["commands"] = commands
        out["plan"] = [dict(step) for step in rollback["plan"]]
        out["state"] = state
        out.update(extra)
        return out

    if rollback["state"] != "rollback_planned":
        # previous нет или он и есть цель: plan_role уже сказал blocked.
        unavailable = "no_previous" if rollback["reason"] == "no_previous" else "previous_is_target"
        if reason == "health_check_failed":
            # Запись plan_role как раньше: blocked / no_previous либо blocked / health_check_failed.
            return finish(rollback["state"], rollback_unavailable=unavailable)
        return blocked(unavailable)

    if previous_release is None:
        # Без digest прежнего релиза compose_down остановил бы стек, а поднять было бы нечего.
        return blocked("previous_release_missing")

    rollback["reason"] = reason
    rollback["detail"] = detail
    rollback_dir = _rollback_compose_dir(project_dir, role, previous_release, releases_root)
    rollback_images = _digest_images(role, _role_entry(previous_release, role))
    image_tag = previous_release.get("image_tag")
    for step in rollback["plan"]:
        step["images"] = rollback_images
        if isinstance(image_tag, str) and image_tag.strip():
            step["image_tag"] = image_tag.strip()
        try:
            _apply_step(docker, rollback_dir, step, commands, state_dir, commit=False)
        except RoleStepError as exc:
            return finish("rollback_failed", rollback_detail=exc.describe())
        step["execute"] = True
        # Откат: checks шага тоже гоняем; fail → rollback_failed, не «успех на previous».
        check_fail = _run_role_checks(docker, project_dir, step, commands)
        if check_fail is not None:
            return finish("rollback_failed", rollback_detail=check_fail)
        try:
            _apply_step(docker, rollback_dir, step, commands, state_dir, commit=True)
        except RoleStepError as exc:
            return finish("rollback_failed", rollback_detail=exc.describe())
    return finish("role_rolled_back")
