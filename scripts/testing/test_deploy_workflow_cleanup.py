import re
from pathlib import Path

import pytest

WORKFLOW_PATH = Path(__file__).resolve().parents[2] / ".github/workflows/L-Deploy and Verify.yml"

# Раньше очистка была двумя шагами «[Vision Pi] / [Main Pi] Cleanup Docker
# Artifacts»; разбор тайминга run 35645507502 слил их в один параллельный
# пост-деплойный шаг. ADR-0159: к ним добавился Sound Pi.
CLEANUP_STEP = "[Vision Pi + Sound Pi + Main Pi] Cleanup Docker Artifacts (parallel)"
NODES = (("Vision Pi", "vision"), ("Sound Pi", "sound"), ("Main Pi", "main"))


def _steps(workflow):
    """Имена шагов и их тексты по порядку (шаг начинается с `      - name:`)."""
    parts = re.split(r"(?m)^      - name: ", workflow)[1:]
    return [(p.splitlines()[0].strip().strip('"'), p) for p in parts]


def test_deploy_workflow_prunes_unused_docker_artifacts_on_all_pis():
    steps = dict(_steps(WORKFLOW_PATH.read_text(encoding="utf-8")))

    assert CLEANUP_STEP in steps, f"шаг очистки не найден: {CLEANUP_STEP}"
    body = steps[CLEANUP_STEP]
    for host in ("env.vision_pi_ip", "env.sound_pi_ip", "env.main_pi_ip"):
        assert host in body, f"очистка не ходит на {host}"
    # Issue #5089: `docker image prune -af` снял in-use теги на Main Pi
    # (деплой №8, run 44991405421). Образы чистит docker_prune_safe.sh.
    # Старую команду допустимо упоминать только в комментарии.
    code = [ln for ln in body.splitlines() if not ln.strip().startswith("#")]
    assert not any("docker image prune" in ln for ln in code), (
        "image prune снимает теги живых контейнеров (#5089)"
    )
    assert (
        body.count("docker_prune_safe.sh") >= 3
    ), "безопасная уборка должна идти на всех трёх Pi"
    assert body.count("docker builder prune -af") >= 3, "builder prune должен идти на всех трёх Pi"


def test_deploy_workflow_never_prunes_while_stack_is_stopped():
    """Уборка образов (с #5089 — docker_prune_safe.sh, раньше
    `docker image prune -af`) удаляет образы без контейнеров. Если она
    выполнится между Stop Containers (`compose down`) и Start Containers,
    она снесёт образы стека, которые скачал/проверил Pull-шаг
    (#2930), и `up --pull never` упадёт. Исходно очистка стояла ДО Stop,
    сейчас — после Start; инвариант один: не внутри окна Stop..Start."""
    names = [name for name, _ in _steps(WORKFLOW_PATH.read_text(encoding="utf-8"))]
    cleanup = names.index(CLEANUP_STEP)

    for pi, _ in NODES:
        stop = names.index(f"[{pi}] Stop Containers")
        start = names.index(f"[{pi}] Start Containers")
        assert stop < start
        assert not stop < cleanup < start, (
            f"{CLEANUP_STEP} стоит между [{pi}] Stop и Start — prune снесёт образы остановленного стека"
        )


def test_environment_local_is_aliased_to_dev():
    """Ретро 18.08 (issue #1379, t_544e4aa5): environment=local раньше давал
    IMAGE_TAG=local, которого нет ни в local, ни в github registry → deploy fail.
    Теперь должен быть алиас на IMAGE_TAG=dev с явным WARNING-логом."""
    workflow = WORKFLOW_PATH.read_text(encoding="utf-8")

    # Внутри case "local)" должна быть строка IMAGE_TAG=dev (а не IMAGE_TAG=local)
    local_block_idx = workflow.index('local)')
    # следующая IMAGE_TAG после этого индекса
    local_block = workflow[local_block_idx:local_block_idx + 400]
    assert "IMAGE_TAG=dev" in local_block, (
        "Ретро #1379: environment=local должен алиаситься на IMAGE_TAG=dev, "
        "а не оставаться IMAGE_TAG=local (голый тег 'local' в registry не "
        "публикуется — compose pull падает)."
    )
    # Должен быть явный warning с упоминанием ретро
    assert "WARNING: environment=local" in workflow
    assert "issue #1379" in workflow


def test_deploy_pull_ignores_compose_pull_policy():
    """Issue #2609 (16.09): docker/vision/docker-compose.yaml ставит
    pull_policy: if_not_present (#2634). С ним голый `docker compose pull`
    пишет «Skipped Image is already present locally» и не обновляет :dev —
    деплой проходил зелёным, а робот оставался на старых образах."""
    workflow = WORKFLOW_PATH.read_text(encoding="utf-8")
    # Issue #2930: сам pull переехал в preflight-скрипт, который оба
    # Pull-шага (Vision Pi и Main Pi) вызывают перед Stop Containers.
    preflight = (Path(__file__).resolve().parents[2] / "scripts/deploy/preflight_pull_images.sh").read_text(encoding="utf-8")
    assert workflow.count("scripts/deploy/preflight_pull_images.sh") >= 3, "ожидались pull-шаги для Vision, Sound и Main Pi"

    pulls = [
        line
        for line in (workflow + "\n" + preflight).splitlines()
        if "docker compose pull" in line and not line.strip().startswith("#") and "echo" not in line
    ]
    assert pulls, "docker compose pull не найден ни в workflow, ни в preflight"
    for line in pulls:
        assert "--policy always" in line, f"pull без --policy always: {line.strip()}"


def test_vision_autostart_does_not_pull_from_registry():
    """Issue #4533: автозапуск использует локальный кэш, обновление — через деплой."""
    setup = (Path(__file__).resolve().parents[2] / "scripts/setup/setup_vision_pi.sh").read_text(encoding="utf-8")
    exec_pre = [line for line in setup.splitlines() if line.startswith("ExecStartPre=") and "compose pull" in line]
    assert not exec_pre, f"autostart не должен ждать registry: {exec_pre}"


# ── Vision Pi: reinstall systemd units (issue #3018, ретро run 43035890763) ──────

VISION_UPDATE_CODE_STEP = "[Vision Pi] Update Code"
VISION_REINSTALL_STEP = "[Vision Pi] Reinstall Systemd Units + Health Timer (issue #3018)"


def test_vision_reinstall_systemd_units_runs_after_update_code():
    """Инвариант порядка: reinstall применяет source на Pi, поэтому репозиторий
    там обязан быть обновлён ДО проверки diff'ов против origin/develop. Если
    reinstall встанет раньше Update Code, рабочая копия сравнится со старым
    develop, skip сработает, а свежий setup_vision_pi.sh приедет без reinstall."""
    names = [name for name, _ in _steps(WORKFLOW_PATH.read_text(encoding="utf-8"))]
    assert names.index(VISION_UPDATE_CODE_STEP) < names.index(VISION_REINSTALL_STEP)


def test_vision_reinstall_rejects_unit_with_stale_compose_pull_pre():
    """Ретро run 43035890763 (после #4533 / PR #4667): unit на Vision Pi сохранил
    `ExecStartPre=-/usr/bin/docker compose pull ...`, а шаг отрапортовал
    «skip reinstall». Причина: Restart=on-failure и ExecStart=...--pull never
    в #4533 не менялись, поэтому старый unit проходил все grep-проверки
    контракта. Skip-условие обязано отвергать unit с `ExecStartPre=.*compose pull`,
    иначе снятие pull из автозапуска не доходит до уже установленных Pi."""
    steps = dict(_steps(WORKFLOW_PATH.read_text(encoding="utf-8")))
    body = steps[VISION_REINSTALL_STEP]
    assert re.search(
        r"!\s*systemctl cat robbox-vision\.service \| grep -q '\^ExecStartPre=.*compose pull'",
        body,
    ), "skip-условие reinstall не отвергает unit со stale ExecStartPre compose pull"
    assert re.search(
        r"!\s*systemctl cat robbox-vision\.service \| grep -q '\^After=.*network-online\.target'",
        body,
    ), "skip-условие reinstall не отвергает unit с After=network-online.target (#4533)"
    assert re.search(
        r"systemctl cat robbox-vision\.service \| grep -q '\^TimeoutStartSec=900\$'",
        body,
    ), "skip-условие reinstall не отвергает unit без TimeoutStartSec=900 (#4533)"


def test_vision_reinstall_rejects_unit_that_requires_docker():
    """#5324, 10.12.2026: юнит с `Requires=docker.service` отменялся, когда docker не поднимался с первого
    раза. Новый юнит ставит `Wants=`. Старый проходит остальные проверки контракта, поэтому skip-условие
    обязано отвергать его явно — иначе исправление не дойдёт до уже установленной платы."""
    steps = dict(_steps(WORKFLOW_PATH.read_text(encoding="utf-8")))
    body = steps[VISION_REINSTALL_STEP]
    assert re.search(
        r"!\s*systemctl cat robbox-vision\.service \| grep -q '\^Requires=docker\.service'",
        body,
    ), "skip-условие reinstall не отвергает unit с Requires=docker.service (#5324)"


# ── ADR-0159: Sound Pi как третий узел деплоя ───────────────────────────────────

def _compose_dirs():
    root = Path(__file__).resolve().parents[2] / "docker"
    return sorted(d.name for d in root.iterdir() if (d / "docker-compose.yaml").is_file() and d.name in {n for _, n in NODES})


def test_every_node_compose_dir_has_a_deploy_pipeline():
    """Для каждого каталога docker/{main,vision,sound} с compose в workflow есть
    полный набор шагов Update/Pull/Stop/Start/Check Container Status/Logs, и они
    ходят именно в этот каталог (а не копируют чужой по ошибке)."""
    workflow = WORKFLOW_PATH.read_text(encoding="utf-8")
    steps = dict(_steps(workflow))
    assert _compose_dirs() == ["main", "sound", "vision"], "каталог compose узла появился/исчез — обнови NODES"

    for pi, short in NODES:
        for action in ("Update Code", "Pull Docker Images", "Stop Containers", "Start Containers",
                       "Sync System Time", "Check Container Status", "Check Container Logs"):
            assert f"[{pi}] {action}" in steps, f"нет шага [{pi}] {action}"
        for action in ("Pull Docker Images", "Stop Containers", "Start Containers"):
            assert f"docker/{short}" in steps[f"[{pi}] {action}"], f"[{pi}] {action} не ходит в docker/{short}"
        status = steps[f"[{pi}] Check Container Status"]
        assert f"docker/{short}" in status
        assert f"env.{short}_pi_ip" in status, f"[{pi}] проверка статуса ходит не на свою плату"
        assert f"{short}_healthy=" in status, f"[{pi}] проверка статуса пишет чужой выход"
        assert f"SCOPE={short}" in steps[f"[{pi}] Check Container Logs"]
        assert "ROBBOX_SOUND_HOST:-10.1.1.12" in workflow


def test_node_order_is_vision_then_sound_then_main():
    """ADR-0159 §3.4: Vision → Sound → Main."""
    names = [name for name, _ in _steps(WORKFLOW_PATH.read_text(encoding="utf-8"))]
    starts = [names.index(f"[{pi}] Start Containers") for pi, _ in NODES]
    assert starts == sorted(starts)


def test_sound_pi_ip_is_set_in_every_environment():
    workflow = WORKFLOW_PATH.read_text(encoding="utf-8")
    # Адрес задаётся один раз дефолтом переменной и действует на все ветки (#4375).
    assert workflow.count("ROBBOX_SOUND_HOST:-10.1.1.12") == 1
    assert workflow.count("ROBBOX_VISION_HOST:-10.1.1.11") == 1
    assert workflow.count("ROBBOX_MAIN_HOST:-10.1.1.10") == 1


def test_voice_resource_pack_goes_to_sound_and_hef_stays_on_vision():
    """Модели STT/TTS, сэмплы и партитуры — для voice-assistant/supercollider (Sound Pi);
    Hailo HEF — PCIe-карта на Vision Pi (ADR-0159 §2.5)."""
    steps = dict(_steps(WORKFLOW_PATH.read_text(encoding="utf-8")))
    stt = steps["[Sound Pi] Ensure STT/TTS models (Ресурсный пак, Этап 3)"]
    samples = steps["[Sound Pi] Ensure Renardo samples (Ресурсный пак, хук)"]
    for body in (stt, samples):
        assert "env.sound_pi_ip" in body and "vision_pi_ip" not in body
    assert "--only vosk-ru-small,silero-tts-v5-ru" in stt
    assert "score-library" in samples
    assert not [n for n in steps if n.startswith("[Vision Pi]") and ("STT/TTS" in n or "Renardo" in n)]
    hef = next(body for name, body in steps.items() if name.startswith("[Vision Pi] Ensure HEF"))
    assert "env.vision_pi_ip" in hef and "yolov8n-hef,retinaface-hef,arcface-hef" in hef


def test_every_open_resource_is_asked_for_and_looked_for():
    """Пак зовётся с `--only`: запись манифеста, которой нет ни в одном вызове, на робота не попадёт, а узел без модели не падает -
    молчит. Так не доехали поза, одежда и своя читалка табличек (#7602, #7610): 01.01.2027 позу включили, а файла на плате нет.
    Модели ещё и ищут после пака: не встала - в выкатке предупреждение."""
    import yaml

    repo = WORKFLOW_PATH.parents[2]
    manifest = yaml.safe_load((repo / "docker/vision/scripts/resource_pack/manifest.yaml").read_text(encoding="utf-8"))
    workflow = WORKFLOW_PATH.read_text(encoding="utf-8")
    asked = {name for names in re.findall(r"\$RESOURCE_PACK --only ([\w,-]+)", workflow) for name in names.split(",")}
    resources = [entry for entry in manifest["resources"] if entry["type"] == "open"]
    forgotten = [entry["name"] for entry in resources if entry["name"] not in asked]
    assert not forgotten, f"выкатка не просит у пака: {forgotten} - допиши их в --only шага своей платы"
    models = [entry["target"] for entry in resources if entry["kind"] in ("hef", "model-file")]
    unseen = [target for target in models if target.split("/models/")[-1] not in workflow]
    assert models and not unseen, f"выкатка не проверяет, встали ли: {unseen}"


def test_resource_pack_runs_with_a_terminal_so_a_cancelled_run_stops_it():
    """#6302, 20.12.2026: отмену отката в 11:37:50Z команда пака на Sound пережила — у неё не было терминала, SIGHUP
    при обрыве ssh не пришёл, она работала дальше и поставила бы старый пак поверх нового — её сняли руками через
    минуту. С `ssh -tt` у команды свой терминал:
    отмена прогона рвёт ssh, и плата снимает её. Касается каждого вызова apply_resource_pack.sh по ssh."""
    calls = []
    for name, body in _steps(WORKFLOW_PATH.read_text(encoding="utf-8")):
        joined = re.sub(r"\\\s*\n\s*", " ", body)
        code = [line for line in joined.splitlines() if not line.strip().startswith("#")]
        calls += [(name, line) for line in code if "$RESOURCE_PACK" in line and re.search(r"\bssh\b", line)]
    assert len(calls) >= 3, f"вызовов пака по ssh меньше трёх (HEF, STT/TTS, сэмплы и партитуры): {calls}"
    without_terminal = [name for name, line in calls if not re.search(r"\bssh -tt\b", line)]
    assert not without_terminal, f"пак по ssh без терминала (-tt): {without_terminal}"


def test_sound_pi_checks_host_secrets_before_stopping_the_stack():
    names = [name for name, _ in _steps(WORKFLOW_PATH.read_text(encoding="utf-8"))]
    secrets = next(i for i, n in enumerate(names) if n.startswith("[Sound Pi] Check .env.secrets"))
    assert secrets < names.index("[Sound Pi] Stop Containers")
    assert names.index("[Sound Pi] Update Code") < secrets
    body = dict(_steps(WORKFLOW_PATH.read_text(encoding="utf-8")))[names[secrets]]
    assert "exit 1" in body and "docker/sound/.env.secrets" in body


@pytest.mark.parametrize("pi, directory", NODES)
def test_expected_containers_match_compose_services_without_profile(pi, directory):
    """Список EXPECTED_CONTAINERS в шаге статуса не должен разойтись с compose платы.

    До 23.12.2026 список был только у Sound Pi: пустой `docker compose ps` на Vision или Main давал
    «✅ All … containers running»."""
    import yaml

    compose_path = Path(__file__).resolve().parents[2] / "docker" / directory / "docker-compose.yaml"
    compose = yaml.safe_load(compose_path.read_text(encoding="utf-8"))
    always_on = [s for s in compose["services"].values() if not s.get("profiles")]
    body = dict(_steps(WORKFLOW_PATH.read_text(encoding="utf-8")))[f"[{pi}] Check Container Status"]
    m = re.search(r'EXPECTED_CONTAINERS="([^"]*)"', body)
    assert m, f"EXPECTED_CONTAINERS не задан для {pi}"
    assert sorted(m.group(1).split()) == sorted(s["container_name"] for s in always_on)
    # Обязательный контейнер обязан работать, а не завершаться: разовому (restart: no) здесь не место.
    assert {s.get("restart") for s in always_on} == {"unless-stopped"}


def test_no_systemd_unit_reinstall_for_sound():
    """ADR-0159 §2.5: «Ensure systemd unit» (reinstall_vision_pi_systemd.sh) на Sound не копируем."""
    names = [name for name, _ in _steps(WORKFLOW_PATH.read_text(encoding="utf-8"))]
    assert not [n for n in names if n.startswith("[Sound Pi]") and "Systemd" in n]


def test_sound_pull_covers_supervisor_image_used_by_supervisor_and_avatar_arbiter():
    """ТАРС и avatar-arbiter — один образ supervisor, оба на Sound Pi (ADR-0159 PR-7, В9).
    Sound-pull берёт образы из `docker compose config --images` (preflight), поэтому образ
    подтянется, пока оба описаны в compose Sound; тест ловит переезд арбитра обратно/в третье
    место и появление арбитра в compose Vision (две реализации)."""
    import yaml

    root = Path(__file__).resolve().parents[2]
    sound = yaml.safe_load((root / "docker/sound/docker-compose.yaml").read_text(encoding="utf-8"))["services"]
    vision = yaml.safe_load((root / "docker/vision/docker-compose.yaml").read_text(encoding="utf-8"))["services"]
    by_name = {s["container_name"]: s for s in sound.values() if s.get("container_name")}
    assert ":supervisor-" in by_name["avatar-arbiter"]["image"]
    assert by_name["avatar-arbiter"]["image"] == by_name["avatar-supervisor"]["image"]
    assert not [s for s in vision.values() if s.get("container_name") == "avatar-arbiter"]
    pull = dict(_steps(WORKFLOW_PATH.read_text(encoding="utf-8")))["[Sound Pi] Pull Docker Images"]
    assert "cd ~/rob_box_project/docker/sound" in pull and "preflight_pull_images.sh" in pull
    assert "docker compose config --images" in (root / "scripts/deploy/preflight_pull_images.sh").read_text(encoding="utf-8")


# Шаги, которые резолвят тег образа: pull качает, start создаёт контейнер
# (--pull never берёт то, что pull положил). Оба обязаны видеть один файл.
_TAG_STEPS = (
    "[Vision Pi] Pull Docker Images",
    "[Vision Pi] Start Containers",
    "[Sound Pi] Pull Docker Images",
    "[Sound Pi] Start Containers",
    "[Main Pi] Pull Docker Images",
    "[Main Pi] Start Containers",
)


def test_deploy_sources_image_versions_for_local_registry():
    """Issue #4763 (run 44078254848, staging+local): условие
    `[ registry_source != 'local' ]` не давало source'ить .image-versions.*,
    compose pull качал голый ${IMAGE_TAG} (twist-mux-humble-dev), а SHA-тег
    из файла (TWIST_MUX_TAG=dev-f77ae33) на диск робота не попадал. Сборка
    пушит SHA-тег в local registry до записи в файл (L-Build Pi Services,
    tag_and_push), так что исключение local нечем оправдать. registry_source
    выбирает только префикс реестра; skip по-прежнему не пулит (preflight)."""
    steps = dict(_steps(WORKFLOW_PATH.read_text(encoding="utf-8")))
    needle = (
        "if [ -f .image-versions.${{ env.IMAGE_TAG }} ]; "
        "then set -a && . .image-versions.${{ env.IMAGE_TAG }} && set +a; fi"
    )
    for name in _TAG_STEPS:
        body = steps[name]
        assert needle in body, f"{name}: .image-versions не source'ится"
        assert "!= 'local'" not in body, f"{name}: registry_source=local всё ещё исключён"


def test_wave2_services_are_expected_on_sound_and_gone_from_vision_checks():
    """telegram-bot, avatar-arbiter — обязательные контейнеры Sound Pi (EXPECTED_CONTAINERS);
    в шагах Vision на них ничего не завязано."""
    steps = dict(_steps(WORKFLOW_PATH.read_text(encoding="utf-8")))
    sound_status = steps["[Sound Pi] Check Container Status"]
    for name in ("telegram-bot", "avatar-arbiter"):
        assert name in re.search(r'EXPECTED_CONTAINERS="([^"]*)"', sound_status).group(1).split()
        for step_name, body in steps.items():
            if step_name.startswith("[Vision Pi]"):
                assert f"docker exec {name}" not in body and f"--filter name={name}" not in body, step_name


def test_no_board_expects_the_quest_console():
    """Консоль quest — сервис площадки (ADR-0178 Э3, #5848): ни одна плата робота не ждёт rob-box-quest.

    До #5848 Sound Pi ждал его в EXPECTED_CONTAINERS, и каждая выкатка поднимала на роботе вторую консоль рядом с
    консолью площадки; её гасили руками после каждой выкатки, один раз (13.12.2026) забыли до утра.
    """
    workflow = WORKFLOW_PATH.read_text(encoding="utf-8")
    expected_lists = re.findall(r'EXPECTED_CONTAINERS="([^"]*)"', workflow)
    assert expected_lists, "проверки контейнеров плат не найдены"
    for expected in expected_lists:
        assert "rob-box-quest" not in expected.split(), expected

def test_every_referenced_step_id_is_defined_once():
    """Опечатка в `steps.sound_status.outputs...` проявилась бы только на реальном
    деплое (пустая строка -> "unknown"/ложный success) - ловим статически."""
    workflow = WORKFLOW_PATH.read_text(encoding="utf-8")
    ids = re.findall(r"(?m)^        id: (\w+)\s*$", workflow)
    assert len(ids) == len(set(ids)), f"повторяющиеся id шагов: {sorted(i for i in ids if ids.count(i) > 1)}"
    referenced = set(re.findall(r"steps\.(\w+)\.outputs", workflow))
    assert referenced <= set(ids), f"ссылки на несуществующие шаги: {sorted(referenced - set(ids))}"
    for node in ("vision", "sound", "main"):
        assert {f"{node}_status", f"{node}_logs", f"{node}_topics"} <= set(ids)


# ── Issue #4653 / #5110: слепой бан снят, на его месте fail-closed предпроверка ──


def test_blind_ban_is_gone_and_preflight_is_reachable_before_stop():
    """Инцидент 10.11 (run 42861316455): local+production выкачал голые
    *-humble-latest. Слепой бан (exit 1 в Setup, до SSH) закрыл комбинацию,
    но и предпроверку пинов: local+production умирал раньше шага preflight.
    Решение Шифу 22.11.2026 (#5110): бан снят, комбинация разрешена только
    если предпроверка reachable и стоит до Stop Containers. Плавающий тег
    и отсутствующий пин ловит scripts/ci/verify_prod_local_tags.sh, не exit 1
    в Setup."""
    workflow = WORKFLOW_PATH.read_text(encoding="utf-8")
    steps = _steps(workflow)
    names = [name for name, _ in steps]
    setup = dict(steps)["Setup SSH and Environment"]
    assert not re.search(
        r'registry_source \}\}" = "local".*environment \}\}" = "production"',
        setup,
        re.DOTALL,
    ), "слепой бан #4653 (local+production в Setup) всё ещё на месте"
    idx = next(
        i for i, (_, body) in enumerate(steps) if "verify_prod_local_tags.sh" in body
    )
    body = steps[idx][1]
    assert "registry_source == 'local'" in body
    assert "${{ env.IMAGE_TAG }}" in body
    for gate in (
        "Verify SSH Tools and Connectivity",
        "[Vision Pi] Stop Containers",
        "[Sound Pi] Stop Containers",
        "[Main Pi] Stop Containers",
    ):
        assert idx < names.index(gate), f"предпроверка обязана стоять до {gate}"


# ── Issue #5110: пины локального registry проверяются ДО SSH ────────────────


def test_local_registry_deploy_verifies_pins_before_ssh():
    """Гард #4653 закрыл недокументированную комбинацию, но не саму дыру:
    при registry_source=local деплой всё равно уходил на Pi со stale-пинами
    (замер 23.11.2026 в registry 10.1.1.249:5000: latest-b2e7144 нет для
    teleop и quest). Теперь шаг preflight зовёт
    scripts/ci/verify_prod_local_tags.sh со свежим IMAGE_TAG и стоит до
    первого SSH-шага — на Pi ничего не останавливается."""
    steps = _steps(WORKFLOW_PATH.read_text(encoding="utf-8"))
    names = [name for name, _ in steps]
    idx = next(i for i, (_, body) in enumerate(steps) if "verify_prod_local_tags.sh" in body)
    body = steps[idx][1]
    assert "registry_source == 'local'" in body
    assert "${{ env.IMAGE_TAG }}" in body
    first_ssh = names.index("Verify SSH Tools and Connectivity")
    assert idx < first_ssh
    assert not re.search(r"if:.*dry_run", body), "сухой прогон обязан проверить пины: без образов деплой не пройдёт"
