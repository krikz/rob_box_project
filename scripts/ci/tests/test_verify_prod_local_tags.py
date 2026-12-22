"""Fail-closed проверка пинов .image-versions.<tag> до SSH (issue #5110, #4653).

Деплой с registry_source=local берёт образы по пинам из локального registry.
Отсутствующий или плавающий пин раньше проявлялся только после остановки стека
на Pi (compose pull падает) либо молча — старым образом (тихая деградация).
Замер 23.11.2026: prod-пины `latest-b2e7144` разрешались для 14 сервисов из 16 —
`teleop-humble-latest-b2e7144` и `quest-humble-latest-b2e7144` в registry нет.

Тесты не ходят в настоящий registry: поднимают локальный HTTP-сервер на
127.0.0.1 со своим набором манифестов и передают его адрес через
ROBBOX_REGISTRY_HOST. Живой реестр — только источник фактов, не зависимость.
"""

import http.server
import importlib.util
import os
import re
import shutil
import subprocess
import threading
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts" / "ci" / "verify_prod_local_tags.sh"
WORKFLOW = ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"

# Реальные пины staging 23.11.2026 (Main Pi, чекаут 369a33f05): все 16 = dev-04556b7.
STAGING_PINS = {
    "main": {
        "TWIST_MUX_TAG": "dev-04556b7",
        "ROBOT_STATE_PUBLISHER_TAG": "dev-04556b7",
        "RTABMAP_TAG": "dev-04556b7",
        "ROS2_CONTROL_TAG": "dev-04556b7",
        "LSLIDAR_TAG": "dev-04556b7",
        "PERCEPTION_TAG": "dev-04556b7",
        "NAV2_TAG": "dev-04556b7",
        "TELEOP_TAG": "dev-04556b7",
    },
    "vision": {
        "OAK_D_TAG": "dev-04556b7",
        "LED_MATRIX_TAG": "dev-04556b7",
        "CEILING_CAMERA_TAG": "dev-04556b7",
        "VISION_HAILO_TAG": "dev-04556b7",
    },
    "sound": {
        "VOICE_ASSISTANT_TAG": "dev-04556b7",
        "TELEGRAM_BOT_TAG": "dev-04556b7",
        "SUPERVISOR_TAG": "dev-04556b7",
        "QUEST_TAG": "dev-04556b7",
        "PERCEPTION_TAG": "dev-04556b7",
    },
}

PROD_PINS = {
    component: dict.fromkeys(pins, "latest-b2e7144")
    for component, pins in STAGING_PINS.items()
}
# В registry есть 14 из 16 prod-тегов; у teleop и quest — только плавающие.
PROD_MISSING = {"teleop-lyrical-latest-b2e7144", "quest-lyrical-latest-b2e7144"}


def _image_name(pin_var: str, ros_distro: str = "lyrical") -> str:
    return f"{pin_var[: -len('_TAG')].lower().replace('_', '-')}-{ros_distro}"


def _all_images(pins: dict, tag: str) -> set:
    return {f"{_image_name(var)}-{tag}" for group in pins.values() for var in group}


class _RegistryHandler(http.server.BaseHTTPRequestHandler):
    manifests: set = set()

    def do_GET(self):  # noqa: N802 — API http.server
        if self.path == "/v2/":
            code = 200
        elif self.path.startswith("/v2/krikz/rob_box/manifests/"):
            code = 200 if self.path.rsplit("/", 1)[-1] in self.manifests else 404
        else:
            code = 404
        self.send_response(code)
        self.send_header("Content-Length", "0")
        self.end_headers()

    def log_message(self, *args):  # тишина в pytest output
        pass


@pytest.fixture
def registry(monkeypatch):
    """Локальный fake registry: registry({tag1, tag2, ...}) → адрес host:port."""
    servers = []

    def start(manifests):
        handler = type("Handler", (_RegistryHandler,), {"manifests": set(manifests)})
        srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        servers.append(srv)
        return f"127.0.0.1:{srv.server_address[1]}"

    yield start
    for srv in servers:
        srv.shutdown()


def _repo_copy(tmp_path: Path, pins: dict, tag: str) -> Path:
    """Копия нужных частей репо в tmp: скрипт + docker/<group>/.image-versions.<tag>."""
    root = tmp_path / "repo"
    (root / "scripts" / "ci").mkdir(parents=True)
    shutil.copy(SCRIPT, root / "scripts" / "ci" / "verify_prod_local_tags.sh")
    shutil.copy(
        ROOT / "scripts" / "ci" / "verify-image-in-registry.sh", root / "scripts" / "ci"
    )
    for group, group_pins in pins.items():
        (root / "docker" / group).mkdir(parents=True)
        (root / "docker" / group / f".image-versions.{tag}").write_text(
            "# тестовые пины\n" + "".join(f"{k}={v}\n" for k, v in group_pins.items()),
            encoding="utf-8",
        )
    return root


ROLES = ("main", "vision", "sound")
STATIC_NOTE = "(постоянный тег из compose)"


def _with_real_compose(root: Path) -> Path:
    """Кладёт в копию репо compose трёх ролей из репозитория: из них скрипт берёт постоянные теги."""
    for role in ROLES:
        target = root / "docker" / role
        target.mkdir(parents=True, exist_ok=True)
        shutil.copy(ROOT / "docker" / role / "docker-compose.yaml", target)
    return root


def _release_builder():
    """scripts/build/release.py как модуль: второй читатель постоянных тегов (сборщик релиза)."""
    spec = importlib.util.spec_from_file_location(
        "release_for_static_tags", ROOT / "scripts" / "build" / "release.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _static_tags_by_release_builder() -> set:
    release_py = _release_builder()
    tags = set()
    for role in ROLES:
        compose = yaml.safe_load(
            (ROOT / "docker" / role / "docker-compose.yaml").read_text(encoding="utf-8")
        )
        tags |= set(release_py.compose_static_images(compose).values())
    return tags


def _static_lines(stdout: str) -> list:
    return [line.strip() for line in stdout.splitlines() if STATIC_NOTE in line]


def _run(root: Path, tag: str, registry_addr: str):
    env = dict(os.environ)
    env["ROBBOX_REGISTRY_HOST"] = registry_addr
    return subprocess.run(
        ["bash", str(root / "scripts" / "ci" / "verify_prod_local_tags.sh"), tag],
        env=env,
        capture_output=True,
        text=True,
        timeout=120,
    )


def test_all_pins_present_passes(tmp_path, registry):
    """Staging 23.11.2026: 16/16 пинов dev-04556b7 есть в registry → rc 0."""
    root = _repo_copy(tmp_path, STAGING_PINS, "dev")
    addr = registry(_all_images(STAGING_PINS, "dev-04556b7"))

    proc = _run(root, "dev", addr)

    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert "все 16 пинов" in proc.stdout
    assert "::error" not in proc.stdout


def test_missing_pin_fails_closed_before_any_ssh(tmp_path, registry):
    """Prod 23.11.2026: teleop/quest latest-b2e7144 в registry нет →
    ::error с именем образа и ненулевой rc (деплой не доходит до SSH)."""
    root = _repo_copy(tmp_path, PROD_PINS, "latest")
    present = _all_images(PROD_PINS, "latest-b2e7144") - PROD_MISSING
    addr = registry(present)

    proc = _run(root, "latest", addr)

    assert proc.returncode == 1, proc.stdout + proc.stderr
    for image in sorted(PROD_MISSING):
        assert "::error" in proc.stdout and image in proc.stdout
    assert "отсутствующих в registry 2" in proc.stdout
    # Остальные 14 прошли — падение не валит всё подряд.
    assert "✅ teleop" not in proc.stdout


def test_humble_tag_cannot_satisfy_lyrical_preflight(tmp_path, registry):
    root = _repo_copy(tmp_path, {"main": {"TELEOP_TAG": "dev-abc1234"}}, "dev")
    addr = registry({"teleop-humble-dev-abc1234"})

    proc = _run(root, "dev", addr)

    assert proc.returncode == 1, proc.stdout + proc.stderr
    assert "teleop-lyrical-dev-abc1234" in proc.stdout


def test_floating_pin_is_rejected(tmp_path, registry):
    """Пин `latest` вместо `latest-<sha>` — плавающий тег: ::error, rc 1,
    даже если такой образ в registry есть."""
    pins = {"main": {"TELEOP_TAG": "latest"}}
    root = _repo_copy(tmp_path, pins, "latest")
    addr = registry({"teleop-lyrical-latest"})

    proc = _run(root, "latest", addr)

    assert proc.returncode == 1, proc.stdout + proc.stderr
    assert "плавающий" in proc.stdout
    assert "TELEOP_TAG=latest" in proc.stdout


def test_unreachable_registry_fails_closed(tmp_path):
    """Registry недоступен → честный FAIL, а не «пины ок»."""
    root = _repo_copy(tmp_path, STAGING_PINS, "dev")

    proc = _run(root, "dev", "127.0.0.1:1")

    assert proc.returncode == 1, proc.stdout + proc.stderr
    assert "registry http://127.0.0.1:1 недоступен" in proc.stdout


def test_missing_pin_file_for_tag_is_an_error(tmp_path, registry):
    """Нет docker/*/.image-versions.<tag> — проверять нечего, rc 2."""
    root = _repo_copy(tmp_path, STAGING_PINS, "dev")
    addr = registry(_all_images(STAGING_PINS, "dev-04556b7"))

    proc = _run(root, "latest", addr)

    assert proc.returncode == 2, proc.stdout + proc.stderr
    assert ".image-versions.latest" in proc.stdout


def test_static_compose_images_are_checked_with_the_pins(tmp_path, registry):
    """ADR-0179: образ роутера zenoh назван в compose целиком, пина у него нет. Предпроверка
    берёт его тег из compose и ищет в registry вместе с пинами. Теги — те же, что закрепляет
    сборщик релиза: два читателя одного compose не расходятся."""
    static_tags = _static_tags_by_release_builder()
    assert static_tags, "в compose ролей нет ни одного своего образа с постоянным тегом"
    root = _with_real_compose(_repo_copy(tmp_path, STAGING_PINS, "dev"))
    addr = registry(_all_images(STAGING_PINS, "dev-04556b7") | static_tags)

    proc = _run(root, "dev", addr)

    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert _static_lines(proc.stdout) == [f"✅ {tag} {STATIC_NOTE}" for tag in sorted(static_tags)]
    assert "все 16 пинов" in proc.stdout
    assert "::error" not in proc.stdout


def test_missing_static_compose_image_fails_closed_before_any_ssh(tmp_path, registry):
    """Образа роутера нет в registry: плата получила бы новый compose без образа. Деплой
    останавливается здесь, сообщение называет тег и workflow, который образ собирает."""
    static_tags = _static_tags_by_release_builder()
    root = _with_real_compose(_repo_copy(tmp_path, STAGING_PINS, "dev"))
    addr = registry(_all_images(STAGING_PINS, "dev-04556b7"))

    proc = _run(root, "dev", addr)

    assert proc.returncode == 1, proc.stdout + proc.stderr
    assert _static_lines(proc.stdout) == [f"❌ {tag} {STATIC_NOTE}" for tag in sorted(static_tags)]
    errors = [line for line in proc.stdout.splitlines() if line.startswith("::error")]
    # Три роли называют один тег: сообщение одно на тег, а не по одному на роль.
    assert len(errors) == len(static_tags), proc.stdout
    for tag in static_tags:
        assert any(tag in line and "L: Build Zenoh Router" in line for line in errors), proc.stdout
    assert f"образов с постоянным тегом нет: {len(static_tags)}" in proc.stdout
    # Пины при этом на месте: отказ назван своим именем, а не «пина нет».
    assert "отсутствующих в registry 0" in proc.stdout


def test_only_a_tag_without_variables_counts_as_static(tmp_path, registry):
    """Образ сборки (переменные в теге) и сторонний образ постоянным тегом не считаются;
    пояснение после тега не мешает. Сборщик релиза читает тот же compose так же."""
    compose_text = (
        "services:\n"
        "  built:\n"
        "    image: ${SERVICE_IMAGE_PREFIX:-ghcr.io/krikz/rob_box}:teleop-${ROS_DISTRO:-lyrical}-${TELEOP_TAG:-${IMAGE_TAG}}\n"
        "  channel:\n"
        "    image: ${SERVICE_IMAGE_PREFIX:-ghcr.io/krikz/rob_box}:supercollider-${IMAGE_TAG:-local}\n"
        "  fixed:\n"
        "    image: ${SERVICE_IMAGE_PREFIX:-ghcr.io/krikz/rob_box}:tool-1.2.3-fix  # пояснение после тега\n"
        "  foreign:\n"
        "    image: grafana/promtail:3.6.11\n"
    )
    root = _repo_copy(tmp_path, STAGING_PINS, "dev")
    (root / "docker" / "main" / "docker-compose.yaml").write_text(compose_text, encoding="utf-8")
    addr = registry(_all_images(STAGING_PINS, "dev-04556b7"))

    proc = _run(root, "dev", addr)

    assert proc.returncode == 1, proc.stdout + proc.stderr
    assert _static_lines(proc.stdout) == [f"❌ tool-1.2.3-fix {STATIC_NOTE}"]
    assert _release_builder().compose_static_images(yaml.safe_load(compose_text)) == {"fixed": "tool-1.2.3-fix"}


def test_image_name_rule_matches_compose():
    """Правило `<VAR>_TAG → <var-with-dashes>-lyrical` — не догадка: каждый пин
    из настоящих .image-versions.* обязан встречаться в compose своего компонента
    именно как `image: …:<имя>-${ROS_DISTRO:-lyrical}-${VAR:-…}`. Пинов образов площадки в этих файлах нет
    (консоль quest — site_only, #5848; её строку образа сверяет test_service_manifest_sync.py)."""
    checked = 0
    for pin_file in sorted((ROOT / "docker").glob("*/.image-versions.*")):
        compose = pin_file.parent / "docker-compose.yaml"
        if not compose.exists():
            continue
        compose_text = compose.read_text(encoding="utf-8")
        for line in pin_file.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            var = line.split("=", 1)[0]
            if not var.endswith("_TAG"):
                continue
            base = var[: -len("_TAG")].lower().replace("_", "-")
            needle = "}:" + base + "-${ROS_DISTRO:-lyrical}-${" + var + ":-"
            assert needle in compose_text, (
                f"{pin_file}: {var} → {base}, но в {compose} нет строки образа "
                f"с этой парой (правило имени разошлось с compose)"
            )
            checked += 1
    assert checked >= 16, f"проверено только {checked} пинов — файлы пинов не найдены?"


def test_production_pins_are_sha_suffixes_not_floating():
    """Production-деплой берёт пины из docker/*/.image-versions.latest
    (workflow: environment=production → IMAGE_TAG=latest). Каждый *_TAG обязан
    быть latest-<sha>, не плавающим latest/dev/test/local: иначе local+production
    снова выкачает голый *-lyrical-latest, как в инциденте #4653."""
    floating = {"latest", "dev", "test", "local"}
    checked = 0
    for pin_file in sorted((ROOT / "docker").glob("*/.image-versions.latest")):
        for line in pin_file.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            var, _, value = line.partition("=")
            if not var.endswith("_TAG"):
                continue
            assert value not in floating, f"{pin_file}: {var}={value} — плавающий тег"
            assert value.startswith("latest-") and len(value) > len(
                "latest-"
            ), f"{pin_file}: {var}={value} — production-пин обязан быть latest-<sha>"
            checked += 1
    assert checked >= 16, f"в .image-versions.latest только {checked} пинов"


def test_workflow_runs_preflight_before_stop_and_ban_is_gone():
    """Слепой бан #4653 (local+production → exit 1 в Setup) снят: иначе
    предпроверка для production недостижима. Шаг preflight reachable при
    registry_source=local, в том числе в сухом прогоне, и стоит до Stop
    Containers и до первого SSH."""
    data = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    steps = [s for job in data["jobs"].values() for s in job.get("steps", [])]
    names = [s.get("name", "") for s in steps]
    idx = [
        i
        for i, name in enumerate(names)
        if "verify_prod_local_tags.sh" in str(steps[i].get("run", ""))
    ]
    assert idx, "в workflow нет шага с scripts/ci/verify_prod_local_tags.sh"
    preflight = steps[idx[0]]
    assert "#5110" in preflight["name"]
    assert preflight["if"] == "${{ inputs.registry_source == 'local' }}"
    first_ssh = next(
        i for i, name in enumerate(names) if name == "Verify SSH Tools and Connectivity"
    )
    assert idx[0] < first_ssh, "preflight обязан идти ДО первого SSH-шага"
    setup = next(s for s in steps if s.get("id") == "setup")
    assert not re.search(
        r'registry_source \}\}" = "local".*environment \}\}" = "production"',
        setup["run"],
        re.DOTALL,
    ), "слепой бан #4653 (local+production в Setup) всё ещё на месте"
    for gate in (
        "[Vision Pi] Stop Containers",
        "[Sound Pi] Stop Containers",
        "[Main Pi] Stop Containers",
    ):
        stop = next(i for i, name in enumerate(names) if name == gate)
        assert idx[0] < stop, f"preflight обязан идти ДО {gate}"
    # Production зовёт тот же скрипт с IMAGE_TAG=latest, не с голым latest.
    assert "IMAGE_TAG" in preflight["run"]
    assert "latest" not in preflight["run"].replace("${{ env.IMAGE_TAG }}", "")


def test_deploy_form_defaults_to_the_local_registry():
    """Умолчание формы — реестр сборочной машины (решение владельца 11.11.2026).

    До 23.12.2026 стоял github. Образов Lyrical в ghcr.io нет: пины набора
    dev-b5dbbb3 (nav2, oak-d, voice-assistant) отвечали там 404, и эта же
    предпроверка пинов при github не идёт.
    """
    data = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    triggers = data.get("on", data.get(True))  # PyYAML читает ключ `on` как True
    registry_source = triggers["workflow_dispatch"]["inputs"]["registry_source"]
    assert registry_source["default"] == "local"
    assert set(registry_source["options"]) == {"skip", "github", "local"}


def test_script_is_executable():
    assert os.access(SCRIPT, os.X_OK), "скрипт должен быть исполняемым (chmod +x)"
