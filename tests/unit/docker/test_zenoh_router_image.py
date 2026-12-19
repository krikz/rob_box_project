"""Рецепт образа роутера zenoh с исправлением возврата ExprId (ADR-0179, #5242).

Образ собирается редко и долго, поэтому сборку эти тесты не запускают. Они сторожат то, на чём образ держится:
закреплённые версии, один патч, одно имя образа во всех местах — в рецепте, в workflow и в compose трёх плат.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
ROUTER_DIR = REPO_ROOT / "docker" / "common" / "zenoh-router"
DOCKERFILE = ROUTER_DIR / "Dockerfile"
PATCH = ROUTER_DIR / "patches" / "zenoh-pr2835-reclaim-expr-ids.patch"
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "L-Build Zenoh Router.yml"
ADR = REPO_ROOT / "docs" / "adr" / "0179-zenoh-router-expr-id-fix-own-image.md"
BOARDS = ("main", "vision", "sound")
REGISTRY_CLEANUP = REPO_ROOT / "docker" / "build" / "scripts" / "cleanup_registry.sh"


def _dockerfile() -> str:
    return DOCKERFILE.read_text(encoding="utf-8")


def _zenoh_version() -> str:
    match = re.search(r"^ARG ZENOH_VERSION=(\S+)$", _dockerfile(), re.M)
    assert match, "в Dockerfile нет ARG ZENOH_VERSION=<версия>"
    return match.group(1)


def _image_tag() -> str:
    return f"zenoh-router-{_zenoh_version()}-pr2835"


def test_sources_are_pinned_by_tag_and_commit() -> None:
    """Тег в чужом репозитории можно передвинуть. Сборка обязана остановиться, если он указывает на другой коммит."""
    text = _dockerfile()
    assert re.search(r"^ARG ZENOH_COMMIT=[0-9a-f]{40}$", text, re.M)
    assert 'git clone --depth 1 --branch "$ZENOH_VERSION" https://github.com/eclipse-zenoh/zenoh.git /zenoh' in text
    assert 'test "$(git -C /zenoh rev-parse HEAD)" = "$ZENOH_COMMIT"' in text


def test_patch_must_apply_cleanly_before_it_is_applied() -> None:
    text = _dockerfile()
    check = text.index("git apply --check /patches/zenoh-pr2835-reclaim-expr-ids.patch")
    apply = text.index("git apply /patches/zenoh-pr2835-reclaim-expr-ids.patch")
    assert check < apply
    assert "COPY patches/zenoh-pr2835-reclaim-expr-ids.patch /patches/" in text


def test_patch_touches_only_the_routing_code_of_zenoh() -> None:
    raw = PATCH.read_bytes()
    assert b"\r\n" not in raw, "патч с CRLF не ляжет на исходники с LF"
    files = re.findall(r"^diff --git a/(\S+) b/\S+$", raw.decode("utf-8"), re.M)
    assert sorted(files) == [
        "zenoh/src/net/routing/dispatcher/face.rs",
        "zenoh/src/net/routing/dispatcher/resource.rs",
        "zenoh/src/net/routing/hat/broker/token.rs",
        "zenoh/src/net/routing/hat/peer/token.rs",
        "zenoh/src/net/tests/regions/expr_id.rs",
        "zenoh/src/net/tests/regions/mod.rs",
    ]


def test_router_and_plugins_are_built_together_and_dynamically() -> None:
    """Плагин от другой сборки zenohd не загрузит; статический zenohd не загрузит никакой."""
    text = _dockerfile()
    assert 'ENV RUSTFLAGS="-C target-feature=-crt-static"' in text
    build = re.search(r"xx-cargo build --release (.+?) --target-dir", text)
    assert build, "нет одной команды сборки"
    assert build.group(1).split() == ["-p", "zenohd", "-p", "zenoh-plugin-rest", "-p", "zenoh-plugin-storage-manager"]
    assert text.count("cargo build") == 1


def test_result_is_the_stock_image_with_three_files_replaced() -> None:
    """Alpine, busybox и пути остаются штатными: на них стоят start_zenoh_router.sh и healthcheck."""
    final = _dockerfile().split("\nFROM ")[-1]
    assert final.startswith("eclipse/zenoh:${ZENOH_VERSION}\n")
    copies = re.findall(r"^COPY --from=build (\S+) (\S+)$", final, re.M)
    assert copies == [
        ("/dist/zenohd", "/zenohd"),
        ("/dist/libzenoh_plugin_rest.so", "/libzenoh_plugin_rest.so"),
        ("/dist/libzenoh_plugin_storage_manager.so", "/libzenoh_plugin_storage_manager.so"),
    ]
    assert not re.search(
        r"^(RUN|ENTRYPOINT|CMD) ", final, re.M
    ), "в последней стадии команд нет: она не требует эмуляции"
    start = (REPO_ROOT / "docker/common/scripts/zenoh-router/start_zenoh_router.sh").read_text(encoding="utf-8")
    assert 'exec /zenohd -c "$CONFIG_FILE"' in start


def test_build_stage_runs_on_the_builder_architecture() -> None:
    text = _dockerfile()
    assert "FROM --platform=$BUILDPLATFORM rust:alpine AS build" in text
    assert re.search(
        r"^FROM --platform=\$BUILDPLATFORM tonistiigi/xx:\d+\.\d+\.\d+ AS xx$", text, re.M
    ), "помощник закреплён версией"
    assert 'xx-verify "/out/$triple/release/zenohd"' in text


def _matrix() -> list[dict]:
    workflow = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    return workflow["jobs"]["build-zenoh-router"]["strategy"]["matrix"]["include"]


def test_image_name_states_the_version_and_the_fix_everywhere() -> None:
    tag = _image_tag()
    images = {item["platform"]: item["image"] for item in _matrix()}
    assert images == {
        "linux/arm64": f"localhost:5000/krikz/rob_box:{tag}",
        "linux/amd64": f"localhost:5000/krikz/rob_box:{tag}-amd64",
    }, "платы — тег без суффикса, роутер площадки на katana — `-amd64` (#6219)"
    assert f"krikz/rob_box:{tag}" in (ROUTER_DIR / "README.md").read_text(encoding="utf-8")
    assert f"krikz/rob_box:{tag}" in ADR.read_text(encoding="utf-8")


def test_workflow_builds_this_recipe_through_the_common_action() -> None:
    workflow = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    steps = workflow["jobs"]["build-zenoh-router"]["steps"]
    build = next(step for step in steps if step.get("uses") == "./.github/actions/l-build-service")
    assert build["with"]["dockerfile-path"] == "docker/common/zenoh-router/Dockerfile"
    assert build["with"]["build-context"] == "docker/common/zenoh-router"
    assert build["with"]["tags"] == "${{ env.ROUTER_IMAGE }}"
    assert build["with"]["platform"] == "${{ matrix.platform }}"
    job = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))["jobs"]["build-zenoh-router"]
    assert job["env"] == {"ROUTER_IMAGE": "${{ matrix.image }}", "ROUTER_PLATFORM": "${{ matrix.platform }}"}
    assert job["strategy"]["max-parallel"] == 1, "сборка zenoh грузит раннер целиком — по одной архитектуре"
    assert build["if"] == "steps.plan.outputs.exists != 'true'", "готовый образ не пересобирается"
    names = [step.get("name") for step in steps]
    assert names.index("Build zenoh router image") < names.index("Verify image is in registry")


@pytest.mark.parametrize("board", BOARDS)
def test_boards_run_the_image_this_recipe_builds(board: str) -> None:
    """Плата берёт образ с тем именем, под которым его кладёт в реестр workflow: другое имя — «No such image»."""
    compose = yaml.safe_load((REPO_ROOT / "docker" / board / "docker-compose.yaml").read_text(encoding="utf-8"))
    image = compose["services"]["zenoh-router"]["image"]
    assert image == f"${{SERVICE_IMAGE_PREFIX:-ghcr.io/krikz/rob_box}}:{_image_tag()}", image


def test_sandbox_image_is_named_after_the_same_version_and_fix() -> None:
    """Песочница HIL собирает роутер из этого же рецепта под своим именем. Имя называет ту же версию и то же
    исправление: смена версии в рецепте без песочницы — красный тест."""
    name = f"rob_box_zenoh_router:{_zenoh_version()}-pr2835"
    for relative in ("scripts/hil/hil.conf", "docker/sim/compose.hil.yaml", "docs/runbooks/hil-turns.md"):
        assert name in (REPO_ROOT / relative).read_text(encoding="utf-8"), relative
    assert name in (ROUTER_DIR / "README.md").read_text(encoding="utf-8")


def test_registry_cleanup_does_not_take_the_router_tag_for_a_build_version() -> None:
    """Уборка реестра удаляет старые теги вида `<имя>-<sha>`. Тег роутера постоянный: под этот вид он не попадает.

    Иначе после нескольких сборок других образов уборка сняла бы единственный образ роутера, и деплой встал бы
    на предпроверке.
    """
    cleanup = REGISTRY_CLEANUP.read_text(encoding="utf-8")
    build_version = r"^(.*)-([0-9a-f]{7,40})(-(?:amd64|arm64))?$"
    assert f'sha_re = re.compile(r"{build_version}")' in cleanup, "правило уборки изменилось: сверить тег роутера"
    assert re.match(build_version, _image_tag()) is None, _image_tag()


def test_workflow_checks_the_built_image_on_the_target_architecture() -> None:
    """Сборка идёт без эмуляции, поэтому готовый образ обязан быть запущен под своей архитектурой (arm64 — платы,
    amd64 — площадка): версия, старт, плагин REST."""
    workflow = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    steps = workflow["jobs"]["build-zenoh-router"]["steps"]
    runs = {step["name"]: step.get("run", "") for step in steps if "name" in step}
    version = runs["Smoke — zenohd под целевой архитектурой называет версию"]
    assert '--platform "$ROUTER_PLATFORM" --entrypoint /zenohd' in version
    assert f"zenohd v{_zenoh_version()}-modified".replace(".", r"\.") in version
    start = runs["Smoke — роутер стартует скриптом проекта, REST отвечает"]
    assert (
        "/scripts/start_zenoh_router.sh" in start
        and "docker cp docker/common/config zenoh-router-smoke:/common_config" in start
    )
    assert "http://localhost:8000/@/local/router" in start and "Successfully started plugin rest" in start
    assert " -v " not in start, "раннер — контейнер: том с его путём хост не увидит, файлы кладутся docker cp"
    cleanup = next(step for step in steps if step.get("name") == "Remove smoke container")
    assert cleanup["if"] == "always()"
    names = [step.get("name") for step in steps]
    assert names.index("Verify image is in registry") < names.index("Smoke — zenohd под целевой архитектурой называет версию")
    assert '--platform "$ROUTER_PLATFORM"' in start
