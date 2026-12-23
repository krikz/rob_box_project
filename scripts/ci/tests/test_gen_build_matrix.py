"""Юнит-тесты для scripts/ci/gen_build_matrix.py (план §4.3).

scripts/ci/gen_build_matrix.py — читатель docker/build-manifest.yaml,
Phase 1 плана docs/plans/2026-09-15-service-manifest.md. Эти тесты
проверяют только библиотечные функции (load_manifest, topo_layers,
wave_entries, image_versions_map) на СИНТЕТИЧЕСКИХ
мини-манифестах — сверка с РЕАЛЬНЫМИ workflow-файлами делается отдельным
guard-тестом (scripts/ci/tests/test_service_manifest_sync.py).

scripts/ci/ — не пакет (нет __init__.py, в отличие от scripts/lint/),
поэтому модуль импортируется напрямую по пути, как это уже делается для
других standalone-скриптов репозитория (см. tests/unit/scripts/test_tars_stats.py,
scripts/testing/test_patch_rtabmap_launch.py).
"""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT_PATH = REPO_ROOT / "scripts" / "ci" / "gen_build_matrix.py"
REAL_MANIFEST = REPO_ROOT / "docker" / "build-manifest.yaml"

_SPEC = importlib.util.spec_from_file_location(
    "gen_build_matrix_under_test", SCRIPT_PATH
)
assert _SPEC is not None and _SPEC.loader is not None, f"{SCRIPT_PATH}: spec failed"
gen_build_matrix = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(gen_build_matrix)  # type: ignore[union-attr]


# --- helpers -------------------------------------------------------------


def _write_manifest(tmp_path: Path, services_yaml: str, pi: str = "test") -> Path:
    """Оборачивает фрагмент `services:` в валидный по форме манифест."""
    text = f"version: 1\npis:\n  {pi}:\n    services:\n{services_yaml}"
    p = tmp_path / "build-manifest.yaml"
    p.write_text(text, encoding="utf-8")
    return p


# --- 1. один независимый сервис ------------------------------------------


def test_single_independent_service(tmp_path):
    manifest_path = _write_manifest(
        tmp_path,
        """\
      alone:
        dockerfile: docker/vision/alone/Dockerfile
        build_context: "."
        base: null
        tag:
          ros_distro: true
        image_versions: false
""",
    )
    manifest = gen_build_matrix.load_manifest(manifest_path)
    services = gen_build_matrix.services_for_pi(manifest, "test")

    assert gen_build_matrix.topo_layers(services) == [["alone"]]


# --- 2. цепочка voice-base → voice-assistant → supervisor = три волны ------


def test_chain_becomes_one_wave_per_level(tmp_path):
    manifest_path = _write_manifest(
        tmp_path,
        """\
      voice-base:
        dockerfile: docker/vision/voice_base/Dockerfile
        build_context: docker/vision/voice_base
        base:
          family: rtabmap
        tag:
          ros_distro: true
        image_versions: false

      voice-assistant:
        dockerfile: docker/vision/voice_assistant/Dockerfile
        build_context: "."
        base:
          service: voice-base
        depends_on: [voice-base]
        tag:
          ros_distro: true
        image_versions: VOICE_ASSISTANT_TAG

      supervisor:
        dockerfile: docker/vision/supervisor/Dockerfile
        build_context: "."
        base:
          service: voice-assistant
        depends_on: [voice-assistant]
        tag:
          ros_distro: true
        image_versions: false
""",
    )
    manifest = gen_build_matrix.load_manifest(manifest_path)
    services = gen_build_matrix.services_for_pi(manifest, "test")

    # Волна k ждёт волну k-1 через needs: — supervisor не соберётся раньше,
    # чем voice-assistant допушит свежий образ (гонка 09.09.2026).
    assert gen_build_matrix.topo_layers(services) == [
        ["voice-base"],
        ["voice-assistant"],
        ["supervisor"],
    ]


# --- 3. цикл в depends_on → понятная ошибка, не RecursionError -----------


def test_dependency_cycle_raises_manifest_error(tmp_path):
    manifest_path = _write_manifest(
        tmp_path,
        """\
      a:
        dockerfile: docker/vision/a/Dockerfile
        build_context: "."
        base: null
        depends_on: [b]
        tag:
          ros_distro: true
        image_versions: false

      b:
        dockerfile: docker/vision/b/Dockerfile
        build_context: "."
        base: null
        depends_on: [a]
        tag:
          ros_distro: true
        image_versions: false
""",
    )
    with pytest.raises(gen_build_matrix.ManifestError, match="cycle"):
        gen_build_matrix.load_manifest(manifest_path)


def test_topo_layers_raises_on_cycle_directly():
    services = {
        "a": {"depends_on": ["b"]},
        "b": {"depends_on": ["a"]},
    }
    with pytest.raises(gen_build_matrix.ManifestError, match="cycle"):
        gen_build_matrix.topo_layers(services)


# --- 4. base.service без соответствующего depends_on ----------------------


def test_base_service_without_matching_depends_on_raises(tmp_path):
    manifest_path = _write_manifest(
        tmp_path,
        """\
      voice-base:
        dockerfile: docker/vision/voice_base/Dockerfile
        build_context: docker/vision/voice_base
        base:
          family: rtabmap
        tag:
          ros_distro: true
        image_versions: false

      voice-assistant:
        dockerfile: docker/vision/voice_assistant/Dockerfile
        build_context: "."
        base:
          service: voice-base
        depends_on: []
        tag:
          ros_distro: true
        image_versions: false
""",
    )
    with pytest.raises(gen_build_matrix.ManifestError) as exc_info:
        gen_build_matrix.load_manifest(manifest_path)
    message = str(exc_info.value)
    # Ошибка обязана называть оба поля и оба значения (план §4.3) — иначе
    # читателю придётся угадывать, что именно разошлось.
    assert "voice-assistant" in message
    assert "base.service" in message
    assert "voice-base" in message
    assert "depends_on" in message


# --- 5. невалидный идентификатор image_versions ---------------------------


def test_invalid_image_versions_identifier_raises(tmp_path):
    manifest_path = _write_manifest(
        tmp_path,
        """\
      broken:
        dockerfile: docker/vision/broken/Dockerfile
        build_context: "."
        base: null
        tag:
          ros_distro: true
        image_versions: "OAK D TAG"
""",
    )
    with pytest.raises(gen_build_matrix.ManifestError, match="image_versions"):
        gen_build_matrix.load_manifest(manifest_path)


# --- image_versions_map ----------------------------------------------------


def test_image_versions_map_skips_false():
    services = {
        "oak-d": {"image_versions": "OAK_D_TAG"},
        "supercollider": {"image_versions": False},
    }
    assert gen_build_matrix.image_versions_map(services) == {"OAK_D_TAG": "oak-d"}


# --- sources: пути, которые деплой сверяет с чекаутом (#5286) --------------


def _service_with_sources(sources_line: str, image_versions: str = "NAV2_TAG") -> str:
    return f"""\
      nav2:
        dockerfile: docker/main/nav2/Dockerfile
        build_context: docker/main/nav2
        base: null
        tag:
          ros_distro: true
        image_versions: {image_versions}
        {sources_line}
"""


def test_services_with_sources_lists_pi_service_variable_and_paths(tmp_path):
    manifest_path = _write_manifest(
        tmp_path,
        _service_with_sources("sources: [docker/main/nav2, docker/main/bt/nodes.cpp]")
        + """\
      plain:
        dockerfile: docker/main/plain/Dockerfile
        build_context: "."
        base: null
        tag:
          ros_distro: true
        image_versions: PLAIN_TAG
""",
        pi="main",
    )
    manifest = gen_build_matrix.load_manifest(manifest_path)

    assert gen_build_matrix.services_with_sources(manifest) == [
        ("main", "nav2", "NAV2_TAG", ["docker/main/nav2", "docker/main/bt/nodes.cpp"])
    ]


@pytest.mark.parametrize(
    "sources_line",
    [
        "sources: []",
        "sources: docker/main/nav2",
        "sources: [docker/main/nav2, 5]",
        'sources: [""]',
        "sources: [/docker/main/nav2]",
        "sources: [docker/main/nav2/]",
        "sources: [docker/main/../main/nav2]",
        "sources: [./docker/main/nav2]",
        "sources: [docker//main]",
        "sources: ['docker\\main\\nav2']",
        "sources: [' docker/main/nav2']",
        "sources: [docker/main/nav2, docker/main/nav2]",
    ],
)
def test_malformed_sources_are_rejected(tmp_path, sources_line):
    """Путь, который git не найдёт, выключил бы сверку молча — манифест не грузится."""
    manifest_path = _write_manifest(tmp_path, _service_with_sources(sources_line))
    with pytest.raises(gen_build_matrix.ManifestError, match="sources"):
        gen_build_matrix.load_manifest(manifest_path)


def test_sources_without_image_versions_are_rejected(tmp_path):
    """Коммит образа берётся из пина .image-versions.*: без пина сверять не с чем."""
    manifest_path = _write_manifest(
        tmp_path,
        _service_with_sources("sources: [docker/main/nav2]", image_versions="false"),
    )
    with pytest.raises(gen_build_matrix.ManifestError, match="image_versions: false"):
        gen_build_matrix.load_manifest(manifest_path)


# --- 6. smoke-тест на реальном манифесте -----------------------------------


@pytest.mark.skipif(
    not REAL_MANIFEST.exists(), reason="docker/build-manifest.yaml ещё не создан"
)
def test_real_manifest_parses_and_splits_into_waves():
    manifest = gen_build_matrix.load_manifest(REAL_MANIFEST)
    vision = gen_build_matrix.services_for_pi(manifest, "vision")
    sound = gen_build_matrix.services_for_pi(manifest, "sound")
    main = gen_build_matrix.services_for_pi(manifest, "main")

    # ADR-0159: голосовой стек и supervisor (наследует voice-assistant)
    # собираются для Sound Pi — вся цепочка FROM живёт в одном Pi.
    # + telegram-bot и quest (ADR-0159 PR-7, В9): своя база ros2-zenoh, в цепочку FROM не входят.
    assert sorted(sound) == [
        "quest", "supercollider", "supervisor", "telegram-bot", "voice-assistant", "voice-base",
    ]
    assert len(vision) == 4, f"expected 4 Vision Pi services, got {sorted(vision)}"
    assert len(main) == 8, f"expected 8 Main Pi services, got {sorted(main)}"

    assert gen_build_matrix.topo_layers(sound) == [
        ["quest", "supercollider", "telegram-bot", "voice-base"],
        ["voice-assistant"],
        ["supervisor"],
    ]
    # У Vision и Main графы плоские — одна волна.
    assert len(gen_build_matrix.topo_layers(vision)) == 1
    assert len(gen_build_matrix.topo_layers(main)) == 1
    assert gen_build_matrix.max_wave_count(manifest) == 3


# --- зависимость между Pi запрещена (ADR-0159 PR-3) ------------------------
#
# "L: Build All Services" собирает Pi параллельно: ребро в чужой Pi означало
# бы сборку FROM старого образа. load_manifest отказывает сразу.


_CROSS_PI_MANIFEST = """\
version: 1
pis:
  vision:
    services:
      child:
        dockerfile: docker/vision/child/Dockerfile
        build_context: "."
        base:
          service: parent
        depends_on: [parent]
        tag:
          ros_distro: true
        image_versions: false
  sound:
    services:
      parent:
        dockerfile: docker/sound/parent/Dockerfile
        build_context: "."
        base:
          family: ros2-zenoh
        tag:
          ros_distro: true
        image_versions: false
"""


def test_dependency_on_service_of_another_pi_is_rejected(tmp_path):
    p = tmp_path / "m.yaml"
    p.write_text(_CROSS_PI_MANIFEST, encoding="utf-8")
    with pytest.raises(gen_build_matrix.ManifestError, match="pis.vision"):
        gen_build_matrix.load_manifest(p)


def test_same_service_name_in_two_pis_is_rejected(tmp_path):
    p = tmp_path / "m.yaml"
    p.write_text(
        _CROSS_PI_MANIFEST.replace("[parent]", "[]")
        .replace("service: parent", "family: ros2-zenoh")
        .replace("      parent:", "      child:"),
        encoding="utf-8",
    )
    with pytest.raises(gen_build_matrix.ManifestError, match="уже занято"):
        gen_build_matrix.load_manifest(p)


# --- CLI smoke --------------------------------------------------------------


def test_cli_mode_tags_prints_json(tmp_path, capsys):
    manifest_path = _write_manifest(
        tmp_path,
        """\
      oak-d:
        dockerfile: docker/vision/oak-d/Dockerfile
        build_context: docker/vision
        base:
          family: depthai
        tag:
          ros_distro: true
        image_versions: OAK_D_TAG
""",
        pi="vision",
    )
    # --pi ограничен choices=["vision", "sound", "main"] (план §4.2 — CLI работает
    # только над реальными Pi), поэтому синтетический манифест здесь тоже
    # использует ключ "vision", а не произвольное имя "test".
    rc = gen_build_matrix.main(
        ["--manifest", str(manifest_path), "--pi", "vision", "--mode", "tags"]
    )
    assert rc == 0
    out = json.loads(capsys.readouterr().out)
    assert out == {"OAK_D_TAG": "oak-d"}


def test_cli_unknown_manifest_error_exits_nonzero(tmp_path, capsys):
    manifest_path = _write_manifest(
        tmp_path,
        """\
      broken:
        dockerfile: docker/vision/broken/Dockerfile
        build_context: "."
        base: null
        tag:
          ros_distro: true
        image_versions: "not a tag"
""",
        pi="vision",
    )
    rc = gen_build_matrix.main(
        ["--manifest", str(manifest_path), "--pi", "vision", "--mode", "waves"]
    )
    assert rc == 1
    assert "image_versions" in capsys.readouterr().err


# =========================================================================
# Phase 2/3 (план §5): разрешение манифеста в параметры сборки.
#
# Эти тесты закрывают то, что до Phase 2 проверялось сверкой с текстом
# workflow: формулу тега, состав build-args, спецификацию source-hash.
# После Phase 2 в workflow этих строк больше нет — они рождаются здесь,
# значит и проверять их надо здесь.
# =========================================================================


def _real(pi: str, docker_tag: str = "dev"):
    manifest = gen_build_matrix.load_manifest(REAL_MANIFEST)
    services = gen_build_matrix.services_for_pi(manifest, pi)
    ctx = gen_build_matrix.build_context(manifest, docker_tag=docker_tag)
    return services, ctx


# --- волны реального манифеста -------------------------------------------


def test_waves_resolve_build_params_in_topological_order():
    """wave_entries — те же элементы matrix_entry, разложенные по волнам."""
    services, ctx = _real("sound")
    waves = gen_build_matrix.wave_entries(services, ctx)
    assert [[e["name"] for e in w] for w in waves] == gen_build_matrix.topo_layers(services)
    assert waves[1][0] == gen_build_matrix.matrix_entry("voice-assistant", services, ctx)


# --- формула тега ----------------------------------------------------------


def test_tag_formula_includes_ros_distro_by_default():
    services, ctx = _real("vision")
    entry = gen_build_matrix.matrix_entry("oak-d", services, ctx)
    assert entry["tags"].splitlines() == [
        "ghcr.io/krikz/rob_box:oak-d-lyrical-dev",
        "localhost:5000/krikz/rob_box:oak-d-lyrical-dev",
    ]


def test_tag_formula_omits_ros_distro_for_supercollider():
    """Единственный сервис с tag.ros_distro: false ("tag naming is
    inconsistent"). Манифест фиксирует факт, генератор его воспроизводит.
    """
    services, ctx = _real("sound")
    entry = gen_build_matrix.matrix_entry("supercollider", services, ctx)
    assert entry["tags"].splitlines() == [
        "ghcr.io/krikz/rob_box:supercollider-dev",
        "localhost:5000/krikz/rob_box:supercollider-dev",
    ]
    assert "lyrical" not in entry["tags"]


# --- build-args ------------------------------------------------------------


def test_base_family_resolves_to_base_registry():
    services, ctx = _real("main")
    entry = gen_build_matrix.matrix_entry("lslidar", services, ctx)
    assert (
        "BASE_IMAGE=localhost:5000/krikz/rob_box_base:pcl-lyrical"
        in entry["build_args"].splitlines()
    )


def test_base_service_resolves_to_local_prefix_tag_of_that_service():
    """supervisor наследует ОБРАЗ voice-assistant из локального реестра —
    именно поэтому у него есть и base.service, и depends_on (план §2.3).
    """
    services, ctx = _real("sound")
    entry = gen_build_matrix.matrix_entry("supervisor", services, ctx)
    assert (
        "BASE_IMAGE=localhost:5000/krikz/rob_box:voice-assistant-lyrical-dev"
        in entry["build_args"].splitlines()
    )
    assert entry["depends_on"] == "voice-assistant"


def test_service_without_base_gets_no_base_image_arg():
    services, ctx = _real("sound")
    # voice-resources тут был вторым примером сервиса без base; узел удалён
    # вместе с образом (сэмплы едут Ресурсным паком на хост).
    for name in ("supercollider",):
        entry = gen_build_matrix.matrix_entry(name, services, ctx)
        assert entry["build_args"] == "APT_PROXY=http://host.docker.internal:3142", (
            f"{name}: ожидался только APT_PROXY, получено {entry['build_args']!r}"
        )


def test_extra_build_args_are_appended():
    services, ctx = _real("vision")
    entry = gen_build_matrix.matrix_entry("vision-hailo", services, ctx)
    assert "HAILO_INSTALL_BINDING=whl" in entry["build_args"].splitlines()
    assert entry["pre_build"] == "fetch_hailort_wheel"


def test_submodule_sha_is_passed_through():
    services, ctx = _real("main")
    assert (
        gen_build_matrix.matrix_entry("ros2-control", services, ctx)["submodule_sha"]
        == "src/vesc_nexus"
    )
    services, ctx = _real("vision")
    assert (
        gen_build_matrix.matrix_entry("led-matrix", services, ctx)["submodule_sha"]
        == "src/ros2leds"
    )


# --- source_hash spec ------------------------------------------------------


def test_source_hash_spec_converts_extensions_to_find_patterns():
    """Расширение ".py" превращается в шаблон "*.py", а имена файлов
    ("package.xml", "CMakeLists.txt") остаются литералами — ровно так, как
    было написано руками в find-выражениях прежних job'ов.
    """
    services, ctx = _real("main")
    entry = gen_build_matrix.matrix_entry("robot-state-publisher", services, ctx)
    assert entry["source_hash_arg"] == "URDF_FILES_HASH"  # НЕ SOURCE_HASH, см. §2.4
    assert entry["source_hash_spec"] == (
        "src/rob_box_description\t*.xacro *.urdf package.xml CMakeLists.txt"
    )


def test_source_hash_spec_keeps_group_order_for_multi_group_services():
    services, ctx = _real("sound")  # quest — Sound Pi с ADR-0159 PR-7
    entry = gen_build_matrix.matrix_entry("quest", services, ctx)
    assert entry["source_hash_spec"].splitlines() == [
        "src/rob_box_quest/rob_box_quest\t*.py",
        "src/rob_box_quest/webxr_client\t*.ts *.js *.mjs *.json *.jsonl *.html *.css *.svg *.glb *.hdr *.wasm",
        # ядра нет (#4932): в образе оно — пакет пина, не копия src/rob_box_core
        "src/rob_box_supervisor/rob_box_supervisor\t*.py",  # #5559: кодек /avatar/state
        "src/rob_box_nav_common/rob_box_nav_common\t*.py",  # «СТОП» мостика: motion_halt
        # #6302: отпечаток входов образа площадки — всё, что Dockerfile копирует, сам Dockerfile, msgs и база
        "src/rob_box_quest/package.xml src/rob_box_quest/setup.py src/rob_box_quest/setup.cfg "
        "src/rob_box_quest/resource src/rob_box_supervisor/package.xml src/rob_box_supervisor/setup.py "
        "src/rob_box_supervisor/setup.cfg src/rob_box_supervisor/resource src/rob_box_nav_common/package.xml "
        "src/rob_box_nav_common/setup.py src/rob_box_nav_common/setup.cfg src/rob_box_nav_common/resource "
        "docker/site/quest/Dockerfile docker/site/quest/Caddyfile docker/site/quest/scripts/start_quest.sh\t*",
        "docker/msgs/Dockerfile src/rob_box_dialog_msgs src/rob_box_perception_msgs src/rob_box_supervisor_msgs\t*",
        "docker/base/Dockerfile.ros2-zenoh docker/base/rmw_zenoh/default-configs.sha256\t*",
    ]


def test_services_without_source_hash_get_empty_spec():
    services, ctx = _real("vision")
    entry = gen_build_matrix.matrix_entry("oak-d", services, ctx)
    assert entry["source_hash_arg"] == ""
    assert entry["source_hash_spec"] == ""


def test_every_matrix_entry_has_the_same_keys():
    """Шаблон job'а один на все сервисы, поэтому набор ключей обязан
    совпадать — иначе `matrix.<key>` у части сервисов молча даст пустоту.
    """
    for pi in ("vision", "sound", "main"):
        services, ctx = _real(pi)
        entries = [e for w in gen_build_matrix.wave_entries(services, ctx) for e in w]
        keys = {frozenset(e) for e in entries}
        assert len(keys) == 1, f"{pi}: элементы matrix с разным набором ключей: {keys}"


# --- CLI Phase 2/3 ---------------------------------------------------------


def test_cli_waves_requires_docker_tag(capsys):
    rc = gen_build_matrix.main(
        ["--manifest", str(REAL_MANIFEST), "--pi", "vision", "--mode", "waves"]
    )
    assert rc == 1
    assert "--docker-tag" in capsys.readouterr().err


def test_cli_waves_emits_single_line_json(capsys):
    rc = gen_build_matrix.main(
        [
            "--manifest", str(REAL_MANIFEST),
            "--pi", "sound",
            "--mode", "waves",
            "--docker-tag", "test",
        ]
    )
    assert rc == 0
    out = capsys.readouterr().out.strip()
    # В $GITHUB_OUTPUT однострочная форма `key=value` не переживёт перевод
    # строки — JSON обязан быть в одну строку.
    assert "\n" not in out
    waves = json.loads(out)
    manifest = gen_build_matrix.load_manifest(REAL_MANIFEST)
    services = gen_build_matrix.for_platform(manifest, gen_build_matrix.services_for_pi(manifest, "sound"), None)
    assert "quest" not in services  # образ площадки (site_only, #5848): сборка робота его не собирает
    assert [[e["name"] for e in w] for w in waves] == gen_build_matrix.topo_layers(services)


def test_cli_old_matrix_and_chained_modes_are_gone(capsys):
    """Режимы named-job'ов удалены вместе с per-Pi workflow (ADR-0159 PR-3)."""
    for mode in ("matrix", "chained"):
        with pytest.raises(SystemExit):
            gen_build_matrix.main(
                ["--manifest", str(REAL_MANIFEST), "--pi", "sound", "--mode", mode,
                 "--docker-tag", "dev"]
            )
    capsys.readouterr()


def test_cli_tags_shell_format_prints_var_and_tag(capsys):
    rc = gen_build_matrix.main(
        [
            "--manifest", str(REAL_MANIFEST),
            "--pi", "main",
            "--mode", "tags",
            "--format", "shell",
            "--docker-tag", "dev",
        ]
    )
    assert rc == 0
    lines = capsys.readouterr().out.strip().splitlines()
    assert "NAV2_TAG nav2-lyrical-dev" in lines
    # Все 8 сервисов Main Pi, включая teleop (TELEOP_TAG, как NAV2_TAG).
    assert "TELEOP_TAG teleop-lyrical-dev" in lines
    assert len(lines) == 8
    # phantom-поле MICRO_ROS_AGENT_TAG не принадлежит ни одному сервису —
    # генератор его не печатает, значит Phase 3 перестаёт его обновлять.
    assert not any(line.startswith("MICRO_ROS_AGENT_TAG") for line in lines)


def test_sound_tags_skip_the_site_only_quest(capsys):
    """quest — образ площадки (site_only, #5848): сборка робота его не собирает и QUEST_TAG не пишет.
    Остальные сервисы Sound получают SHA-теги, как раньше.
    """
    rc = gen_build_matrix.main(
        [
            "--manifest", str(REAL_MANIFEST),
            "--pi", "sound",
            "--mode", "tags",
            "--format", "shell",
            "--docker-tag", "dev",
        ]
    )
    assert rc == 0
    lines = capsys.readouterr().out.strip().splitlines()
    assert not any(line.startswith("QUEST_TAG") for line in lines)
    assert "VOICE_ASSISTANT_TAG voice-assistant-lyrical-dev" in lines


def test_cli_services_shell_format(capsys):
    rc = gen_build_matrix.main(
        [
            "--manifest", str(REAL_MANIFEST),
            "--pi", "vision",
            "--mode", "services",
            "--format", "shell",
        ]
    )
    assert rc == 0
    manifest = gen_build_matrix.load_manifest(REAL_MANIFEST)
    assert capsys.readouterr().out.split() == sorted(
        gen_build_matrix.services_for_pi(manifest, "vision")
    )


# --- общий образ ROS-сообщений (msgs_image) ---------------------------------


def _msgs_repo(tmp_path: Path) -> tuple[dict, Path]:
    """Мини-репо: манифест с msgs_image, Dockerfile и один пакет сообщений."""
    (tmp_path / "docker" / "msgs").mkdir(parents=True)
    (tmp_path / "docker" / "msgs" / "Dockerfile").write_text("FROM scratch\n")
    msg_dir = tmp_path / "src" / "demo_msgs" / "msg"
    msg_dir.mkdir(parents=True)
    (msg_dir / "Ping.msg").write_text("string text\n")
    (tmp_path / "src" / "demo_msgs" / "package.xml").write_text("<package/>\n")
    manifest = {
        "defaults": {
            "registry": {"ghcr": "ghcr.io/x/r", "local": "localhost:5000/x/r"},
            "base_registry": "localhost:5000/x/r_base",
            "ros_distro": "lyrical",
            "apt_proxy": "http://proxy:3142",
        },
        "msgs_image": {
            "dockerfile": "docker/msgs/Dockerfile",
            "base": {"family": "ros2-zenoh"},
            "packages": ["demo_msgs"],
        },
        "pis": {},
    }
    return manifest, tmp_path


def _ref(manifest: dict, root: Path) -> str:
    return gen_build_matrix.msgs_image_ref(
        manifest, local_prefix="localhost:5000/x/r", ros_distro="lyrical", repo_root=root
    )


def test_msgs_tag_is_stable_and_follows_msg_content(tmp_path):
    manifest, root = _msgs_repo(tmp_path)
    first = _ref(manifest, root)
    assert first.startswith("localhost:5000/x/r:msgs-lyrical-")
    assert _ref(manifest, root) == first, "тег обязан быть детерминирован"

    (root / "src" / "demo_msgs" / "msg" / "Ping.msg").write_text("string text\nint32 n\n")
    assert _ref(manifest, root) != first, "правка .msg обязана давать новый тег"


def test_msgs_tag_ignores_crlf(tmp_path):
    """Чекаут на Windows (CRLF) и в CI (LF) обязаны давать один тег."""
    manifest, root = _msgs_repo(tmp_path)
    lf = _ref(manifest, root)
    (root / "src" / "demo_msgs" / "msg" / "Ping.msg").write_bytes(b"string text\r\n")
    assert _ref(manifest, root) == lf


def test_msgs_tag_follows_dockerfile_and_base(tmp_path):
    manifest, root = _msgs_repo(tmp_path)
    first = _ref(manifest, root)
    (root / "docker" / "msgs" / "Dockerfile").write_text("FROM scratch\nLABEL a=b\n")
    second = _ref(manifest, root)
    assert second != first
    manifest["msgs_image"]["base"]["family"] = "rtabmap"
    assert _ref(manifest, root) != second


def test_msgs_image_flag_without_section_is_rejected(tmp_path):
    manifest_path = _write_manifest(
        tmp_path,
        """\
      needs-msgs:
        dockerfile: docker/x/Dockerfile
        build_context: "."
        base: null
        msgs_image: true
        image_versions: false
""",
    )
    with pytest.raises(gen_build_matrix.ManifestError, match="msgs_image"):
        gen_build_matrix.load_manifest(manifest_path)


def test_services_with_msgs_image_get_the_build_arg_others_do_not():
    manifest = gen_build_matrix.load_manifest(REAL_MANIFEST)
    ctx = gen_build_matrix.build_context(manifest, docker_tag="dev")
    assert ctx.msgs_image.startswith("localhost:5000/krikz/rob_box:msgs-lyrical-")
    for pi in manifest["pis"]:
        services = gen_build_matrix.services_for_pi(manifest, pi)
        for name, svc in services.items():
            args = gen_build_matrix.matrix_entry(name, services, ctx)["build_args"]
            has_arg = f"MSGS_IMAGE={ctx.msgs_image}" in args.splitlines()
            assert has_arg == bool(svc.get("msgs_image")), (pi, name, args)
            # Тот же тег — в matrix.msgs_image: по нему шаг Wait for msgs image
            # ждёт образ в registry; у остальных пусто, и они не ждут.
            waits = gen_build_matrix.matrix_entry(name, services, ctx)["msgs_image"]
            assert waits == (ctx.msgs_image if svc.get("msgs_image") else ""), name


def test_msgs_consumers_copy_from_the_msgs_stage():
    """msgs_image: true в манифесте ⇔ Dockerfile берёт /ws/install из stage
    `msgs` — иначе build-arg уйдёт в пустоту, а пакеты соберутся заново (или
    не найдутся вовсе)."""
    manifest = gen_build_matrix.load_manifest(REAL_MANIFEST)
    for pi in manifest["pis"]:
        for name, svc in gen_build_matrix.services_for_pi(manifest, pi).items():
            text = (REPO_ROOT / svc["dockerfile"]).read_text(encoding="utf-8")
            uses = "FROM ${MSGS_IMAGE} AS msgs" in text and "COPY --from=msgs" in text
            assert uses == bool(svc.get("msgs_image")), (pi, name)


def test_msgs_dockerfile_builds_exactly_the_manifest_packages():
    manifest = gen_build_matrix.load_manifest(REAL_MANIFEST)
    section = manifest["msgs_image"]
    text = (REPO_ROOT / section["dockerfile"]).read_text(encoding="utf-8")
    copied = {
        line.split()[1].removeprefix("src/")
        for line in text.splitlines()
        if line.startswith("COPY src/")
    }
    selected_line = next(
        line for line in text.splitlines() if line.strip().startswith("--packages-select")
    )
    selected = set(selected_line.split()[1:]) - {"\\"}
    assert copied == set(section["packages"]) == selected, (copied, selected)


def test_cli_msgs_mode_prints_build_entry(capsys):
    assert gen_build_matrix.main(["--manifest", str(REAL_MANIFEST), "--mode", "msgs"]) == 0
    entry = json.loads(capsys.readouterr().out)
    assert entry["name"] == "msgs"
    assert entry["tags"] == entry["image"]
    assert entry["dockerfile"] == "docker/msgs/Dockerfile"
    assert "BASE_IMAGE=localhost:5000/krikz/rob_box_base:ros2-zenoh-lyrical" in (
        entry["build_args"].splitlines()
    )


# --- #5511: зависимые сервисы и сборка части Pi ---------------------------------
#
# Одиночная сборка базы без зависимых оставляла их на старой базе: 11–12.12.2026
# `voice-assistant` собирали десять раз подряд, а `supervisor` (FROM
# voice-assistant) оставался прежним.

_CHAIN_YAML = """\
      voice-base:
        dockerfile: docker/sound/voice_base/Dockerfile
        build_context: docker/sound/voice_base
        base:
          family: rtabmap
        image_versions: false

      voice-assistant:
        dockerfile: docker/sound/voice_assistant/Dockerfile
        build_context: "."
        base:
          service: voice-base
        depends_on: [voice-base]
        image_versions: VOICE_ASSISTANT_TAG

      supervisor:
        dockerfile: docker/sound/supervisor/Dockerfile
        build_context: "."
        base:
          service: voice-assistant
        depends_on: [voice-assistant]
        image_versions: SUPERVISOR_TAG

      supercollider:
        dockerfile: docker/sound/supercollider/Dockerfile
        build_context: docker/sound/supercollider
        base: null
        image_versions: false
"""


def _chain_services(tmp_path: Path) -> dict:
    manifest = gen_build_matrix.load_manifest(_write_manifest(tmp_path, _CHAIN_YAML))
    return gen_build_matrix.services_for_pi(manifest, "test")


def test_dependents_follow_the_chain_in_build_order(tmp_path):
    services = _chain_services(tmp_path)

    assert gen_build_matrix.dependents_of(services, "voice-base") == ["voice-assistant", "supervisor"]
    assert gen_build_matrix.dependents_of(services, "voice-assistant") == ["supervisor"]
    assert gen_build_matrix.dependents_of(services, "supervisor") == []
    assert gen_build_matrix.dependents_of(services, "supercollider") == []


def test_dependents_of_unknown_service_is_an_error(tmp_path):
    with pytest.raises(gen_build_matrix.ManifestError, match="unknown service 'nope'"):
        gen_build_matrix.dependents_of(_chain_services(tmp_path), "nope")


def test_subset_keeps_the_order_and_drops_empty_waves(tmp_path):
    """В полной сборке `voice-assistant` - волна 1, `supervisor` - волна 2. В частичной волн две, с нулевой."""
    services = _chain_services(tmp_path)

    assert gen_build_matrix.subset_layers(services, ["supervisor", "voice-assistant"]) == [
        ["voice-assistant"],
        ["supervisor"],
    ]
    assert gen_build_matrix.subset_layers(services, ["supervisor", "supercollider"]) == [
        ["supercollider", "supervisor"]
    ]


@pytest.mark.parametrize(
    ("only", "left_behind"),
    [
        (["voice-assistant"], "supervisor"),
        (["voice-base"], "voice-assistant"),
        (["voice-base", "supervisor"], "voice-assistant"),
    ],
)
def test_subset_without_a_dependent_is_refused(tmp_path, only, left_behind):
    """Собрать базу и не собрать того, кто строится поверх неё, нельзя: это и есть #5511."""
    with pytest.raises(gen_build_matrix.ManifestError, match=left_behind):
        gen_build_matrix.subset_layers(_chain_services(tmp_path), only)


def test_subset_with_an_unknown_name_is_refused(tmp_path):
    with pytest.raises(gen_build_matrix.ManifestError, match="unknown services"):
        gen_build_matrix.subset_layers(_chain_services(tmp_path), ["supervisor", "nope"])


def test_partial_build_gives_a_service_the_same_parameters_as_the_full_one():
    """`supervisor` в частичной сборке берёт базу по `base.service`, хотя `voice-base` в список не входит."""
    manifest = gen_build_matrix.load_manifest(REAL_MANIFEST)
    services = gen_build_matrix.services_for_pi(manifest, "sound")
    ctx = gen_build_matrix.build_context(manifest, docker_tag="dev")

    full = {entry["name"]: entry for wave in gen_build_matrix.wave_entries(services, ctx) for entry in wave}
    partial = gen_build_matrix.wave_entries(services, ctx, ["voice-assistant", "supervisor"])

    assert [[entry["name"] for entry in wave] for wave in partial] == [["voice-assistant"], ["supervisor"]]
    assert partial[0][0] == full["voice-assistant"]
    assert partial[1][0] == full["supervisor"]
    assert "BASE_IMAGE=localhost:5000/krikz/rob_box:voice-assistant-lyrical-dev" in partial[1][0]["build_args"]


def test_real_manifest_dependents():
    """Сегодня зависимые есть только на Sound Pi. Новое ребро `depends_on` попадёт под правило само."""
    manifest = gen_build_matrix.load_manifest(REAL_MANIFEST)
    sound = gen_build_matrix.services_for_pi(manifest, "sound")

    assert gen_build_matrix.dependents_of(sound, "voice-assistant") == ["supervisor"]
    assert gen_build_matrix.dependents_of(sound, "voice-base") == ["voice-assistant", "supervisor"]
    for pi in ("main", "vision"):
        services = gen_build_matrix.services_for_pi(manifest, pi)
        assert all(gen_build_matrix.dependents_of(services, name) == [] for name in services)


def _cli(capsys, *arguments: str) -> tuple[int, str, str]:
    rc = gen_build_matrix.main(["--manifest", str(REAL_MANIFEST), *arguments])
    captured = capsys.readouterr()
    return rc, captured.out.strip(), captured.err


def test_cli_dependents(capsys):
    shell = ("--pi", "sound", "--mode", "dependents", "--service", "voice-assistant", "--format", "shell")
    assert _cli(capsys, *shell) == (0, "supervisor", "")
    assert _cli(capsys, "--pi", "sound", "--mode", "dependents", "--service", "voice-base") == (
        0,
        '["voice-assistant", "supervisor"]',
        "",
    )
    # Сервис без зависимых: пустая строка, код 0 - workflow идёт прежним путём.
    assert _cli(capsys, "--pi", "main", "--mode", "dependents", "--service", "nav2", "--format", "shell") == (0, "", "")


def test_cli_dependents_needs_a_known_service(capsys):
    rc, _out, err = _cli(capsys, "--pi", "sound", "--mode", "dependents")
    assert rc == 1 and "--service" in err
    rc, _out, err = _cli(capsys, "--pi", "sound", "--mode", "dependents", "--service", "nav2")
    assert rc == 1 and "unknown service 'nav2'" in err


@pytest.mark.parametrize(
    "only", ["voice-assistant supervisor", "supervisor,voice-assistant", " supervisor , voice-assistant "]
)
def test_cli_only_limits_waves_tags_and_services(capsys, only):
    rc, out, _err = _cli(capsys, "--pi", "sound", "--mode", "waves", "--docker-tag", "dev", "--only", only)
    assert rc == 0
    assert [[entry["name"] for entry in wave] for wave in json.loads(out)] == [["voice-assistant"], ["supervisor"]]

    rc, out, _err = _cli(
        capsys, "--pi", "sound", "--mode", "tags", "--format", "shell", "--docker-tag", "dev", "--only", only
    )
    assert rc == 0
    assert out.splitlines() == [
        "SUPERVISOR_TAG supervisor-lyrical-dev",
        "VOICE_ASSISTANT_TAG voice-assistant-lyrical-dev",
    ]

    rc, out, _err = _cli(capsys, "--pi", "sound", "--mode", "services", "--format", "shell", "--only", only)
    assert (rc, out) == (0, "supervisor voice-assistant")

    rc, out, _err = _cli(capsys, "--pi", "sound", "--mode", "tags", "--only", only)
    assert json.loads(out) == {"SUPERVISOR_TAG": "supervisor", "VOICE_ASSISTANT_TAG": "voice-assistant"}


@pytest.mark.parametrize("mode", ["waves", "tags", "services"])
def test_cli_only_without_a_dependent_fails_in_every_mode(capsys, mode):
    """Список без зависимого отклоняют все три режима: теги не запишутся для сборки, которую волны отклонили."""
    arguments = ["--pi", "sound", "--mode", mode, "--docker-tag", "dev", "--only", "voice-assistant"]
    if mode != "waves":
        arguments += ["--format", "shell"]
    rc, out, err = _cli(capsys, *arguments)
    assert rc == 1 and out == ""
    assert "supervisor" in err and "старой базе" in err


def test_cli_empty_only_means_the_whole_pi(capsys):
    _rc, with_empty, _err = _cli(capsys, "--pi", "sound", "--mode", "waves", "--docker-tag", "dev", "--only", "")
    _rc, without, _err = _cli(capsys, "--pi", "sound", "--mode", "waves", "--docker-tag", "dev")
    assert with_empty == without


# --- #5573: платформа сборки и хвост тегов ------------------------------------
#
# Образ `quest` нужен площадке под linux/amd64. Теги платформу не знали: та же
# цель под amd64 легла бы в реестр под имя образа робота и перезаписала его.

_AMD64 = "linux/amd64"
_PIS = ("main", "sound", "vision")


def _real_manifest():
    return gen_build_matrix.load_manifest(REAL_MANIFEST)


def _all_image_refs(manifest, platform):
    """Все теги, которые сборка баз, образа сообщений и сервисов трёх Pi кладёт в реестры."""
    ctx = gen_build_matrix.build_context(manifest, docker_tag="dev", platform=platform)
    refs = [ctx.msgs_image]
    for entries in gen_build_matrix.base_image_entries(manifest, platform=platform).values():
        refs += entries[0]["tags"].splitlines()
    for pi in _PIS:
        services = gen_build_matrix.services_for_pi(manifest, pi)
        for name in services:
            refs += gen_build_matrix.matrix_entry(name, services, ctx)["tags"].splitlines()
    return refs


def test_robot_platform_leaves_every_tag_as_it_was():
    """Платформа не задана или равна defaults.platform — параметры сборки те же, байт в байт."""
    manifest = _real_manifest()
    robot = manifest["defaults"]["platform"]
    assert gen_build_matrix.arch_suffix(manifest, None) == ""
    assert gen_build_matrix.arch_suffix(manifest, robot) == ""

    plain = gen_build_matrix.build_context(manifest, docker_tag="dev")
    named = gen_build_matrix.build_context(manifest, docker_tag="dev", platform=robot)
    assert plain == named and plain.arch_suffix == ""
    assert gen_build_matrix.base_image_entries(manifest) == gen_build_matrix.base_image_entries(
        manifest, platform=robot
    )
    for pi in _PIS:
        services = gen_build_matrix.services_for_pi(manifest, pi)
        assert gen_build_matrix.wave_entries(services, plain) == gen_build_matrix.wave_entries(services, named)
    assert not [ref for ref in _all_image_refs(manifest, None) if ref.endswith("-arm64")]


def test_other_platform_marks_quest_its_base_and_the_msgs_image():
    manifest = _real_manifest()
    distro = manifest["defaults"]["ros_distro"]
    base_registry = manifest["defaults"]["base_registry"]
    ctx = gen_build_matrix.build_context(manifest, docker_tag="dev-abc1234", platform=_AMD64)
    services = gen_build_matrix.services_for_pi(manifest, "sound")

    entry = gen_build_matrix.matrix_entry("quest", services, ctx)
    tags = entry["tags"].splitlines()
    assert len(tags) == 2 and all(tag.endswith(f":quest-{distro}-dev-abc1234-amd64") for tag in tags)
    build_args = dict(line.split("=", 1) for line in entry["build_args"].splitlines())
    assert build_args["BASE_IMAGE"] == f"{base_registry}:ros2-zenoh-{distro}-amd64"
    assert build_args["MSGS_IMAGE"] == ctx.msgs_image == entry["msgs_image"]
    assert ctx.msgs_image.endswith("-amd64")

    msgs = gen_build_matrix.msgs_image_entry(manifest, ctx)
    assert msgs["tags"] == msgs["image"] == ctx.msgs_image
    assert f"BASE_IMAGE={base_registry}:ros2-zenoh-{distro}-amd64" in msgs["build_args"].splitlines()

    bases = gen_build_matrix.base_image_entries(manifest, platform=_AMD64)
    assert f"{base_registry}:ros2-zenoh-{distro}-amd64" in bases["ros2-zenoh"][0]["tags"].splitlines()
    assert bases["pcl"][0]["build_args"].splitlines()[0] == (
        f"BASE_IMAGE={base_registry}:ros2-zenoh-{distro}-latest-amd64"
    )


def test_no_tag_of_another_platform_is_a_robot_tag():
    """Ни один тег сборки под другую платформу не совпадает с тегом робота: образ робота не перезаписать."""
    manifest = _real_manifest()
    robot = _all_image_refs(manifest, None)
    site = _all_image_refs(manifest, _AMD64)

    assert len(robot) == len(site) > 20
    assert not set(robot) & set(site)
    assert all(ref.endswith("-amd64") for ref in site)


def test_service_built_on_another_service_takes_its_platform_tag():
    """`base.service`: supervisor под amd64 строится FROM voice-assistant под amd64, а не FROM образа робота."""
    manifest = _real_manifest()
    ctx = gen_build_matrix.build_context(manifest, docker_tag="dev", platform=_AMD64)
    checked = 0
    for pi in _PIS:
        services = gen_build_matrix.services_for_pi(manifest, pi)
        for name, svc in services.items():
            parent = (svc.get("base") or {}).get("service")
            if not parent:
                continue
            build_args = gen_build_matrix.matrix_entry(name, services, ctx)["build_args"].splitlines()
            parent_tag = gen_build_matrix.matrix_entry(parent, services, ctx)["tags"].splitlines()[1]
            assert f"BASE_IMAGE={parent_tag}" in build_args and parent_tag.endswith("-amd64")
            checked += 1
    assert checked >= 2


def test_msgs_tag_differs_between_platforms_by_hash_and_by_suffix(tmp_path):
    """Хэш образа сообщений считается по ссылке на базу своей платформы: совпасть теги не могут и без хвоста."""
    manifest = _real_manifest()
    robot = gen_build_matrix.build_context(manifest, docker_tag="dev").msgs_image
    site = gen_build_matrix.build_context(manifest, docker_tag="dev", platform=_AMD64).msgs_image
    assert site.endswith("-amd64") and not robot.endswith("-amd64")
    assert site.removesuffix("-amd64") != robot


@pytest.mark.parametrize("platform", ["amd64", "linux/", "windows/amd64", "linux/amd64/v3", "linux/AMD64"])
def test_malformed_platform_is_refused(platform):
    with pytest.raises(gen_build_matrix.ManifestError, match="--platform"):
        gen_build_matrix.arch_suffix(_real_manifest(), platform)


@pytest.mark.parametrize(
    "mode_args",
    [
        ["--mode", "base"],
        ["--mode", "msgs"],
        ["--pi", "sound", "--mode", "waves", "--docker-tag", "dev", "--only", "telegram-bot"],
    ],
    ids=["base", "msgs", "waves"],
)
def test_cli_platform_reaches_every_build_mode(capsys, mode_args):
    arguments = ["--manifest", str(REAL_MANIFEST), *mode_args]
    assert gen_build_matrix.main([*arguments, "--platform", _AMD64]) == 0
    site = capsys.readouterr().out
    assert gen_build_matrix.main(arguments) == 0
    robot = capsys.readouterr().out

    def tags(output):
        data = json.loads(output)
        if isinstance(data, dict) and "tags" in data:  # msgs
            entries = [data]
        elif isinstance(data, dict):  # base: {имя: [элемент]}
            entries = [items[0] for items in data.values()]
        else:  # waves: [[элемент, ...], ...]
            entries = [entry for wave in data for entry in wave]
        return [tag for entry in entries for tag in entry["tags"].splitlines()]

    assert tags(site) and all(tag.endswith("-amd64") for tag in tags(site))
    assert not [tag for tag in tags(robot) if tag.endswith("-amd64")]


def test_cli_tags_for_image_versions_follow_the_platform(capsys):
    """`--mode tags --format shell` под amd64 даёт теги с хвостом: в .image-versions робота их писать нельзя."""
    arguments = ["--manifest", str(REAL_MANIFEST), "--pi", "sound", "--mode", "tags", "--format", "shell"]
    assert gen_build_matrix.main([*arguments, "--docker-tag", "dev-abc1234", "--platform", _AMD64]) == 0
    rows = dict(line.split(" ", 1) for line in capsys.readouterr().out.splitlines())
    assert rows["VOICE_ASSISTANT_TAG"].endswith("-dev-abc1234-amd64")
    assert "QUEST_TAG" not in rows  # site_only: пина в .image-versions.* нет


def test_cli_malformed_platform_fails_with_a_message(capsys):
    code = gen_build_matrix.main(["--manifest", str(REAL_MANIFEST), "--mode", "base", "--platform", "amd64"])
    assert code == 1
    assert "--platform" in capsys.readouterr().err


# Локальная сборка (scripts/build/build.py) берёт теги у того же генератора.

_BUILD_PY = REPO_ROOT / "scripts" / "build" / "build.py"
_BUILD_SPEC = importlib.util.spec_from_file_location("build_py_under_test", _BUILD_PY)
assert _BUILD_SPEC is not None and _BUILD_SPEC.loader is not None, f"{_BUILD_PY}: spec failed"
build_py = importlib.util.module_from_spec(_BUILD_SPEC)
_BUILD_SPEC.loader.exec_module(build_py)  # type: ignore[union-attr]


def test_local_build_passes_the_platform_to_the_generator():
    """`build.py --platform linux/amd64`: и база, и образ сообщений, и сервис получают хвост."""
    bases = {entry["name"]: entry for entry in build_py.base_entries(None, _AMD64)}
    assert all(tag.endswith("-amd64") for tag in bases["ros2-zenoh"]["tags"].splitlines())

    sound = {entry["name"]: entry for entry in build_py.pi_entries("sound", "dev", None, _AMD64)}
    plan = build_py.with_msgs([sound["quest"]], None, _AMD64)
    assert [entry["name"] for entry in plan] == ["msgs", "quest"]
    assert plan[0]["tags"].endswith("-amd64")
    assert f"MSGS_IMAGE={plan[0]['tags']}" in plan[1]["build_args"].splitlines()

    robot = {entry["name"]: entry for entry in build_py.pi_entries("sound", "dev", None, "linux/arm64")}
    assert robot == {entry["name"]: entry for entry in build_py.pi_entries("sound", "dev", None)}
    assert "quest" not in robot  # образ площадки (site_only, #5848): под платформу робота не собирается
    assert not robot["telegram-bot"]["tags"].endswith("-amd64")


def test_local_build_dry_run_shows_the_platform_and_its_tags(capsys):
    code = build_py.main(["base", "ros2-zenoh", "--platform", _AMD64, "--dry-run", "--no-push"])
    shown = capsys.readouterr().out
    assert code == 0
    assert "BUILD_PLATFORM=linux/amd64" in shown
    assert "ros2-zenoh-lyrical-amd64" in shown and "ros2-zenoh-lyrical-latest-amd64" in shown


# База с неизменёнными входами не собирается и локально (#6657): консоль площадки строит базу через build.py.


def _build_args(**overrides):
    defaults = {
        "platform": "linux/arm64",
        "registry": "localhost:5000",
        "no_registry_cache": False,
        "ros_distro": None,
        "no_cache": False,
        "progress": "plain",
        "dry_run": False,
    }
    return build_py.argparse.Namespace(**{**defaults, **overrides})


def _zenoh_base(platform=None):
    return {entry["name"]: entry for entry in build_py.base_entries(None, platform)}["ros2-zenoh"]


def test_local_base_with_its_inputs_in_registry_is_not_built(monkeypatch, capsys):
    entry = _zenoh_base(_AMD64)
    assert entry["image"].endswith("-amd64") and "-in-" in entry["image"]
    asked, built = [], []
    monkeypatch.setattr(build_py, "input_image_in_registry", lambda e, registry: asked.append(registry) or True)
    monkeypatch.setattr(build_py, "point_floating_tags", lambda e: [f"{tag}: уже sha256:1" for tag in e["floating_tags"].splitlines()])
    monkeypatch.setattr(build_py.subprocess, "run", lambda *a, **k: built.append(a))
    assert build_py.run_one(entry, _build_args(platform=_AMD64), push=True) is True
    assert asked == ["localhost:5000"] and built == []
    shown = capsys.readouterr().out
    assert f"входы базы не менялись — сборка не нужна: {entry['image']}" in shown
    assert "ros2-zenoh-lyrical-latest-amd64: уже sha256:1" in shown


@pytest.mark.parametrize(
    ("push", "no_cache"),
    [(False, False), (True, True)],
    ids=["load-only", "no-cache"],
)
def test_local_base_is_built_without_push_or_with_no_cache(monkeypatch, push, no_cache):
    entry = _zenoh_base()
    monkeypatch.setattr(build_py, "input_image_in_registry", lambda e, registry: True)
    monkeypatch.setattr(build_py, "point_floating_tags", lambda e: pytest.fail("теги переводить не должны"))
    calls = []

    class Done:
        returncode = 0

    monkeypatch.setattr(build_py.subprocess, "run", lambda command, **kwargs: calls.append(command) or Done())
    assert build_py.run_one(entry, _build_args(no_cache=no_cache), push=push) is True
    assert calls == [["bash", str(build_py.BUILDX)]]


def test_input_image_is_asked_only_for_a_base_and_its_own_registry(monkeypatch):
    seen = []

    class Answer:
        def __enter__(self):
            return self

        def __exit__(self, *exc):
            return False

    def urlopen(request, timeout):
        seen.append((request.get_method(), request.full_url))
        return Answer()

    monkeypatch.setattr(build_py.urllib.request, "urlopen", urlopen)
    entry = _zenoh_base()
    repo_tag = entry["image"].split("/", 1)[1]
    assert build_py.input_image_in_registry(entry, "localhost:5000") is True
    assert seen == [("HEAD", "http://localhost:5000/v2/" + repo_tag.replace(":", "/manifests/", 1))]
    assert build_py.input_image_in_registry(entry, "10.1.1.249:5000") is False
    service = {e["name"]: e for e in build_py.pi_entries("sound", "dev", None)}["telegram-bot"]
    assert build_py.input_image_in_registry(service, "localhost:5000") is False
    assert len(seen) == 1


def test_input_image_missing_or_registry_down_means_build(monkeypatch):
    entry = _zenoh_base()

    def missing(request, timeout):
        raise build_py.urllib.error.HTTPError(request.full_url, 404, "not found", {}, None)

    monkeypatch.setattr(build_py.urllib.request, "urlopen", missing)
    assert build_py.input_image_in_registry(entry, "localhost:5000") is False

    def down(request, timeout):
        raise build_py.urllib.error.URLError("connection refused")

    monkeypatch.setattr(build_py.urllib.request, "urlopen", down)
    assert build_py.input_image_in_registry(entry, "localhost:5000") is False


def test_failed_retag_fails_the_local_base(monkeypatch, capsys):
    entry = _zenoh_base()
    module = build_py._point_base_tags()
    monkeypatch.setattr(build_py, "input_image_in_registry", lambda e, registry: True)

    def broken(e):
        raise module.PointError("реестр ответил HTTP 500")

    monkeypatch.setattr(build_py, "point_floating_tags", broken)
    assert build_py.run_one(entry, _build_args(), push=True) is False
    assert "плавающие теги не переведены: реестр ответил HTTP 500" in capsys.readouterr().out


# --- site_only (#5848): образ только площадки ----------------------------------------------


def _site_only_manifest(**quest_overrides):
    common = {"build_context": ".", "base": None, "tag": {"ros_distro": True}}
    quest = {**common, "dockerfile": "q/Dockerfile", "site_only": True, "image_versions": False}
    quest.update(quest_overrides)
    return {
        "version": 1,
        "defaults": {"platform": "linux/arm64"},
        "pis": {
            "sound": {
                "services": {
                    "voice": {**common, "dockerfile": "v/Dockerfile", "image_versions": "VOICE_TAG"},
                    "quest": quest,
                }
            }
        },
    }


def _load_site_only(tmp_path, manifest):
    path = tmp_path / "build-manifest.yaml"
    path.write_text(yaml.safe_dump(manifest), encoding="utf-8")
    return gen_build_matrix.load_manifest(path)


def test_site_only_service_is_skipped_only_on_the_robot_platform(tmp_path):
    manifest = _load_site_only(tmp_path, _site_only_manifest())
    services = gen_build_matrix.services_for_pi(manifest, "sound")
    assert sorted(gen_build_matrix.for_platform(manifest, services, None)) == ["voice"]
    assert sorted(gen_build_matrix.for_platform(manifest, services, "linux/arm64")) == ["voice"]
    assert sorted(gen_build_matrix.for_platform(manifest, services, "linux/amd64")) == ["quest", "voice"]


def test_site_only_with_a_pin_is_refused(tmp_path):
    with pytest.raises(gen_build_matrix.ManifestError, match="site_only"):
        _load_site_only(tmp_path, _site_only_manifest(image_versions="QUEST_TAG"))


def test_robot_service_cannot_depend_on_a_site_only_one(tmp_path):
    manifest = _site_only_manifest()
    manifest["pis"]["sound"]["services"]["voice"].update({"base": {"service": "quest"}, "depends_on": ["quest"]})
    with pytest.raises(gen_build_matrix.ManifestError, match="site_only"):
        _load_site_only(tmp_path, manifest)


def test_site_only_must_be_a_bool(tmp_path):
    with pytest.raises(gen_build_matrix.ManifestError, match="site_only"):
        _load_site_only(tmp_path, _site_only_manifest(site_only="yes"))


def test_real_manifest_builds_quest_only_for_the_site():
    manifest = gen_build_matrix.load_manifest(REAL_MANIFEST)
    sound = gen_build_matrix.services_for_pi(manifest, "sound")
    assert sound["quest"].get("site_only") is True
    assert "quest" not in gen_build_matrix.for_platform(manifest, sound, None)
    assert "quest" in gen_build_matrix.for_platform(manifest, sound, _AMD64)
