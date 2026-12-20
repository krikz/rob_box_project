"""Guard для ".github/workflows/L-Build Base Images.yml" (run 36351952819).

Что сломалось: этот workflow был единственным L-Build, который жил на своём
inline `docker buildx build ... --add-host=host.docker.internal:host-gateway`.
Композит ./.github/actions/l-build-service делал `docker buildx use
robbox-<host>` (docker-container), это запоминалось в ~/.docker раннера, и
базы падали за 0 секунд: host-gateway is not supported by the
docker-container driver.

Что проверяем:
  * ни одного inline buildx/docker push в workflow — только композит
    (→ scripts/build/buildx_build.sh, тот же скрипт у локальной сборки);
  * composite вызывается после checkout;
  * состав баз = docker/build-manifest.yaml (base_images), а job'ы берут
    свой элемент по ИМЕНИ;
  * `gen_build_matrix.py --mode base` выдаёт ровно те теги/build-args, что
    были вписаны руками в workflow до переезда (коммит 3941f84), плюс тег по
    хешу входов `<имя>-<distro>-in-<хеш12>`;
  * база с тегом входов в реестре не собирается: job переводит на него
    плавающие теги (прогон 50661414856 — повтор сборки при всех слоях из
    кеша давал новый digest, и сервисы теряли кеш FROM).
"""

from __future__ import annotations

import importlib.util
import re
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "L-Build Base Images.yml"
MANIFEST = REPO_ROOT / "docker" / "build-manifest.yaml"
GEN = REPO_ROOT / "scripts" / "ci" / "gen_build_matrix.py"


def _gen():
    spec = importlib.util.spec_from_file_location("gen_build_matrix", GEN)
    mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


def _workflow() -> dict:
    with WORKFLOW.open(encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def _build_jobs() -> dict:
    return {k: v for k, v in _workflow()["jobs"].items() if k.startswith("build-")}


def test_no_inline_buildx_in_base_images_workflow():
    text = WORKFLOW.read_text(encoding="utf-8")
    for line in text.splitlines():
        stripped = line.strip()
        if stripped.startswith("#"):
            continue
        assert "docker buildx build" not in stripped, line
        assert "docker push" not in stripped, line
        assert "host-gateway" not in stripped, line


def test_every_base_job_builds_through_the_composite_after_checkout():
    jobs = _build_jobs()
    assert jobs, "в workflow нет build-* job'ов"
    for name, job in jobs.items():
        uses = [s.get("uses", "") for s in job["steps"]]
        assert "./.github/actions/l-build-service" in uses, (name, uses)
        checkout = next(
            i for i, u in enumerate(uses) if u.startswith("actions/checkout")
        )
        composite = uses.index("./.github/actions/l-build-service")
        assert checkout < composite, f"{name}: composite до checkout"


def test_base_jobs_match_manifest_and_select_by_name():
    manifest = yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))
    images = manifest["base_images"]["images"]
    jobs = _build_jobs()
    assert sorted(jobs) == sorted(f"build-{n}" for n in images)
    for name in images:
        include = jobs[f"build-{name}"]["strategy"]["matrix"]["include"]
        assert f"['{name}']" in include, (name, include)
        for dep in images[name].get("depends_on") or []:
            assert f"build-{dep}" in jobs[f"build-{name}"]["needs"], (name, dep)


def test_generator_reproduces_pre_migration_tags_and_build_args():
    gen = _gen()
    bases = gen.base_image_entries(gen.load_manifest(MANIFEST))
    ghcr, local = "ghcr.io/krikz/rob_box_base", "localhost:5000/krikz/rob_box_base"
    apt = "APT_PROXY=http://host.docker.internal:3142"
    for name in ("ros2-zenoh", "rtabmap", "depthai", "pcl"):
        (entry,) = bases[name]
        assert entry["dockerfile"] == f"docker/base/Dockerfile.{name}"
        assert entry["build_context"] == "docker/base"
        assert entry["tags"].splitlines() == [
            f"{ghcr}:{name}-lyrical-latest",
            f"{local}:{name}-lyrical-latest",
            f"{local}:{name}-lyrical",
            entry["image"],
        ]
        assert re.fullmatch(rf"{re.escape(local)}:{name}-lyrical-in-[0-9a-f]{{12}}", entry["image"])
        assert entry["floating_tags"].splitlines() == [
            f"{local}:{name}-lyrical-latest",
            f"{local}:{name}-lyrical",
        ]
    assert bases["pcl"][0]["build_args"].splitlines() == [
        f"BASE_IMAGE={local}:ros2-zenoh-lyrical-latest",
        apt,
    ]
    for name in ("ros2-zenoh", "rtabmap", "depthai"):
        assert bases[name][0]["build_args"] == apt


def test_service_base_family_refs_point_at_built_base_tags():
    """Сервисы берут FROM <local>:<family>-<distro> — такой тег обязан
    собираться базовым job'ом, иначе сервис молча тянет старую базу."""
    gen = _gen()
    manifest = gen.load_manifest(MANIFEST)
    built = {
        tag
        for entries in gen.base_image_entries(manifest).values()
        for tag in entries[0]["tags"].splitlines()
    }
    for pi in manifest["pis"]:
        for svc in (manifest["pis"][pi].get("services") or {}).values():
            family = (svc.get("base") or {}).get("family")
            if family:
                assert (
                    f"localhost:5000/krikz/rob_box_base:{family}-lyrical" in built
                ), family


def _step_index(steps: list[dict], predicate) -> int:
    matches = [i for i, step in enumerate(steps) if predicate(step)]
    assert len(matches) == 1, matches
    return matches[0]


def test_every_base_job_skips_the_build_when_its_inputs_are_in_registry():
    """Тег входов в реестре → композит не зовётся, плавающие теги переводятся
    на образ входов; force_rebuild собирает всегда."""
    for name, job in _build_jobs().items():
        steps = job["steps"]
        check = _step_index(steps, lambda s: s.get("id") == "inputs")
        build = _step_index(steps, lambda s: s.get("uses") == "./.github/actions/l-build-service")
        point = _step_index(steps, lambda s: "point_base_tags.py" in s.get("run", ""))
        verify = _step_index(
            steps,
            lambda s: "verify-image-in-registry.sh" in s.get("run", "") and s.get("id") != "inputs",
        )
        assert check < build < point < verify, (name, check, build, point, verify)

        assert steps[check]["env"]["IMAGE"] == "${{ matrix.image }}", name
        assert steps[check]["env"]["FORCE_REBUILD"] == "${{ inputs.force_rebuild }}", name
        script = steps[check]["run"]
        assert 'echo "build=true"' in script and 'echo "build=false"' in script, name
        assert script.index('"$FORCE_REBUILD" = "true"') < script.index("verify-image-in-registry.sh"), name

        assert steps[build]["if"] == "steps.inputs.outputs.build == 'true'", name
        assert steps[build]["with"]["tags"].strip() == "${{ matrix.tags }}", name
        assert steps[point]["if"].startswith("steps.inputs.outputs.build != 'true' && "), name
        assert "inputs.push_to_registry" in steps[point]["if"], name
        assert steps[point]["env"] == {
            "IMAGE": "${{ matrix.image }}",
            "FLOATING_TAGS": "${{ matrix.floating_tags }}",
        }, name
        assert steps[verify]["env"]["IMAGE"] == "${{ matrix.image }}", name


def test_input_tag_is_built_together_with_the_floating_tags():
    """Собранная база получает и тег входов: следующий запуск с теми же входами её узнает."""
    gen = _gen()
    for name, (entry,) in gen.base_image_entries(gen.load_manifest(MANIFEST)).items():
        tags = entry["tags"].splitlines()
        assert entry["image"] in tags, name
        assert set(entry["floating_tags"].splitlines()) < set(tags), name
        assert entry["image"] not in entry["floating_tags"].splitlines(), name


def test_every_base_job_reports_its_upstream_without_failing():
    """Новый upstream база сама не подхватывает: строка в итоге job'а показывает
    отставание. Справка не должна валить сборку и идёт только с реестром."""
    for name, job in _build_jobs().items():
        steps = job["steps"]
        verify = _step_index(
            steps,
            lambda s: "verify-image-in-registry.sh" in s.get("run", "") and s.get("id") != "inputs",
        )
        report = _step_index(steps, lambda s: "base_upstream_report.py" in s.get("run", ""))
        assert verify < report, name
        step = steps[report]
        assert step.get("continue-on-error") is True, name
        assert "inputs.push_to_registry" in step["if"], name
        assert step["env"] == {
            "NAME": "${{ matrix.name }}",
            "DOCKERFILE": "${{ matrix.dockerfile }}",
            "IMAGE": "${{ matrix.image }}",
            "BUILD_ARGS": "${{ matrix.build_args }}",
        }, name
        assert '--summary "$GITHUB_STEP_SUMMARY"' in step["run"], name
