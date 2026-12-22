"""Образ сима кладёт зажим выборки на кубокарту лидара Ogre2 (#5003, #5248, #6302).

Без ``tex_address_mode clamp`` у текстур второго прохода ``GpuRaysScan2nd`` лидар Gazebo отдаёт ложное препятствие
на ребре кубокарты. На Humble (Fortress 6.6.4) и на Jetty это лечит ``docker/sim/gpu_lidar_clamp.patch`` (до уборки 21.12 —
``fortress_gpu_lidar_clamp.patch``) — правка из
gazebosim/gz-rendering#1319. При переносе сима на Gazebo Jetty (Lyrical) шаг выпал: путь материала другой, и в
Dockerfile осталась строка «патч не применяется к Jetty». Он применяется — без нечёткости, со смещением.

Сим 19.12.2026, мир ``turn90``, Lyrical (песочница, RTF 1.0, по одному прогону на строку):

| образ | итог | время | восстановлений | точки за стенами на карте rtabmap |
|---|---|---|---|---|
| без зажима | FAILED | 38.9 с | 15 | есть |
| без зажима, поправка TF | SUCCEEDED | 71.7 с | 14 | есть |
| с зажимом, поправка TF | SUCCEEDED | 49.0 с | 0 | — |
| Humble (Fortress с зажимом) | SUCCEEDED | 49.5 с | 0 | нет |

Здесь проверяется только текст Dockerfile и патча; что лидар чист — проверяет прогон сима.
"""

from __future__ import annotations

import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
DOCKERFILE = REPO / "docker" / "sim" / "Dockerfile"
PATCH = REPO / "docker" / "sim" / "gpu_lidar_clamp.patch"
#: Материал лидара в пакете ros-lyrical-gz-rendering-vendor.
MATERIAL = "/opt/ros/lyrical/opt/gz_rendering_vendor/share/gz/gz-rendering/ogre2/media/materials/scripts/gpu_rays.material"
#: cubeUVTex и шесть граней кубокарты (tex0..tex5) второго прохода.
CUBEMAP_TEXTURES = 7


def _instructions() -> list[str]:
    lines = [line for line in DOCKERFILE.read_text(encoding="utf-8").splitlines() if not line.lstrip().startswith("#")]
    joined = re.sub(r"\\\n", " ", "\n".join(lines))
    return [" ".join(line.split()) for line in joined.splitlines() if line.strip()]


def test_patch_only_adds_the_clamp_to_every_cubemap_texture():
    body = [line for line in PATCH.read_text(encoding="utf-8").splitlines() if not line.startswith(("---", "+++", "@@"))]
    added = [line[1:].strip() for line in body if line.startswith("+")]
    removed = [line for line in body if line.startswith("-")]
    assert removed == []
    assert added == ["tex_address_mode clamp"] * CUBEMAP_TEXTURES
    units = [line.split()[1] for line in body if line.strip().startswith("texture_unit")]
    assert units == ["cubeUVTex", "tex0", "tex1", "tex2", "tex3", "tex4", "tex5"]


def test_image_applies_the_patch_to_the_jetty_material_and_checks_the_result():
    instructions = _instructions()
    copy = [line for line in instructions if line.startswith("COPY") and PATCH.name in line]
    assert len(copy) == 1, "патч лидара должен попадать в образ ровно одной инструкцией COPY"
    copied_to = copy[0].split()[-1]
    step = next((line for line in instructions if line.startswith("RUN") and "gpu_rays.material" in line), None)
    assert step is not None, "в образе сима нет шага с материалом лидара — лидар Gazebo даёт призрачные точки"
    assert f"material={MATERIAL}" in step
    assert f"lidar_patch={copied_to}" in step
    # Без нечёткости: изменится материал в новой версии Gazebo — сборка упадёт, а не положит зажим не туда.
    assert 'patch --forward --batch --fuzz=0 "$material" "$lidar_patch"' in step
    # Повторная сборка поверх уже исправленного файла шаг не роняет.
    assert 'patch --dry-run --reverse --forward --batch --fuzz=0 "$material" "$lidar_patch"' in step
    # Итог проверяется числом: зажим у всех текстур второго прохода.
    assert f"grep -c 'tex_address_mode clamp')\" -eq {CUBEMAP_TEXTURES}" in step
    # patch ставится явно, а не приезжает попутно с build-essential.
    install = next(line for line in instructions if "build-essential" in line)
    assert " patch " in f" {install} "
    assert "не применяется к Jetty" not in DOCKERFILE.read_text(encoding="utf-8")
