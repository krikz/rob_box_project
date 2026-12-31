#!/usr/bin/env bash
# start_vision_hailo.sh — entrypoint для vision-hailo сервиса (ADR-0089 Phase 1).
#
# Запускает vision_hailo_node в ROS 2 окружении rob_box workspace.
# Поддерживает два режима (через ENV):
#   - HAILO_ENABLED=true + HEF_PATH=...: real inference.
#   - HAILO_ENABLED=false (default): stub для smoke-теста.
#
# Параметры читаются из /config/hailo_models.yaml (SSoT), либо из ENV
# (override для CI). YAML-парсинг — через python3 -c.
#
# Exit codes:
#   0 — clean shutdown по SIGTERM/SIGINT.
#   1 — setup error (config not found / ROS не sourced).
#   2 — node crashed (ros2 launch fallback).

# НЕ `set -u`: `source /opt/ros/$ROS_DISTRO/setup.bash` обращается к
# необъявленной AMENT_TRACE_SETUP_FILES и падает под nounset
# (тот же паттерн, что start_quest.sh).
set -eo pipefail

# ---------- defaults (override через ENV или YAML) ----------
HAILO_ENABLED="${HAILO_ENABLED:-false}"
HEF_PATH="${HEF_PATH:-}"
STUB_PERIOD_SEC="${STUB_PERIOD_SEC:-2.0}"
CONFIDENCE_THRESHOLD="${CONFIDENCE_THRESHOLD:-0.5}"
# ADR-0104: gaze_source — единственный SSoT выбора источника кадра.
# Раньше INPUT_TOPIC дублировался в трёх местах (нода, YAML, bash) и
# расходился с реальным топиком OAK-D. Теперь bash прокидывает
# gaze_source и (для back-compat) input_topic в launch, а сам выбор
# делает rob_box_perception.gaze по gaze_source.
GAZE_SOURCE="${GAZE_SOURCE:-oak_d}"
FIRST_FRAME_TIMEOUT_SEC="${FIRST_FRAME_TIMEOUT_SEC:-10.0}"
# input_topic — back-compat (нода его НЕ использует; см. ADR-0104).
INPUT_TOPIC="${INPUT_TOPIC:-/camera/camera/color/image_raw}"
OUTPUT_TOPIC="${OUTPUT_TOPIC:-/vision/hailo/events}"
# ADR-0138: Observation + глубина OAK-D (дефолты = hailo_models.yaml).
OBSERVATION_TOPIC="${OBSERVATION_TOPIC:-/perception/observations}"
DEPTH_ENABLED="${DEPTH_ENABLED:-true}"
DEPTH_SYNC_TOLERANCE_SEC="${DEPTH_SYNC_TOLERANCE_SEC:-0.15}"
# ADR-0130 §7 этап 1: точка наблюдения в base_link / map через tf2.
TF_ENABLED="${TF_ENABLED:-true}"
# Поза людей (#7602): второй процесс в этом контейнере, включает hailo_models.yaml.
POSE_ENABLED="${POSE_ENABLED:-false}"
POSE_HEF_PATH="${POSE_HEF_PATH:-}"
# Вид людей (#7610): во что одеты, числами, — считает сам vision_hailo; включает hailo_models.yaml.
PERSON_LOOK_ENABLED="${PERSON_LOOK_ENABLED:-false}"
PERSON_LOOK_HEF_PATH="${PERSON_LOOK_HEF_PATH:-}"
HAILO_MODELS_YAML="${HAILO_MODELS_YAML:-/config/hailo_models.yaml}"

# ---------- source ROS workspace ----------
# rob_box workspace собирается в /ws/install через colcon (см. Dockerfile).
# Это контракт Phase 1 — Dockerfile сам собирает rob_box_perception_msgs +
# rob_box_perception в /ws (паттерн quest/supervisor).
if [ ! -f /ws/install/setup.bash ]; then
    echo "[start_vision_hailo] ERROR: /ws/install/setup.bash не найден" >&2
    echo "[start_vision_hailo] Образ vision-hailo должен собирать workspace через colcon." >&2
    exit 1
fi
# shellcheck disable=SC1091
source /opt/ros/${ROS_DISTRO:-lyrical}/setup.bash
# shellcheck disable=SC1091
source /ws/install/setup.bash

# ---------- если есть YAML — применяем его как defaults ----------
# SSoT-контракт (ADR-0018 capability-honest + ADR-0089):
#   * YAML = defaults (низкий приоритет).
#   * ENV  = override (явный приоритет, всегда побеждает).
#   * Если ENV задан непусто — YAML-значение SKIP'ается с WARN в лог
#     контейнера (НЕ silent degradation: оператор видит, что значение
#     пришло из .env, а не из YAML).
#   * Это лечит F-2 из t_beba0869 (silent-degradation когда prod .env
#     HAILO_ENABLED=true, а dev-YAML hailo_enabled:false).
if [ -f "${HAILO_MODELS_YAML}" ] && command -v python3 >/dev/null 2>&1; then
    echo "[start_vision_hailo] loading SSoT config: ${HAILO_MODELS_YAML}"
    eval "$(python3 - "${HAILO_MODELS_YAML}" <<'PY'
import os, sys, yaml
try:
    with open(sys.argv[1]) as f:
        cfg = yaml.safe_load(f) or {}
except Exception as exc:
    print(f'echo "[start_vision_hailo] WARN: yaml parse failed: {exc}" >&2')
    sys.exit(0)
node = (cfg.get('vision_hailo_node') or {})
def emit(k, v):
    # Quote value for shell; bool -> true/false (ROS2 совместимо).
    if isinstance(v, bool):
        v = 'true' if v else 'false'
    print(f'export {k.upper()}="{v}"')
for key in ('hailo_enabled', 'hef_path', 'stub_period_sec',
            'confidence_threshold', 'input_topic', 'output_topic',
            'gaze_source', 'first_frame_timeout_sec',
            # ADR-0138: Observation + глубина OAK-D.
            'observation_topic', 'depth_enabled', 'depth_sync_tolerance_sec',
            'tf_enabled',
            'pose_enabled', 'pose_hef_path',
            'person_look_enabled', 'person_look_hef_path'):
    if key not in node:
        continue
    env_name = key.upper()
    env_val = os.environ.get(env_name, '')
    if env_val:
        # ENV явно задан непусто — YAML пропускаем (ENV wins).
        # WARN в stderr контейнера, НЕ в stdout (stdout ловит eval $()).
        print(
            f'[start_vision_hailo] ENV override wins: {env_name} '
            f'(env="{env_val}", yaml="{node[key]}")',
            file=sys.stderr,
        )
        continue
    emit(key, node[key])
PY
    )"
fi

# ---------- summary ----------
echo "[start_vision_hailo] config: HAILO_ENABLED=${HAILO_ENABLED} HEF_PATH=${HEF_PATH:-<none>}"
echo "[start_vision_hailo] topics: input=${INPUT_TOPIC} output=${OUTPUT_TOPIC} observations=${OBSERVATION_TOPIC}"
echo "[start_vision_hailo] depth: enabled=${DEPTH_ENABLED} sync_tolerance=${DEPTH_SYNC_TOLERANCE_SEC}s"
echo "[start_vision_hailo] confidence_threshold=${CONFIDENCE_THRESHOLD} stub_period=${STUB_PERIOD_SEC}"
echo "[start_vision_hailo] pose: enabled=${POSE_ENABLED} hef=${POSE_HEF_PATH:-<none>}"
echo "[start_vision_hailo] person look: enabled=${PERSON_LOOK_ENABLED} hef=${PERSON_LOOK_HEF_PATH:-<none>}"

# ---------- capability-honest mode check (ADR-0018) ----------
# HAILO_ENABLED=true, но HEF_PATH пуст / нет numpy, cv2, hailo_platform — узел
# ВСЁ РАВНО стартует, но настоящих событий не даст: без HEF_PATH это заглушка,
# без библиотек — пропущенные кадры (ADR-0099 §2.1). Причину пишем здесь.
if [ "${HAILO_ENABLED}" = "true" ]; then
    DEGRADE_REASON=""
    if [ -z "${HEF_PATH}" ]; then
        DEGRADE_REASON="${DEGRADE_REASON}HEF_PATH пуст; "
    fi
    if ! python3 -c "import numpy" 2>/dev/null; then
        DEGRADE_REASON="${DEGRADE_REASON}numpy не установлен; "
    fi
    if ! python3 -c "import cv2" 2>/dev/null; then
        DEGRADE_REASON="${DEGRADE_REASON}opencv-python не установлен; "
    fi
    if ! python3 -c "import hailo_platform" 2>/dev/null; then
        DEGRADE_REASON="${DEGRADE_REASON}hailo_platform не установлен; "
    fi
    if [ -n "${DEGRADE_REASON}" ]; then
        echo "[start_vision_hailo] WARN: HAILO_ENABLED=true, но degraded mode: ${DEGRADE_REASON}" >&2
        echo "[start_vision_hailo] WARN: настоящих событий зрения не будет (ADR-0099 §2.1)" >&2
    fi
fi

# ---------- smoke check (устройство Hailo видно?) ----------
# #3090: в образе нет hailortcli (только wheel hailo_platform, ADR-0099),
# поэтому проверка вынесена в hailo_device_smoke.sh: hailortcli scan, если
# он есть, иначе hailo_platform.Device.scan(). Скрипт лежит рядом
# (volume ./scripts/vision-hailo:/scripts), образ пересобирать не нужно.
if [ "${HAILO_ENABLED}" = "true" ]; then
    bash "$(dirname "${BASH_SOURCE[0]}")/hailo_device_smoke.sh" || exit 1
fi

# ---------- уборка /dev/shm от прошлых запусков (#4277) ----------
# Буферы HailoRT прошлого процесса остаются в /dev/shm хоста после любого
# рестарта; когда tmpfs забит, нода падает SIGBUS (exit code -7) на первом
# кадре. Удаляем только файлы своей модели — см. hailo_shm_reap.py.
if [ "${HAILO_ENABLED}" = "true" ] && [ -n "${HEF_PATH}" ]; then
    python3 "$(dirname "${BASH_SOURCE[0]}")/hailo_shm_reap.py" \
        --tag "[start_vision_hailo]" "${HEF_PATH}" "${POSE_HEF_PATH}" "${PERSON_LOOK_HEF_PATH}" || true
fi

# ---------- launch ROS 2 node (ADR-0110) ----------
# ADR-0110: vision_hailo стартует декларативно через launch-файл
# (vision_hailo.launch.py), а не через захардкоженный `ros2 run` с
# --ros-args массивом. Преимущества:
#   1. LaunchConfiguration — SSoT параметров в одном месте.
#   2. OpaqueFunction pre-flight check (capability-honest, ADR-0018) —
#      оператор видит причину degraded-режима ДО старта ноды.
#   3. Когда-нибудь можно включить через <include> в общий perception
#      launch без рефакторинга.
#
# hef_path передаём только когда он непустой. ros2 launch CLI не
# принимает пустые значения launch-аргументов (`hef_path:=` →
# "malformed launch argument 'hef_path:=', expected format '<name>:=<value>'"),
# поэтому безусловный `hef_path:=${HEF_PATH}` ломает запуск vision-hailo
# в stub-режиме (SSoT hailo_models.yaml имеет hef_path: "" по умолчанию).
# Это приводит к restart-loop контейнера — см. issue #2527, потерял
# round-405 test deploy 2026-09-15. Когда hef_path не задан, launch-файл
# использует default_value='' из DeclareLaunchArgument.
LAUNCH_ARGS=(
    rob_box_perception vision_hailo.launch.py
    hailo_enabled:=${HAILO_ENABLED}
    stub_period_sec:=${STUB_PERIOD_SEC}
    confidence_threshold:=${CONFIDENCE_THRESHOLD}
    # ADR-0104: gaze_source — единственный SSoT выбора источника.
    gaze_source:=${GAZE_SOURCE}
    first_frame_timeout_sec:=${FIRST_FRAME_TIMEOUT_SEC}
    # input_topic — back-compat, нода игнорирует (ADR-0104).
    input_topic:=${INPUT_TOPIC}
    output_topic:=${OUTPUT_TOPIC}
    observation_topic:=${OBSERVATION_TOPIC}
    depth_enabled:=${DEPTH_ENABLED}
    depth_sync_tolerance_sec:=${DEPTH_SYNC_TOLERANCE_SEC}
    tf_enabled:=${TF_ENABLED}
    # ADR-0104 acceptance #5 (issue #2703): в проде обязан быть false —
    # true маскирует недоступность источника кадра (нода бы публиковала
    # stub-события бесконечно, даже когда gaze_source мёртв). launch_factory
    # default остаётся 'true' — он предназначен для CI/smoke без ROS/железа
    # (тест ros2 launch без реального источника кадра), сюда НЕ трогать.
    publish_when_no_input:=false
    pose_enabled:=${POSE_ENABLED}
)
if [ -n "${HEF_PATH}" ]; then
    LAUNCH_ARGS+=( hef_path:=${HEF_PATH} )
fi
if [ -n "${POSE_HEF_PATH}" ]; then
    LAUNCH_ARGS+=( pose_hef_path:=${POSE_HEF_PATH} )
fi
if [ "${PERSON_LOOK_ENABLED}" = "true" ] && [ -n "${PERSON_LOOK_HEF_PATH}" ]; then
    LAUNCH_ARGS+=( person_look_hef_path:=${PERSON_LOOK_HEF_PATH} )
fi
exec ros2 launch "${LAUNCH_ARGS[@]}"
