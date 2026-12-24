# Dockerfile для Telegram Bot — операторский интерфейс через Telegram
#
# Легковесный контейнер: python-telegram-bot + rclpy + aiohttp
# Деплоится на Sound Pi рядом с voice-assistant (до ADR-0159 PR-7 жил на Vision Pi)
#
# ВАЖНО: конфиги и скрипты монтируются через volumes, НЕ COPY!
ARG BASE_IMAGE=ghcr.io/krikz/rob_box_base:ros2-zenoh

# Общий образ ROS-сообщений (docker/msgs/Dockerfile): src/rob_box_*_msgs
# компилируются ОДИН раз за прогон, а не в каждом образе (rosidl под qemu —
# 4-14 минут на пакет). Тег по хэшу пакетов вычисляет gen_build_matrix.py и
# передаёт build-arg'ом; без него сборка падает сразу на имени образа.
ARG MSGS_IMAGE=MSGS_IMAGE-build-arg-is-required
FROM ${MSGS_IMAGE} AS msgs

FROM ${BASE_IMAGE}

ARG ROS_DISTRO=lyrical

LABEL org.opencontainers.image.title="Telegram Bot for Rob Box"
LABEL org.opencontainers.image.description="Operator interface via Telegram for Rob Box autonomous rover"
LABEL org.opencontainers.image.source="https://github.com/krikz/rob_box_project"

# APT через apt-cacher-ng на katana (APT_PROXY передаёт gen_build_matrix.py).
# Базовый образ удаляет свой 02proxy, поэтому без этого блока apt ходил
# напрямую, а прямой путь с katana ненадёжен: GPG error (run 34387765562),
# Hash Sum mismatch у .deb того же размера (run 36421581380, nav2/voice-base).
# Шаблон и причина Pipeline-Depth 0 — docker/base/Dockerfile.ros2-zenoh.
ARG APT_PROXY=""
RUN if [ -n "$APT_PROXY" ]; then \
        PROXY_HOST=$(echo "$APT_PROXY" | sed 's|.*://\([^:/]*\).*|\1|'); \
        PROXY_PORT=$(echo "$APT_PROXY" | sed 's|.*://[^:]*:\([0-9]*\).*|\1|'); \
        if timeout 5 bash -c "cat < /dev/null > /dev/tcp/$PROXY_HOST/$PROXY_PORT" 2>/dev/null; then \
            printf '%s\n' "Acquire::http::Proxy \"$APT_PROXY\";" 'Acquire::http::Timeout "10";' \
                'Acquire::Retries "3";' 'Acquire::http::Pipeline-Depth "0";' > /etc/apt/apt.conf.d/02proxy; \
            echo "✅ Using APT proxy: $APT_PROXY"; \
        else \
            echo "⚠️  APT proxy not accessible, will use direct connection"; \
        fi \
    fi

# Системные зависимости (минимум)
# ffmpeg — AV-23 (issue #1915): voice_transcode.ogg_to_pcm16k гоняет
# через него OGG/Opus из Telegram в PCM 16k. Базовый образ
# rob_box_base:ros2-zenoh идёт от ros:lyrical-ros-base и ffmpeg не
# содержит; ffmpeg стоит только в voice_base, от которого этот
# контейнер НЕ наследуется. Без этой строки _find_ffmpeg() бросает
# VoiceTranscodeError на первом же голосовом с робота.
# python3-msgpack — exec_depend rob_box_supervisor (package.xml). Кодек
# /avatar/state (rob_box_supervisor.core.state, AV-14) импортирует msgpack
# на каждом сообщении топика. База ros2-zenoh и pip-ядро rob-box-dialog-core
# его не ставят (ядро: PyYAML, openai, httpx). Это apt, не новая pip-зависимость
# и не сеть сверх apt-get, который здесь уже был (#5053).
# wget/unzip отсюда убраны вместе со ступенью скачивания Vosk (см. ниже):
# больше их в этом образе не использовал никто — ни start_telegram_bot.sh,
# ни healthcheck, ни код ноды.
# ros-${ROS_DISTRO}-audio-common-msgs — рация /radio (AV-23, #1915, #6408): telegram_node публикует голосовое
# из Telegram в /avatar/voice_in типом audio_common_msgs/AudioData. Импорт в telegram_node.py мягкий: без пакета
# узел стартовал, писал «audio_common_msgs недоступен — /radio выключен» и молча жил без рации (так было на
# роботе 19.12 и 21.12.2026). Пакет из apt, как в voice-base и quest: на Lyrical хэш типа входит в ключ топика,
# у слушателя (sound_node в voice-assistant) и у этого образа он должен быть из одного источника.
# dist-upgrade перед install — правило одной синхронизации ROS (#6302, tests/unit/docker/test_ros_single_sync.py):
# install уже стоящее ядро базы не обновляет, а пакет ROS новой синхронизации поверх старого ядра расходится в ABI.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y && apt-get install -y \
    python3-pip \
    python3-msgpack \
    ffmpeg \
    ros-${ROS_DISTRO}-audio-common-msgs \
    && rm -rf /var/lib/apt/lists/*
RUN rm -f /etc/apt/apt.conf.d/02proxy

# Python зависимости
# vosk — локальный офлайн-фолбек STT (issue найден 2026-09-03: у Yandex
# закончился баланс, голосовые в Telegram молчали вместо деградации).
# Тот же контракт, что у stt_node.py в rob_box_voice: Yandex — primary,
# Vosk — fallback без сети/квоты.
# Lyrical (#6302): пакеты идут в окружение базы (/opt/robbox-venv, docker/base/Dockerfile.ros2-zenoh). Флаг
# --break-system-packages убран: без окружения установка должна упасть на PEP 668, а не писать в систему.
# Требования - в кавычках: без них оболочка читала `>=3.9` как перенаправление вывода. Версии не действовали,
# а в корне образа оставались файлы `=3.9`, `=10.0`, `=1.24`, `=0.20.0`, `=0.3.45` (в боевом образе Humble
# лежат до сих пор, numpy там 1.21.5 при заявленном >=1.24). На Lyrical рамки выполняются сами: numpy 2.3.5
# системный, остальное pip берёт свежим.
RUN pip3 install --no-cache-dir \
    "python-telegram-bot[job-queue]==21.*" \
    "aiohttp>=3.9" \
    "Pillow>=10.0" \
    "numpy>=1.24" \
    "prometheus_client>=0.20.0" \
    "vosk>=0.3.45" \
    && pip3 cache purge

# ============================================================================
# Vosk-модель — БОЛЬШЕ НЕ ЗДЕСЬ (Ресурсный пак, ADR-0125)
# ============================================================================
# Здесь была ступень скачивания vosk-model-small-ru-0.22 (архив 44 МиБ,
# 88 МиБ распакованный) — ровно тот же артефакт, который до 21.09.2026 качал
# и voice_base/Dockerfile. Две сборки ходили за одной моделью, два образа
# хранили её копии.
#
# Почему удалена: сборка telegram-bot ходила в сеть и падала ЦЕЛИКОМ при
# недоступном alphacephei.com (цепочка `wget && unzip && test -f` без
# `|| true`), а версия модели в этой строке могла молча разъехаться с
# манифестом Ресурсного пака. Это был пятый путь доставки, не описанный
# нигде: реестр docs/plans/2026-09-15-resource-pack.md §1.1 перечислял
# четыре (ADR-0125 §8 п.3, план §16.5).
#
# Куда переехало: docker/vision/scripts/resource_pack/manifest.yaml, запись
# `vosk-ru-small` (required: hard). Файл кладёт на ХОСТ шаг деплоя
# «[Sound Pi] Ensure STT/TTS models», контейнер получает его bind-mount'ом
# `/opt/rob_box/models:/models:ro` (docker-compose.yaml, telegram-bot — тот
# же том, что уже был у voice-assistant).
#
# Путь ВНУТРИ контейнера не изменился: voice_processor.py:40 читает
# `/models/vosk-model-small-ru-0.22` (дефолт VOSK_MODEL_PATH) — ни одна
# строка Python не правилась.
#
# `mkdir -p /models` тоже не нужен: каталог создаёт bind-mount.
#
# NB: запуск контейнера БЕЗ этого тома — не молчаливая поломка:
# _load_vosk_model() пишет в лог «Vosk model not found at ...» и возвращает
# None (voice_processor.py:133-140), STT остаётся на одном Yandex.

# Копируем ROS 2 пакеты
# rob_box_dialog_msgs — готовый из общего образа msgs (stage `msgs` в шапке),
# а не компиляцией здесь.
WORKDIR /ws
COPY --from=msgs /ws/install /ws/install

# Ядро диалога из публичного пакета (ADR-0167 Ш3, #4932): rob_box_core и
# rob_box_dialog ставятся pip'ом по тегу, а не colcon'ом из src/. Модули ложатся
# в site-packages; telegram_node импортирует их оттуда (avatar_command, phrases).
# Пин совпадает с voice-assistant: тег v0.7.16. Ставится ДО colcon, чтобы сборка
# хоста rob_box_telegram не затёрла ядро копией из src/.
#
# На Humble перед этим стоял слой `pip3 install --upgrade pip`: pip 22.0.2 из apt Ubuntu 22.04 не читал имя
# из PEP 621-метаданных ядра и отбрасывал direct-URL (#4940). На Lyrical (#6302) слой убран: pip окружения
# базы - 25.1, метаданные ядра читает, обновлять его незачем.
RUN pip3 install --no-cache-dir \
    "rob-box-dialog-core @ git+https://github.com/krikz/rob_box_dialog_core@v0.7.253"

WORKDIR /ws/src
# ADR-0150 PR-2 (#3687): telegram_node публикует типизированный Utterance
# (rob_box_dialog_msgs) — пакет пришёл из общего образа msgs выше.
COPY src/rob_box_telegram /ws/src/rob_box_telegram

# rob_box_supervisor (ament_python, #5053). Пакет уже exec_depend у
# rob_box_telegram (package.xml, AV-14): face_roster_view.py:17 жёстко
# импортирует rob_box_supervisor.face_roster_tool на старте ноды, а
# handlers/commands.py лениво берёт оттуда ros_people_list для /faces.
# База ros2-zenoh этого пакета не содержит (в отличие от voice-assistant,
# от которого собирается образ supervisor). Паттерн COPY — как в
# docker/sound/supervisor/Dockerfile (package.xml/setup.py/setup.cfg/resource,
# затем исходники). Исходников ядра (src/rob_box_core) здесь нет: pip-установка
# rob-box-dialog-core выше остаётся единственной копией в site-packages,
# colcon её не затирает. rob_box_supervisor_msgs в этот пакет не копируем:
# telegram их не импортирует на старте, а ленивый импорт в supervisor_client
# по-прежнему ловит ImportError (комментарий у SERVICE_EXECUTE).
COPY src/rob_box_supervisor/package.xml /ws/src/rob_box_supervisor/
COPY src/rob_box_supervisor/setup.py   /ws/src/rob_box_supervisor/
COPY src/rob_box_supervisor/setup.cfg  /ws/src/rob_box_supervisor/
COPY src/rob_box_supervisor/resource   /ws/src/rob_box_supervisor/resource
COPY src/rob_box_supervisor/rob_box_supervisor /ws/src/rob_box_supervisor/rob_box_supervisor

# Собираем ROS-хост и пакет, без которого нода не импортируется.
# Ядро уже в site-packages и в --packages-select не входит.
# Lyrical (#6302): узел обязан получить шебанг окружения базы (его даёт обёртка colcon из PATH), иначе
# python-telegram-bot, vosk и ядро диалога ему не видны - проверяем сразу после сборки.
# Там же - что audio_common_msgs из /opt/ros и импортируется интерпретатором окружения, как его импортирует узел:
# без этого пропажа пакета снова видна только по WARN в журнале робота (#6408).
# Рабочий каталог /ws задаётся здесь один раз: второй `WORKDIR /ws` в конце давал тот же пустой слой, и при сборке
# из кеша BuildKit ставил обеим записям истории одно время — digest образа менялся без смены слоёв (#6302).
WORKDIR /ws
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    . /ws/install/setup.sh && \
    colcon build --packages-select rob_box_supervisor rob_box_telegram && \
    rm -rf /ws/log && \
    test "$(ros2 pkg prefix audio_common_msgs)" = "/opt/ros/${ROS_DISTRO}" && \
    python3 -c "from audio_common_msgs.msg import AudioData" && \
    { head -n 1 /ws/install/rob_box_telegram/lib/rob_box_telegram/telegram_node | grep -qxF "#!${VIRTUAL_ENV}/bin/python3" \
        || { echo "telegram_node: шебанг $(head -n 1 /ws/install/rob_box_telegram/lib/rob_box_telegram/telegram_node), нужен окружения ${VIRTUAL_ENV}" >&2; exit 1; }; }
