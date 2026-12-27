# Sound Pi (docker/sound)

Третий узел робота, `10.1.1.12` (eth0) / `10.1.1.22` (wlan0). ADR-0159. Здесь ReSpeaker (микрофон, колонки,
LED-кольцо) и TTL-USB конвертер сенсорного хаба.

| Сервис | Профиль | Откуда |
|---|---|---|
| `zenoh-router` (`zenoh-router-sound`) | — | общий шаблон из `../common`; `connect` на Main и на Vision (вариант Б) |
| `voice-assistant`, `supercollider` | — | перенесены из `docker/vision` (`voice-action-server` удалён в ADR-0150 PR-7c ч.4в) |
| `supervisor` (`avatar-supervisor`, ТАРС) | — | перенесён из `docker/vision` (ADR-0159 В8): пишет в тот же `data/voice/harness_voice.db`, что и `voice-assistant` |
| `avatar-arbiter` | — | волна 2 (PR-7, В9, решение Шифу 20.10): образ `supervisor`, скрипт `docker/sound/scripts/supervisor/start_arbiter.sh` рядом со `start_supervisor.sh` |
| ~~`quest`~~ | — | с 15.12.2026 не здесь: WebXR-консоль Meta Quest — сервис площадки, `docker/site/compose.site.yaml` (ADR-0178 Э3, #5848). Её образ и скрипт запуска с 21.12.2026 тоже там: `docker/site/quest/` и `docker/site/quest/scripts/start_quest.sh` |
| `telegram-bot` | — | волна 2: операторский Telegram-интерфейс, метрики `:9101`; список лиц — у владельца `/perception/people` на Vision Pi (#3655), диск не монтируется |
| `sensor-bridge` | `sensors` | образ `perception`, нода `perception_bridge`; на роботе деплой поднимает его всегда, плату (`/dev/sensor_hub`) мост ждёт сам и переживает её перетыкание |
| `cadvisor`, `promtail` | `monitoring` | как на Vision, лейбл `host: sound-pi` |

- Адреса узла — `ZENOH_LISTEN_IP`, `ZENOH_CONNECT_ENDPOINTS`, `OLLAMA_HOST_URL` (дефолты в compose, переопределение в `.env`).
- Секреты: `cp .env.secrets.template .env.secrets` (ключи голосового стека и Telegram-токены: `telegram-bot` живёт здесь с PR-7).
- Данные состояния (`data/voice`, `cache/tts`) в git не лежат; на робота их переносит cutover (ADR-0159 §3.5).
- Каталоги сборки образов (`voice_base`, `voice_assistant`, `supercollider`, `supervisor`, `quest`, `telegram_bot`) лежат здесь.
- Quest: адрес для шлема — `10.1.1.12` (DNS `quest.rob_box.local` на роутере должен указывать на него — переключает Шифу); при пустом `quest-certs` сертификат создаётся заново.
- Проверка: `cd docker/sound && docker compose --profile sensors --profile monitoring config`.

## Voice Assistant Service

### Возможности

- **Распознавание речи** (Yandex STT)
- **Синтез речи** (Yandex TTS, voice "anton")
- **LLM диалог** (DeepSeek API)
- **12× RGB LED индикация** (ReSpeaker встроенные LED)
- **LED матрица анимации** (интеграция с rob_box_animations)
- **Звуковые эффекты** (sound_pack)
- **Управление роботом** (ROS2 команды через LLM)

### ROS2 Nodes в контейнере

- `audio_node` - Захват аудио, VAD, DoA
- `led_node` - Управление 12 RGB LED ReSpeaker
- `stt_node` - Speech-to-Text (Yandex Cloud)
- `tts_node` - Text-to-Speech (Yandex Cloud)
- `dialogue_node` - LLM диалог (DeepSeek)
- `sound_node` - Звуковые эффекты
- `command_node` - Парсинг и выполнение команд
- `voice_animation_player` - Проигрывание анимаций на LED матрице

### Конфигурация

**Основной конфиг (docker-деплой):** `config/voice_assistant/<node>.yaml`
(per-node файлы, issue #1004 / ADR-0004). Монтируются в
`/config/voice_assistant` и читаются launch через `config_dir:=`.
Монолитного `voice_assistant.yaml` больше нет — вложенные секции создавали
dotted-имена, которые ноды не читали.

```yaml
# config/voice_assistant/audio_node.yaml
audio_node:
  ros__parameters:
    device_name: "ReSpeaker"
    sample_rate: 16000
    vad_threshold: 3.5
```

**Секреты** — не в YAML: ключи (`MINIMAX_API_KEY`, `DEEPSEEK_API_KEY`, `YANDEX_API_KEY`, токены Telegram и др.) узлы
берут из окружения, а compose кладёт их туда из `docker/sound/.env.secrets` (`env_file`). Шаблон —
`.env.secrets.template` (см. начало файла); выкатка проверяет, что файл на плате есть и без заглушек
(`L-Deploy and Verify.yml`, шаг «[Sound Pi] Check .env.secrets»). Файл `secrets.yaml` не читает ни один узел —
его образец убран (#6302, опись уборки §14).

### Требования к железу

- **ReSpeaker Mic Array v2.0** (USB 0x2886:0x0018)
- **Audio device:** ALSA, USB audio class
- **Memory:** 2GB RAM (включая animations)
- **USB bandwidth:** High-speed USB 2.0

## Запуск

### Полный стек (все сервисы)

```bash
cd docker/sound
docker compose up -d
```

### Только voice assistant

```bash
docker compose up -d zenoh-router voice-assistant
```

### Логи

```bash
# Все сервисы
docker compose logs -f

# Только voice assistant
docker compose logs -f voice-assistant

# ReSpeaker устройство
docker exec voice-assistant lsusb | grep 2886
docker exec voice-assistant arecord -l
```

### Остановка

```bash
docker compose down
```

## Разработка

### Пересборка образа

Образы собираются тем же путём, что в CI: `docker/build-manifest.yaml` → `scripts/build/build.py` →
`scripts/build/buildx_build.sh`. Ручной `docker build` в обход манифеста не даёт тех же тегов и аргументов сборки.

```bash
# Из корня репозитория
scripts/build/build.py pi sound                     # все образы Sound
scripts/build/build.py service voice-assistant      # один сервис (Pi ищется сам)
scripts/build/build.py service voice-assistant --platform linux/amd64   # проба на ПК: тег с хвостом -amd64
scripts/build/build.py service voice-assistant --dry-run                # показать BUILD_*, не собирать
```

Тег — `<сервис>-<дистрибутив>-<--docker-tag>`, по умолчанию
`localhost:5000/krikz/rob_box:voice-assistant-lyrical-local`, с `--platform linux/amd64` — `…-lyrical-local-amd64`.
Дистрибутив с #6302 — `lyrical`, для Humble — `--ros-distro humble`. Compose берёт
`voice-assistant-${ROS_DISTRO:-lyrical}-${VOICE_ASSISTANT_TAG:-${IMAGE_TAG}}`. Теги набора пишет CI сборки в
`docker/sound/.image-versions.*` (коммиты `ci: sound SHA tags → …`).

### Тестирование локально

```bash
# Запуск в интерактивном режиме
docker run -it --rm \
  --network host \
  --privileged \
  --device /dev/snd \
  --device /dev/bus/usb \
  -v $(pwd)/config:/config \
  -v $(pwd)/../../sound_pack:/ws/sound_pack:ro \
  localhost:5000/krikz/rob_box:voice-assistant-lyrical-local-amd64 \
  /bin/bash

# Внутри контейнера (точка входа образа уже сделала `source /ws/install/setup.bash`)
ros2 launch rob_box_voice voice_assistant.launch.py
```

### Отладка ReSpeaker

```bash
# Войти в контейнер
docker exec -it voice-assistant bash

# Проверить USB
lsusb | grep 2886

# Проверить audio device
arecord -l | grep ReSpeaker

# Тест аудио записи (5 сек)
arecord -D plughw:CARD=ReSpeaker -f S16_LE -r 16000 -c 1 -d 5 test.wav

# Тест LED (красный цвет)
python3 << EOF
from rob_box_voice.utils.respeaker_interface import ReSpeakerInterface
dev = ReSpeakerInterface()
dev.write('GAMMAVAD_SR', 8.5)
EOF
```

### Мониторинг ROS2 топиков

На хосте Sound Pi ROS нет. Короткие команды запускаются в контейнере через `/ros_scripts/ros_tool.sh`: он сам ставит
окружение ROS и ходит клиентом роутера платы, следов в узлах не оставляет (`docs/development/DOCKER_STANDARDS.md`,
раздел про `ros_tool.sh`). `-t` — остановить через столько секунд.

```bash
# Voice state
docker exec voice-assistant /ros_scripts/ros_tool.sh -t 10 ros2 topic echo /voice/state

# Audio VAD
docker exec voice-assistant /ros_scripts/ros_tool.sh -t 10 ros2 topic echo /audio/vad

# Direction of Arrival
docker exec voice-assistant /ros_scripts/ros_tool.sh -t 10 ros2 topic echo /audio/direction

# События звуков (started → finished | skipped)
docker exec voice-assistant /ros_scripts/ros_tool.sh -t 10 ros2 topic echo /voice/sound/event
```

## Troubleshooting

### ReSpeaker не найден

```bash
# Проверить подключение
lsusb | grep 2886

# Проверить udev rules
cat /etc/udev/rules.d/60-respeaker.rules

# Перезагрузить udev
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### Audio не работает

```bash
# Проверить ALSA devices
aplay -l
arecord -l

# Проверить permissions
groups | grep audio

# Проверить занятость устройства
lsof /dev/snd/*
```

### Память переполняется (OOM)

```bash
# Проверить использование
docker stats voice-assistant

# Уменьшить лимиты в docker-compose.yaml
# mem_limit: 1.5g
# memswap_limit: 2g
```

### Робот раз за разом говорит фразу с одной и той же ошибкой

Сказанное однажды он повторяет с диска, вместе с ошибкой. Сотрите записи — фраза синтезируется заново:

```bash
rm -f cache/tts/*.wav
```

## Дополнительная информация

- **Architecture:** docs/architecture/dialog-v2-overview.md
- **Hardware:** docs/architecture/HARDWARE.md (Sound Pi, ReSpeaker)
- **Package README:** src/rob_box_voice/README.md
