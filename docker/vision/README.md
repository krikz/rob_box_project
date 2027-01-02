# Vision Pi: контейнеры

Камеры, ускоритель Hailo и лицо робота. Голос, ТАРС, бот Telegram и лента датчиков — на Sound Pi
([docker/sound](../sound/README.md), [ADR-0159](../../docs/adr/0159-sound-pi-third-node-voice-stack-and-sensor-hub.md)),
лидар, моторы, карта и навигация — на Main Pi.

| Сервис | Что делает |
|---|---|
| `zenoh-router` | связывает контейнеры платы между собой и с другими платами |
| `oak-d` | камера OAK-D: цвет, глубина и метки AprilTag перед роботом (`/detections`) |
| `ceiling-camera` | USB-камера в потолок и метки на нём (`/ceiling_tags/seen`) |
| `vision-hailo` | люди и предметы на ускорителе — `/vision/hailo/events`; поза людей — `/perception/poses`, во что они одеты — `/perception/people_looks`, обе выключены ([ADR-0089](../../docs/adr/0089-ai-hat-plus-deployment.md)) |
| `vision-face` | лица: находит и узнаёт, база — `data/faces` ([ADR-0123](../../docs/adr/0123-face-privacy-modes.md)) |
| `led-matrix` | лицо робота на матрице светодиодов |
| `health-agent` | отдаёт сторожу на Sound Pi, какие контейнеры живы |
| `cadvisor`, `promtail` | загрузка плат и журналы (профиль `monitoring`) |
| `ollama` | местная модель для векторов памяти, сама не запускается (профиль `ai`) |

## Настройки

- Модели зрения и пороги — `config/hailo_models.yaml`; какие модели включены — `.env`
  ([ADR-0120](../../docs/adr/0120-vision-face-env-namespace-alignment.md) §8). Там же ночное зрение, `NIGHT_SIGHT`
  ([замер](../../docs/research/2027-01-01-night-sight.md)). Что сделано, но выключено, и в каком порядке включать —
  [новые чувства](../../docs/runbooks/new-senses.md).
- Ключи — `.env.secrets`, в репозитории его нет.
- Модели `.hef` кладёт на плату ресурсный пак при выкатке
  ([ADR-0125](../../docs/adr/0125-resource-pack-host-delivery-seam.md)).

## Запуск

Стек ставит выкатка, `L-Deploy and Verify.yml`. Руками, на плате, в `~/rob_box_project/docker/vision`:

```bash
docker compose ps                       # что запущено
docker compose logs -f vision-hailo     # журнал сервиса
docker compose up -d                    # поднять то, что стоит; сеть не нужна
```

Команд `ros2` на самой плате нет, только в контейнере и только через `ros_tool.sh`
([ADR-0179](../../docs/adr/0179-zenoh-router-expr-id-fix-own-image.md) §2):
`docker exec oak-d /ros_scripts/ros_tool.sh ros2 topic list`.
Если стек поднялся не весь — [разбор холодного старта](../../docs/runbooks/vision-pi-cold-start.md).
