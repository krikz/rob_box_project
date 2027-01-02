# rob_box_animations — лицо робота

Процедурное LED-лицо Rob Box (ADR-0150 §5.5, PR-3a #3689): сцены рисуются в
реальном времени: 25 к/с, пока звучит голос — 50, PNG-кадров нет.

```
rob_box_animations/
├── rob_box_animations/
│   ├── face/                 # сцены: face.py (глаз, рот, палитра 0..25, ток), shapes.py (формы глаз и рта),
│   │                         # layout.py (раскладка ровера), states.py (SCENES), voice.py (голос наперёд: губы,
│   │                         # фразы, ударения), talk.py (игра глаз под голос),
│   │                         # effects.py (фон/импульсы на полотне), eye_effects.py (цветы, сердца, слёзы),
│   │                         # vehicles.py (экстренные, езда), scene.py (Scene.frame), sides.py (тест-кадр)
│   ├── face_director.py      # что показать: речь, запрос, музыка, покой, сон (чистый Python)
│   ├── face_sound.py         # куски огибающей -> линия голоса, уровни музыки -> столбики эквалайзера
│   └── face_node.py          # ROS-нода: 25/50 Гц -> /panel_image
├── scripts/face_node.py      # точка входа ros2 run
├── launch/face_led_matrix.launch.py   # драйвер + композитор ros2leds + face_node
└── docs/ANIMATIONS.md        # галерея сцен
```

Общие эффекты — в сабмодуле ros2leds, пакет `led_matrix_effects` (чистый numpy): полотно и кадр по группам,
фоны (радуга, огонь, матрица; плазма и дождь — привязка лица, класса в пакете нет),
импульсы (slash, glitch, boot, power_down), спецсигналы (маяки, стробы,
узоры полиции и дорожных работ), темы задних фар (`lamps.THEMES`), уровни и ток ленты (`Strip`). Здесь —
глаза, губы, сцены и DSL лица, раскладка ровера и то, что знает про диалог.

## Где и как работает

Контейнер `led-matrix` на Vision Pi (решение В14): `start_led_matrix.sh`
запускает `face_led_matrix.launch.py`. Параметры — `docker/vision/config/led_matrix/face_node.yaml`
(том `/config/led_matrix/`): `fps`, `voice_fps`, `lead_ms` (на столько голос и такт читаются раньше часов:
кадр идёт до светодиодов ~60 мс), `thinking_design`, `idle_bored_every_s`,
`voice_timeout_s`, `test_pattern`,
калибровка DOA `doa_front_deg`/`doa_ccw`, `rear_theme`.

| Вход | Что делает |
|---|---|
| `/voice/speech/envelope` | губы и игра глаз по огибающей голоса: громкость и гласная (`vowel_hint`). Шлют `tts_node` и рация (`sound_node`, `speech_id` начинается с `radio`): говорит человек, и лицо от него просыпается |
| `/voice/speech/event` | «говорит», пока звучит реплика любого агента (`started` … `finished`, хвост 0,6 с между репликами); `cancelled` — рот закрыт сразу |
| `/audio/direction` + `/audio/vad` | взгляд на говорящего, пока VAD слышит речь (+ 8 с), если лица его не видно |
| `/avatar/head_pose` | взгляд за головой оператора в шлеме, важнее говорящего; тишина 1,5 с — отпускает. Радианы: `z` — влево, `y` — вниз |
| `/voice/music/state` | сцена музыки по темпу; кивок в долю: `dj.beat_at` — когда слышна первая доля, дальше по `dj.bpm`, у записи — по списку `dj.beats_ms`; хор — губы по `dj.choir_levels` и `dj.choir_vowels` |
| `/voice/music/levels` | столбики эквалайзера: `UInt8MultiArray`, 8 полос от баса к верхам, 0 — −54 дБ, 255 — −6 дБ |
| `/voice/expression/request` | `ExpressionRequest` (эмоция/жест; `face_json` — PR-3c) |
| `/voice/expression/event` (публикует) | `ExpressionEvent{executor=face}`: `started` или `skipped{unknown_scene}` на каждый запрос с эмоцией/жестом |
| `~/scene` | отладка: `ros2 topic pub --once /face_node/scene std_msgs/msg/String "{data: 'happy:5'}"` |
| `/voice/stt/utterance` | реплика с микрофона будит; чат — нет |
| `/vision/hailo/events` | лицо или человек в кадре будит; трое людей с одним `stamp` — тема компании (#6099); на ближнее лицо робот смотрит: в разговоре — не отрываясь, молча — шесть секунд из десяти. Портрет и манекен за десять минут надоедают |
| `/vision/frame_clear` | кадр прогнан и пуст (#3780 C); не детекция |

Выход — `/panel_image` (`sensor_msgs/Image` rgb8, `frame_id` = логическая
группа), только изменившиеся панели и все раз в секунду. Раз в 10 с в логе
`face.metrics … fps=… render_ms_avg=… face.peak_ma=…`.

Тест-кадр сторон: `test_pattern: true` в `face_node.yaml` и `docker restart
led-matrix` — во рту стрелка вправо (на левую фару робота), на фарах `L1`,
`R2` (перед), `L3`, `R4` (зад).

## Тесты

```bash
cd src/rob_box_animations && python -m pytest test -v      # директор и нода (ROS-заглушки)
python -m pytest tests/unit/docker/test_animation_assets.py  # рендер всех сцен, детерминизм, ток, раскладка
```
