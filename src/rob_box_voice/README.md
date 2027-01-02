# rob_box_voice — слух и голос робота

Узлы работают на Sound Pi в контейнере `voice-assistant`, их поднимает
`docker/sound/config/voice_assistant/voice_assistant_headless.launch.py`. Путь фразы от микрофона до динамика, топики и
строки журнала — [«Диалог v2 целиком»](../../docs/architecture/dialog-v2-overview.md). Здесь — что лежит в пакете,
как выбирается распознаватель и голос и как добавить новый голос.

## Узлы

| Узел | Что делает |
|---|---|
| `audio_node` | берёт звук с ReSpeaker, режет на фразы, сообщает направление на звук |
| `stt_node` | превращает фразу в текст; звук из шлема отдаёт ТАРС, а не роботу |
| `speaker_id_node` | узнаёт, кто говорит, по голосу |
| `ear_node` | говорит, что, откуда и насколько громко звучит вокруг: [насколько точно](../../docs/research/2026-12-31-where-is-the-sound.md), [какие звуки знает](../../docs/dialog/sound_tags.md); приносит `stt_node` [обычный голос, которого не заметила плата](../../docs/dialog/far_speech.md). Включает `EAR_ENABLED` |
| `dialog_node` | связывает ядро диалога с ROS; сами решения — в `rob_box_dialog` |
| `tts_node` | единственный, кто говорит: очередь реплик, выбор голоса, звук, события речи |
| `sound_node` | звуковые эффекты |
| `led_node` | кольцо светодиодов на ReSpeaker |
| `command_node` | исполняет «стой» и поездки, которые решил диалог |

Ядро диалога (`rob_box_dialog`, `rob_box_dialog_host`, `rob_box_llm`, `rob_box_music`…) — отдельный репозиторий
[krikz/rob_box_dialog_core](https://github.com/krikz/rob_box_dialog_core); образ ставит его по тегу.

## Распознавание

Порядок — параметр `stt_provider_chain`: `yandex → gigaam → minimax → vosk`. Причины —
[ADR-0124](../../docs/adr/0124-stt-provider-chain-priority.md).

- `gigaam` — своё распознавание на плате (`core/own_stt.py`), без сети и денег. Ту же фразу оно разбирает рядом с облаком и
  сравнивает ответы на плате. В `👂 [own-pair]` — числа, не слова. При отказе Яндекса можно взять уже начатый разбор.
  [Что измеряем и чего не знаем](../../docs/dialog/own_stt.md).
- Vosk всегда последний: на случай, если модель `gigaam` на плату не встала.
- Не ответил или отказал — фразу читает следующий, а отказавшего какое-то время пропускают: после сбоя сети 30 с, потом
  120 и 300, если дело в ключе или деньгах — 5, 15 и 30 минут. Успешный ответ снимает отметку. Список лежит в
  `/data/stt_provider_state.json`, рестарт его не стирает.
- Пустой ответ — не отказ: Yandex честно не услышал речи, второго мнения не спрашивают (`stt_fallback_on_empty`).
- В журнале видно, кто ответил: `[stt_attempt] yandex:ok(450ms) -> accepted '…'`.

## Голос

Порядок — параметр `provider` (он первый): на роботе `minimax → yandex → silero`. Silero — на плате, без сети, всегда
последний. **Химера** — свой движок (`/opt/chimera`), звучит только по просьбе, запасной не бывает
([ADR-0175](../../docs/adr/0175-chimera-audio-integration.md)): «говори химерой» — голос робота, пока не попросят «говори
нормально»; «скажи химерой …», «расскажи химерой сказку» — одна просьба, голос робота прежний.

- Голоса и их имена — `rob_box_dialog_host/tts_voice_registry.py` в ядре. Выбранный голос переживает рестарт
  (`/data/tts_voice_state.json`); у ТАРС свой.
- Отказ облака: 30 с, потом 120, потом 300 с без него; ключ или деньги — сразу 300 с. На реплику облаку даётся
  `cloud_tts_budget_s` (8 с) и время самой реплики.
- Кто звучит на самом деле — топик `/voice/tts/provider_state`.
- Первый звук не ждёт конца синтеза: MiniMax идёт потоком (`core/tts_stream.py`), Химера — по мере счёта, Yandex — по
  предложениям (`core/tts_pieces.py`).
- Повторы звучат с диска. Реплику до 120 знаков, которую MiniMax договорил до конца, робот в следующий раз берёт
  готовой: сразу, без сети и своим голосом (`core/phrase_store.py`; до 1000 реплик в `TTS_CACHE_DIR`, на роботе это
  `docker/sound/cache/tts`). В журнале — `💾 Готовая реплика`. Фраза записалась с ошибкой — сотрите файлы, робот
  синтезирует её заново.
- Соединение с MiniMax не остывает: раз в 80 с узел шлёт лёгкий запрос (`core/minimax_warmup.py`). Туннель площадки
  занят большой загрузкой — новое соединение встаёт дольше 4 с, а столько мы ждём первый звук, и отвечал бы Яндекс. В
  журнале — `💓 пульс MiniMax 2.6 с`: по этим строкам видно, когда туннель был занят.
- Диалог отдаёт голый текст, а числа словами, паузы и ударения готовит адаптер под свой сервис
  ([ADR-0160](../../docs/adr/0160-speech-rendering-plain-text-sink-renderer-provider-adapter.md)).

### Скорость, высота, громкость

Меняют тулы `set_speed`, `set_pitch`, `set_volume` или `ros2 param set /tts_node …`. Скорость и высота есть не у всех,
таблица — `tts_prosody.py`; если голос этого не умеет, робот так и говорит.

| Голос | Скорость | Высота |
|---|---|---|
| MiniMax | `minimax_speed`, 0,5–2,0 | `pitch_shift` |
| Yandex | `yandex_speed` | только в режиме «бурундука» (`chipmunk_mode`) |
| Silero, Химера | нет | только в режиме «бурундука» |

### Как добавить голосовой сервис

1. Адаптер — `rob_box_voice/tts_providers/<имя>.py`, наследник `BaseTTSProvider` (`rob_box_llm/tts_provider_base.py` в
   ядре). В `capabilities()` — только то, что сервис правда умеет; остальное доделывает `prepare()`. Образец без сети —
   `silero.py`, с сетью — `yandex.py`.
2. Голоса — `PROVIDER_VOICES`, `DEFAULT_VOICES` и `VOICE_METADATA` в `tts_voice_registry.py` ядра. Если голос только по
   просьбе — ещё `ON_REQUEST_PROVIDERS`.
3. `tts_node.py`: создать адаптер, развилка `_synthesize_by_adapter`, строка в `_LIVE_VOICE_PARAMS`; нужен запасным —
   `_default_provider_chain`.
4. Скорость и высота — строка в `tts_prosody.py`; параметры — `docker/sound/config/voice_assistant/tts_node.yaml`;
   ключ — `docker/sound/.env.secrets.template`.
5. Отказ сервиса — исключение, а не тишина: по нему реплику читает следующий голос.

## Настройка

- Параметры — по файлу на узел в `docker/sound/config/voice_assistant/`; в пакете их нет ([почему](config/README.md)).
- Ключи (`YANDEX_API_KEY`, `MINIMAX_API_KEY`, `DEEPSEEK_API_KEY`…) — `docker/sound/.env.secrets`, шаблон рядом.

## Проверить

```bash
# на Sound Pi
docker logs -f voice-assistant
docker exec voice-assistant /ros_scripts/ros_tool.sh -t 10 ros2 topic echo --once /voice/tts/provider_state
docker exec voice-assistant cat /data/stt_provider_state.json

# тесты пакета на ПК: нужны pytest и ядро той версии, что в docker/sound/voice_assistant/Dockerfile
cd src/rob_box_voice && python -m pytest test/unit
```

Микрофон не виден — раздел «ReSpeaker не найден» в [docker/sound/README.md](../../docker/sound/README.md).
