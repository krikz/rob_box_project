# rob_box_telegram

Телеграм-бот оператора: чат с роботом, снимки с камер, пульт движения, рация. Одна нода — `telegram_node`, работает
на Sound Pi (ADR-0159 PR-7; раньше на Vision Pi).

LLM в боте нет: текст из чата уходит диалогу (`dialog_node`, телеграм-агент, ADR-0150 PR-12a), ответ возвращается в
тот же чат.

## Кто исполняет команду

| Исполняет | Команды |
|---|---|
| Бот | `/photo`, `/photo_up`, `/photo_depth`, `/photo_map`, `/control` (пульт движения), `/say`, `/playvoice`, `/radio`, `/faces`, `/face`, `/avatar`, `/start`, `/help`, `/menu`, `/myid` |
| Диалог (`dialog_node`) | обычный текст и голосовые, `/status`, `/goto`, `/waypoints`, `/stop`, `/pose`, `/volume`, `/animation`, `/sound`, `/map`, `/stopmusic`, `/clear`, кнопки «Статус», «Позиция», «Вейпоинты», «Стоп навиг.», «Громкость» — бот пересылает их текстом, ответ приходит в чат |
| Супервизор-агент | `/cmd`; после `/operator on` — весь свободный текст чата |

Подсказки команд в приложении Telegram — `command_menu.py`.

Снимок можно попросить и словами: «пришли фото», «покажи, что видишь», «съезди в столовую и пришли фото», «когда
кто-нибудь придёт, пришли фото» — это тул диалога `camera_photo`
([ADR-0182](../../docs/adr/0182-later-deeds.md), пункты 20 и 21). Попросили робота вслух («сфотографируй нас») — снимок
приходит хозяину, в чат `HEALTH_ALERT_CHAT_ID`, а робот говорит, дошёл ли он. «Покажи карту», «пришли карту» — тот же тул с
камерой `map`: карту, которую построил робот, бот рисует из той же решётки, что `/photo_map`; тул зовёт код, модель не зовётся.
«Где ты на карте?» — та же карта: где робот, тул узнаёт у tf (`map ← base_footprint`) и передаёт в `id` снимка (`map:x:y:курс`),
бот ставит красную точку со стрелкой курса. Позы нет, робот вне карты или карта повёрнута — карта без точки.

`/stop`, «Стоп навиг.», `/stopmusic` и `/clear` уходят не строкой команды, а словами, которые диалог узнаёт кодом, без
модели (`chat_refs.py`, #7002, #7034): `/stop` останавливает движение и музыку, кнопка — только движение, `/stopmusic` —
только музыку, `/clear` начинает разговор этого чата заново. Остальные команды диалога уходят строкой (`/status`),
их разбирает модель.

На команду, которой нет, бот в личке отвечает «Команды /… нет. Список — /help»; в группе молчит: она может быть
обращена к другому боту.

## Топики

### Публикует

| Топик | Тип | Что |
|---|---|---|
| `/voice/stt/utterance` | `rob_box_dialog_msgs/Utterance` | Текст, распознанные голосовые и команды диалогу |
| `/dialog/chat/stop` | `std_msgs/String` | «Стоп» этого чата: ход, озвучка, маршрут и поездка |
| `/cmd_vel_web` | `geometry_msgs/Twist` | Кнопки пульта (приоритет 50 в twist_mux) |
| `/voice/speech/request` | `rob_box_dialog_msgs/SpeechRequest` | Реплика вслух: `/say`, `/playvoice` |
| `/avatar/voice_in` | `audio_common_msgs/AudioData` | Рация: голос оператора в динамик |
| `/voice/sound/stop` | `std_msgs/String` | Конец передачи рации |
| `/avatar/command` | `std_msgs/String` | Команды супервизор-агенту |

### Подписан

| Топик | Тип | Что |
|---|---|---|
| `/dialog/output` | `rob_box_dialog_msgs/DialogOutput` | Ответы телеграм-агента в чат; песня, готовая по просьбе из чата |
| `/voice/speech/event` | `rob_box_dialog_msgs/SpeechEvent` | Итог `/say`: прозвучало или нет |
| `/avatar/command_result` | `std_msgs/String` | Ответ супервизор-агента |
| `/battery/notice` | `std_msgs/String` | Робот сам пишет, что садится батарея, — в чат `HEALTH_ALERT_CHAT_ID` |
| `/teleop_lock`, `/joystick_lock` | `std_msgs/Bool` | Занят ли руль — подписка, только пока жмут кнопки пульта или спрашивают `/avatar` |
| `/rtabmap/grid_prob_map` | `nav_msgs/OccupancyGrid` | Карта для `/photo_map` |
| `camera_topic`, `camera_depth_topic`, `camera_up_topic` | `sensor_msgs/CompressedImage` | Кадры — подписка только на время запроса фото |

Сервисы: `/perception/people` и `/perception/observe/clip` (лица и клипы, Vision Pi).

## Ход в чате: индикатор, «стоп», цитата

Текст из чата уходит диалогу в `/voice/stt/utterance` (`rob_box_dialog_msgs/Utterance`, `source=telegram`), ответ
приходит в `/dialog/output` (`rob_box_dialog_msgs/DialogOutput`). Пока ход идёт, чат показывает индикатор
(`chat_sender.py`): «печатает», подписи шагов, кнопку «стоп». Договор с хостом диалога о ссылке на сообщение,
конце хода и кнопке «стоп» — `chat_refs.py` (#4243, ADR-0160 §2.4):

| Что | Где |
|---|---|
| ссылка на сообщение человека `tg:<chat_id>:<message_id>` | `Utterance.utterance_id` → `DialogOutput.speech_id` |
| конец хода | `DialogOutput kind=turn_end`, текст пуст |
| просьба «стоп» | `std_msgs/String` `telegram:<chat_id>` в `/dialog/chat/stop` |
| ответ на «стоп» | `DialogOutput kind=stopped`, фраза кода |
| вопрос о маршруте | `DialogOutput kind=ask`, точки и «Поехали?» |
| снимок | `DialogOutput kind=photo`, `{"id", "caption", "kind"}`; картинку бот берёт сам: лицо — у владельца лиц, предмет карты (`kind=map_item`) — у слоя карты, живой кадр (`kind=camera`) — со своей подписки, как `/photo`, а «камера» `map` — карта из решётки RTAB-Map, как `/photo_map` (`camera_photo.py`, `map_image.py`) |
| песня файлом | `DialogOutput kind=song`, `{"id", "title"}`; файл и слова (подписью к нему) — в кэше музыки `/data/music_library` (`song_file.py`, #5542) |

Кнопка «стоп» снимает всё, что начал этот чат: ход, озвучку вслух, маршрут, и останавливает робота, если его вёз
этот чат. Прочее начатое действие (удаление точки, отправку музыки) робот доделает и скажет об этом. «Стоп»
словами («стоп», «стой», а также `/stop` и «Стоп навиг.») снимает то же самое и останавливает робота, кто бы его
ни вёз. Чужой стоп («Робот, стой» голосом, «СТОП» мостика) гасит и маршрут чата (#3868).

Маршрут из нескольких точек по просьбе из чата сразу не начинается. Приходит вопрос: «Маршрут: столовая, потом
аудитория 101. Поехали?», под ним кнопки «▶️ Поехали» и «✖️ Отменить» (`route_ask.py`). Кнопка шлёт диалогу слова
«поехали» или «отмена» — их можно написать и самому. Ответа робот ждёт пять минут, следующая реплика и «стоп»
вопрос снимают. После «Поехали» под вопросом остаётся «⏹ Стоп»: дорога длиннее индикатора хода.

Ответ уходит цитатой на сообщение человека, когда без неё непонятно, на что он: в группе всегда, в личном чате —
если после вопроса человек написал что-то ещё. Сообщение «Клод …» — координатору: хода оно не начинает, и
индикатор на него не включается.

Индикатор появляется, если ход длится дольше трёх секунд: сообщение с подписью шага и кнопкой «⏹ Стоп» под ним,
перед ответом оно удаляется. Так и в группе, и в личном чате. Черновик Bot API с родной кнопкой «стоп»
(`sendMessageDraft`, `can_stop`) выключен: её показывают не все приложения. Включить для личных чатов —
`TELEGRAM_DRAFT_INDICATOR=1` в окружении бота.

## Пульт движения

Одно нажатие — одна команда скорости, через `move_duration` секунд бот шлёт «стоп». Скорости кнопок — таблица
`MOVE_VELOCITIES` в `keyboard_layouts.py` (до 0,2 м/с и 0,4 рад/с); `max_linear_speed` и `max_angular_speed` могут их
только уменьшить. Больше 0,5 с в `move_duration` не действует: контроллер колёс сам тормозит без новых команд
(`cmd_vel_timeout` в `docker/main/config/controllers/controller_manager.yaml`).

Рулит человек в шлеме или включён пульт — робот на кнопку не поедет: `twist_mux` её глушит ([ADR-0081][0081]). Бот
это знает (`wheel.py`) и отвечает «Сейчас рулит человек в шлеме», а не «поехал». `/avatar` говорит, кто рулит сейчас.
Права на руль бот не просит.

## Рация

`/radio on` — голосовые из этого чата звучат из динамика робота голосом человека, `/radio off` — снова
распознаются. Запись уходит в `/avatar/voice_in` кусками по 20 мс в темпе речи (`radio.py`): очередь у `sound_node` —
десять кусков, посланное разом теряется.

## Настройки

Параметры ноды — `docker/sound/config/telegram_bot/telegram_bot.yaml`:

| Параметр | По умолчанию | Что |
|---|---|---|
| `max_linear_speed`, `max_angular_speed` | 0.3 м/с, 0.5 рад/с | Пределы кнопок пульта |
| `move_duration` | 0.5 с | Сколько едет от одного нажатия |
| `camera_topic`, `camera_depth_topic`, `camera_up_topic` | OAK-D, глубина OAK-D, потолочная | Откуда фото |
| `camera_cache_ttl` | 5 с | Кадр старше — не отдавать |
| `camera_wait_s`, `camera_linger_s` | 5 с, 10 с | Сколько ждать первый кадр и держать подписку после запроса |
| `voice_stt_method` | `yandex` | `yandex` (запасной — Vosk на роботе) или `whisper` |
| `voice_stt_language` | `ru-RU` | Язык распознавания |
| `radio_max_duration_s`, `radio_max_bytes`, `radio_chunk_ms` | 30 с, 5 МиБ, 20 мс | Пределы рации |
| `metrics_port` | 9101 | Метрики Prometheus |

Переменные окружения — `docker/sound/.env.secrets` на роботе:

| Переменная | Что |
|---|---|
| `TELEGRAM_BOT_TOKEN` | Токен бота из BotFather; без него бот не запускается |
| `TELEGRAM_ALLOWED_USERS` | Разрешённые **chat ID** через запятую (свой покажет `/myid`); пусто — бот отказывает всем |
| `YANDEX_API_KEY`, `YANDEX_FOLDER_ID` | Распознавание голосовых |
| `WHISPER_URL`, `WHISPER_API_KEY` | Распознавание при `voice_stt_method: whisper` |
| `VOSK_MODEL_PATH` | Запасная модель, по умолчанию `/models/vosk-model-small-ru-0.22` |
| `TELEGRAM_RICH_MESSAGES` | `0` — слать ответы без «богатой» разметки |
| `TELEGRAM_DRAFT_INDICATOR` | `1` — черновик с родной кнопкой «стоп» в личных чатах |

## Запуск

Контейнер `telegram-bot` на Sound Pi, сервис в `docker/sound/docker-compose.yaml`:

```bash
docker logs telegram-bot -f

# из каталога репозитория на Sound Pi
docker compose -f docker/sound/docker-compose.yaml restart telegram-bot
```

Один токен — один работающий бот: второй экземпляр с тем же токеном получает от Telegram `409 Conflict`.

## Зависимости

- `python-telegram-bot` 21.x (async API);
- пакеты репозитория `rob_box_dialog_msgs`, `rob_box_perception_msgs`, `rob_box_supervisor`;
- ядро диалога `rob_box_core` / `rob_box_dialog` (pip, пин — `docker/sound/telegram_bot/Dockerfile`).

[0081]: ../../docs/adr/0081-teleop-floor-twist-mux-bridge.md
