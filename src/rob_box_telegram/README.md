# rob_box_telegram

Telegram-интерфейс оператора для Rob Box: управление роботом, просмотр камер, голосовые сообщения и выполнение MCP-команд через Telegram-бот.

## Описание

Пакет реализует Telegram-бота, работающего на Sound Pi (с ADR-0159 PR-7; раньше на Vision Pi), который соединяет Telegram Bot API с ROS 2 топиками. Оператор может отправлять текстовые команды, получать снимки с камер, запрашивать статус системы и управлять роботом движением через чат. Бот поддерживает LLM-диалог через MCP инструменты.

## Ноды

| Нода | Назначение |
|------|-----------|
| `telegram_node` | Главная нода: Telegram Bot API ↔ ROS 2 мост |
| `mcp_bridge` | Вспомогательный компонент: выполнение MCP tool calls с таймаутом |

## Топики

### Подписывается

| Топик | Тип | Описание |
|-------|-----|---------|
| `/camera/camera/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | Фронтальная камера OAK-D |
| `/camera/camera/depth/image_rect_raw/compressedDepth` | `sensor_msgs/CompressedImage` | Карта глубины OAK-D |
| `/ceiling_camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | Потолочная USB-камера |
| `/rtabmap/grid_prob_map` | `nav_msgs/OccupancyGrid` | 2D SLAM карта |
| `/mcp/result` | `std_msgs/String` | Результаты выполнения MCP инструментов |
| `/mcp/tools` | `std_msgs/String` | Список доступных MCP инструментов |

### Публикует

| Топик | Тип | Описание |
|-------|-----|---------|
| `/voice/speech/request` | `rob_box_dialog_msgs/SpeechRequest` | Реплика вслух (`/say`, агент `telegram`); итог - `SpeechEvent` |
| `/cmd_vel_web` | `geometry_msgs/Twist` | Команды движения (приоритет 50 в twist-mux) |
| `/mcp/execute` | `std_msgs/String` | Запросы на выполнение MCP инструментов |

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

Ответ уходит цитатой на сообщение человека, когда без неё непонятно, на что он: в группе всегда, в личном чате —
если после вопроса человек написал что-то ещё. Сообщение «Клод …» — координатору: хода оно не начинает, и
индикатор на него не включается.

Индикатор появляется, если ход длится дольше трёх секунд: сообщение с подписью шага и кнопкой «⏹ Стоп» под ним,
перед ответом оно удаляется. Так и в группе, и в личном чате. Черновик Bot API с родной кнопкой «стоп»
(`sendMessageDraft`, `can_stop`) выключен: её показывают не все приложения. Включить для личных чатов —
`TELEGRAM_DRAFT_INDICATOR=1` в окружении бота.

## Параметры

| Параметр | По умолчанию | Описание |
|----------|-------------|---------|
| `TELEGRAM_BOT_TOKEN` | *(env var)* | Токен бота из BotFather |
| `TELEGRAM_ALLOWED_USERS` | *(env var)* | Список разрешённых Telegram user_id через запятую |

## Запуск

Запускается в Docker контейнере `telegram-bot` на Sound Pi:

```bash
# Статус
docker logs telegram-bot -f

# Перезапуск
docker compose -f docker/vision/docker-compose.yaml restart telegram-bot
```

Токен бота задаётся через переменную окружения `TELEGRAM_BOT_TOKEN` в файле `docker/vision/.env`.

## Зависимости

- `python-telegram-bot >= 20.0` (async API)
- `rob_box_mcp_tools` (MCP инструменты для выполнения команд)
- Sound Pi: `zenoh-router-sound` должен быть запущен до старта ноды
