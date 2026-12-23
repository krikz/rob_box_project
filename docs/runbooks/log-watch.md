# Смотритель логов: режим «вхолостую» (#4033)

Раз в сутки читает из Loki (`http://192.168.2.122:3100`, только чтение) строки `voice-assistant`, гонит их через детекторы
`scripts/dialog/turn_failures.py` и считает вердикты: «робот глух» (с разбивкой `stt_rejected/stt_error/no_wake`) и
«ход без речи» (с причиной). Ничего не включает на роботе. В сводке только счётчики и коды, текстов реплик нет.
Пустое окно сводка называет «событий нет», а не «0 сбоев».

## Вручную

```bash
python -X utf8 scripts/observability/log_watch.py                  # последние 24 ч, сводка текстом
python -X utf8 scripts/observability/log_watch.py --hours 6 --json /tmp/log_watch.json
python -X utf8 scripts/observability/log_watch.py --lines-file x.log   # без Loki, из выгрузки
```

Нужен доступ к `192.168.2.122:3100` (сеть площадки). Выгрузка за сутки идёт окнами по 6 ч (иначе Loki отвечает 429)
и занимает минуты. Адрес Loki — `--loki-url` или `LOKI_URL`.

`--send-tg` отправляет текст через `scripts/robot_dev/tgsend.sh` (бот робота). По умолчанию выключен, включать только
по слову товарища Шифу.

## Раз в сутки на хосте студии (поставлено 23.12)

С 22.12 копии ядра диалога в монорепо нет (#4932, #6858), а детекторы берут его таблицы (`rob_box_dialog.knowledge`):
без пакета ядра скрипт падает на импорте. Поэтому смотритель идёт в своём venv с ядром по пину из Dockerfile голоса —
тем же `scripts/testing/install_dialog_core.sh`, что в CI. Пин сменился — ядро переставляется само.

Хост студии всегда включён и видит Loki katana. Таймер — 06:00 UTC, вхолостую (в Telegram не шлём):

```bash
UNIT_DIR=~/.config/systemd/user
for unit in log-watch.service log-watch.timer; do
    sed "s#@REPO_ROOT@#$HOME/hermes-share/rob_box_project#g" docker/studio/$unit > $UNIT_DIR/$unit
done
systemctl --user daemon-reload && systemctl --user enable --now log-watch.timer
systemctl --user start log-watch.service      # прогон сейчас
```

Итоги — вне репо, `~/log-watcher/`: `json/<дата>.json` (счётчики), `journal/` (кейсы, только коды), `daily.log`.
Обёртка — `scripts/observability/log_watch_daily.sh` (`LOG_WATCH_DIR`, `LOG_WATCH_VENV`, `LOG_WATCH_HOURS`).

Неделя вхолостую — до 30.12: по накопленным JSON решить, какой порог `stt_error >= 2` годится как сигнал, и только
тогда добавлять `--send-tg` (по слову товарища Шифу).

Вручную на своей машине — так же в venv: `python3 -m venv .venv && . .venv/bin/activate &&
scripts/testing/install_dialog_core.sh`.

Границы: смотрит только контейнер `voice-assistant`; события музыки (`mcp_server`) в Loki-запрос не входят, поэтому
пустой STT под играющей музыкой может засчитаться в «глух» (завышение, а не пропуск).

## Кейсы (шаг 2а, #4033)

``--cases`` вместо сухих счётчиков собирает кейсы: серия сбоя хода (глух или ход без речи, с причиной и
длительностью), странное распознавание (код: каких слов команды не хватило, сколько лишних слов и какие слова команды услышаны; сырых слов фразы в коде нет) и
непокрытая ситуация (тул вне среза, ``tool_not_available``). Одинаковые кейсы схлопываются по сигнатуре
(sha1 от вида, кода и источника) в частоту и первое/последнее время.

Журнал пишется вне репо, в репо не коммитится:

```bash
python -X utf8 scripts/observability/log_watch.py --cases --hours 6 --journal-dir
python -X utf8 scripts/observability/log_watch.py --cases --min-count 3 --journal-dir /tmp/log_watch_journal
```

По умолчанию журнал — ``~/.local/state/rob_box_log_watch/`` (markdown и JSON, только счётчики и коды). Полную
фразу смотритель пишет только в ``--private-dir`` и только если в окне есть пометка харнесса ``🧪 [e2e]``:
реплики людей мастерской туда не попадают. Без ``--cases`` поведение прежнее.
