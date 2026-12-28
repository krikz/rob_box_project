# Игорёк на колонке: установка, обновление, диагностика (runbook)

Дата: 2026-11-08, дополнено 2026-12-26. Собрано на двух колонках: `10.1.1.13` (первая, Amlogic) и `10.1.1.141`
(вторая, Unisoc). Вторая в декабре уехала и нам больше недоступна; где ниже назван её адрес — это запись о том, что
на ней проверяли в ноябре.
Рут колонки — отдельный runbook: [yandex-station-root.md](yandex-station-root.md).
Репозиторий хоста — `krikz/rob_box_station` (границы — ADR-0167).

## Что где лежит на колонке

```
/data/opt/python/                 Питон 3.12 armv7 (python-build-standalone, обрезан tools/prune_python.py)
/data/opt/rbx/site/               колёса armv7: openai, httpx, pydantic, anyio, dbus-next, PyYAML
/data/opt/rbx/core/               ядро диалога (файлы из rob_box_project) + scripts/dialogue/.env
/data/opt/rbx/station_host.py     хост: микрофон → VAD → STT → ход ядра → TTS → динамик
/data/opt/rbx/station_setup.py    страница :8080 и Improv по Bluetooth
/data/opt/rbx/settings.json       настройки со страницы: RBX_WAKE, RBX_VOLUME, RBX_LED, RBX_VOICE
/data/opt/rbx/VERSION             тег, с которого залит код
/data/opt/rbx/library/songs.db    библиотека настоящих мелодий; кладём руками, см. ниже
/data/opt/rbx_host                маркер автозапуска (нет маркера — хост не поднимется сам)
/data/opt/yandex_off              маркер глушения Алисы
/tmp/station.log                  лог хоста (при рестарте сдвигается в station.log.1)
```

## Установка одной строкой

С компьютера, где уже есть SSH к колонке (рут по runbook):

```bash
curl -sL https://raw.githubusercontent.com/krikz/rob_box_station/main/install.sh | sh -s -- <IP колонки>
```

Переменные: `TAG=vX.Y.Z` — конкретный тег, `RUNTIME_URL=https://…` — свой адрес рунтайма,
`NEED_MB=NN` — порог свободного места на `/data` (сам считает по тому, чего на колонке ещё нет), `DRY_RUN=1` —
показать шаги, `FORCE_RUNTIME=1`, `FORCE_CORE=1` — переставить Питон с колёсами, ядро.

Что делает скрипт по шагам: проверяет вход по SSH → берёт **последний тег** (`api.github.com/repos/<repo>/tags`) →
чего на колонке нет, качает из релиза, сверяет с `SHA256SUMS` и ставит: Питон с колёсами
(`station-runtime-armv7.tar.gz`), ядро диалога (`station-core.tar.gz`) → заливает код тега в `/data/opt/rbx`
(с v0.3.2 с ним приезжает и своё ухо, `assets/kws`: слышит имя без облака) → ставит `S99zzyandexoff` и
`S99zzzrbxhost` → создаёт пустой `.env`, если его нет → запускает глушение Алисы и хост.

## Чего `install.sh` НЕ делает (важно)

1. **Не переносит ключи и настройки**: `.env` создаётся пустым (шаблон), `settings.json` не создаётся вообще.
   Без ключей хост не поднимется — с версии v0.1.7 он хотя бы отдаёт страницу :8080, чтобы ключи вписать.

2. **Не чистит** предыдущую установку: распаковывает поверх, файлы, удалённые из нового тега, остаются.

3. **Не ставит библиотеку мелодий**: в релизах её нет, см. следующий раздел.

## Библиотека настоящих мелодий

Своих песен у колонки двенадцать (`assets/songs.json` в её репозитории). Ещё около 10 900 пьес — куплет, аккорды,
имена, автор — лежат одним файлом `/data/opt/rbx/library/songs.db` (1,8 МБ), и поёт их та же программа. Ноты чужие,
поэтому файла нет ни в репозитории, ни в релизах: его собирает `scripts/music/melody_pack` из каталога партитур и
рингтонов робота, а на колонку кладём руками. Обновление и `install.sh` его не трогают; без него колонка поёт только
свои двенадцать.

Сборка — из корня `rob_box_project`, рядом клон `rob_box_station`: вид записи берётся из его `station_library.py`,
поэтому файл собирать той же версией, что стоит на колонке.

```bash
bash scripts/testing/install_dialog_core.sh   # rob_box_music и rob_box_core — пакеты ядра диалога
export PYTHONPATH=$PWD/scripts/music:$PWD/src/rob_box_mcp_tools:$PWD/src/rob_box_nav_common
W=../melodies; mkdir -p $W/scores
scp ros2@10.1.1.22:/opt/rob_box/scores/score_index.db $W/
D=src/rob_box_mcp_tools/rob_box_mcp_tools/data
build="python -m melody_pack.build --station ../rob_box_station --index $W/score_index.db --scores $W/scores \
  --rings $D/rtttl_melodies.jsonl.gz --russian $D/rtttl_ru.jsonl --out $W/songs.db"

# 1. какие партитуры нужны (13 тысяч из 139) — и только их забрать с робота
$build --need $W/need.txt
ssh ros2@10.1.1.22 'cd /opt/rob_box/scores && tar czf - -T -' < $W/need.txt | tar xzf - -C $W/scores

# 2. затакты: в библиотеке робота их нет, исходные .mxl лежат на katana
scp scripts/music/melody_pack/pickups.py $W/need.txt ros2@192.168.2.122:/tmp/
ssh -n ros2@192.168.2.122 'python3 /tmp/pickups.py --root ~/pr6 --selection ~/pr6/selection.jsonl \
  --names /tmp/need.txt --out /tmp/pickups.jsonl --jobs 10'
scp ros2@192.168.2.122:/tmp/pickups.jsonl $W/

# 3. сама сборка: первый раз около шести минут на девяти процессах
$build --pickups $W/pickups.jsonl --parsed $W/parsed.pkl --report $W/report.jsonl --jobs 9
```

Установка — рядом, сверка суммы и подмена: оборванная закачка не испортит прежний файл.

```bash
sum=$(sha256sum < $W/songs.db)
ssh -p 2222 root@<IP> "cd /data/opt/rbx && mkdir -p library && cat > library/songs.new &&
  [ \"\$(sha256sum < library/songs.new)\" = \"$sum\" ] && mv library/songs.new library/songs.db" < $W/songs.db
ssh -n -p 2222 root@<IP> 'DELAY=0 /etc/init.d/S99zzzrbxhost restart'
ssh -n -p 2222 root@<IP> 'grep 🎵 /tmp/station.log'   # … песен в песеннике: 12, мелодий в библиотеке: 10871
```

Известные вещи выписаны нами: `known.txt` — как пьесу зовут по-русски, из какой записи её брать и с какой доли,
`people.txt` — авторы. Русские песни, которых в каталогах почти нет, набраны нотами в `rtttl_ru.jsonl` — это файл
робота, библиотека берёт их оттуда вместе с именами. Поправили строку или ноты — собрать ещё раз с тем же
`--parsed`: остальное второй раз не разбирается. Поправили разбор нот (`lines.py`, `versions.py`, `cut.py`) —
`parsed.pkl` удалить. Что из чего взято — в отчёте `report.jsonl`.

## Ключи и настройки

- `.env` — `/data/opt/rbx/core/scripts/dialogue/.env`, права `0600 root`. Минимум для работы: `MINIMAX_API_KEY`
  (STT/TTS) и `DEEPSEEK_API_KEY` (LLM). `YANDEX_API_KEY` с `YANDEX_FOLDER_ID` — запасное распознавание. Остальные
  (`JEV_*`, `KIE_API`, `MUSIC_CHOOSER_SHADOW`) — для прочих сервисов.
- `settings.json` — выбор голоса и громкости. Голос «Весельчак» (`English_Jovialman`) появляется на странице
  только если в коде есть этот id (тег v0.1.7+), и **выбранным** он становится лишь после записи `RBX_VOICE`
  в `settings.json` (страница пишет туда при сохранении; перенос файла с другой колонки тоже работает).
- Страница `http://<IP>:8080` — запись разрешена только в окно после нажатия **любой** кнопки колонки.

## Перезапуск, остановка, проверка

```bash
ssh -p 2222 root@<IP> 'DELAY=0 /etc/init.d/S99zzzrbxhost restart'   # ручной рестарт
ssh -p 2222 root@<IP> '/etc/init.d/S99zzzrbxhost stop'              # погасить хост
ssh -p 2222 root@<IP> 'rm -f /data/opt/rbx_host && /etc/init.d/S99zzzrbxhost stop'  # погасить до перезагрузки
ssh -p 2222 root@<IP> 'touch /data/opt/rbx_host && DELAY=0 /etc/init.d/S99zzzrbxhost start'  # вернуть
ssh -p 2222 root@<IP> 'tail -20 /tmp/station.log'
```

Признак здорового старта в `station.log`:

```
env: /data/opt/rbx/core/scripts/dialogue/.env (8 перем.)
ядро готово за 0.3 с (вейк: игорёчек, …)
слушаю
версия колонки: v0.1.7
⚙ страница настроек: порт 8080
```

`S99zzzrbxhost start` **без `DELAY=0` спит 60 с** (это для загрузки, пока глушится Алиса) — при ручном
запуске это выглядит как «ничего не произошло».

## Две колонки одновременно: `STT 429`

MiniMax STT режет одновременные запросы с одного ключа: в одну и ту же секунду одна колонка получает текст,
а вторая — `HTTP 429`, хост пишет `STT 429 — пауза 20 с` и молчит. Наблюдение 08.11 (лог обеих колонок):

```
10.1.1.13  14:25:09 🎤 1.1 с → STT 1.58 с: «Игорёк, ты здесь?»  🔑 kws igorek 0.74
10.1.1.141 14:25:09 🎤 1.7 с → STT 0.98 с: «»                   → STT 429 — пауза 20 с
```

Что проверено по факту (burst 12 запросов с `10.1.1.141`, тишина 1 с):

```
2.2s  #1: ok
 minimax STT: rate-limited (HTTP 429) — falling back
3.4s  #2: ok … 21.6s #12: ok        итог: ok=12 err=0
```

То есть 429 **транзиентный**, и его имеет смысл пережидать (ретрай), а не молчать 20 с.

**Резервный провайдер — сделан**: с версии v0.1.14 при `429`, ошибке сети и молчании MiniMax фразу разбирает Яндекс
(`station_stt.py` в `rob_box_station`, ключи `YANDEX_API_KEY` и `YANDEX_FOLDER_ID` — на странице настроек). С v0.3.2
обращение к колонке спрашивают у обоих сразу и берут первые слова, а если MiniMax молчит с голосом — ответ говорит
тоже Яндекс (`station_tts.py`).
Механику робота (`rob_box_voice/stt_fallback.py`) на колонку не взять: в `site` нет ни `grpc` (Yandex v3), ни `vosk`.
Поэтому там Yandex SpeechKit REST v1 — обычный HTTP; проверка ключа 08.11 на `10.1.1.141`:

```
ключ задан: True   folder задан: True
POST https://stt.api.cloud.yandex.net/speech/v1/stt:recognize  (lpcm 16k, 1 c тишины)
HTTP 200   body: {"result":""}
```

Лимит REST v1 — 1 МБ на запрос: фраза 12 с × 16 кГц × 2 байта = 384 КБ, влезает.

## Telegram из дома

Из домашней сети `api.telegram.org` не отвечает: 28.12.2026 четыре попытки с колонки по 16 с, все таймаут. С Dell на
площадке он отвечает за 0,3 с, поэтому там стоит дверь — голый проброс TCP
([`docker/site/compose.telegram-door.yaml`](../../docker/site/compose.telegram-door.yaml)): слушает на адресе Dell в
Tailscale, порт 8444, впускает только колонку. TLS поднимает колонка и сама проверяет имя `api.telegram.org`, так что дверь
видит только шифр, а токена бота на Dell нет.

```bash
# Dell: адреса — tailscale ip -4 на нём и на колонке
printf 'DOOR_HOST=<Dell в Tailscale>\nDOOR_GUEST=<колонка в Tailscale>\n' > ~/rob_box_site/telegram-door.env
cd ~/rob_box_site/repo/docker/site
docker compose -p telegram-door --env-file ~/rob_box_site/telegram-door.env -f compose.telegram-door.yaml up -d
docker logs telegram-door        # «refusing connection» — стучался кто-то другой
```

На колонке — `RBX_TG_VIA=<Dell в Tailscale>:8444`. Проверка с неё, ответ `401 Unauthorized` значит «дошли»:

```bash
/data/opt/python/bin/python3.12 - <<'EOF'
import http.client, socket, ssl, sys
sys.path.insert(0, "/data/opt/rbx/site")
import certifi
class Door(http.client.HTTPSConnection):
    def connect(self):
        raw = socket.create_connection(("<Dell в Tailscale>", 8444), self.timeout)
        self.sock = self._context.wrap_socket(raw, server_hostname=self.host)
door = Door("api.telegram.org", timeout=12, context=ssl.create_default_context(cafile=certifi.where()))
door.request("GET", "/bot1:x/getMe")
print(door.getresponse().status)
EOF
```

Замер 28.12.2026: первый ответ — 0,3–0,4 с, следующий тем же соединением — 0,1 с, после 55 с тишины соединение живо.
Самое первое соединение оборвалось; повторять надо в любом случае.

## Рунтайм-ассет

`station-runtime-armv7.tar.gz` приложен к релизу v0.1.5 (`krikz/rob_box_station`), 15 477 753 б,
sha256 `c0e351da3a917dc851f88d645a2131a6d353de89838f129a25c07aa326cbb564`, внутри `python/` и `rbx/site/`.
**Собран с живой колонки** (`tar` по `/data/opt` без `__pycache__`), а не воспроизводимой сборкой —
это долг: нормальная сборка = `python-build-standalone` + `pip download --platform manylinux2014_armv7l`
(см. [inventory_2026-11-07.md](https://github.com/krikz/rob_box_station/blob/main/docs/inventory_2026-11-07.md)).

## Грабли при работе с колонкой из Windows

- **`curl … | sh` и `ssh` без `-n`**: скрипт читает сам себя из stdin, `ssh` съедает остаток и установка
  молча обрывается. В `install.sh` для одиночных вызовов `ssh -n`, для потоковых (`tar | ssh`) — без `-n`.
- **`raw.githubusercontent.com` кэширует до ~5 минут**: после мёржа правка в `main` не видна сразу.
  Проверять по `api.github.com/repos/<repo>/contents/<file>`, а не по raw.
- **Кириллица через пайп в native-программу**: `@'…'@ | python -` на Windows уходит в cp866, и в GitHub
  прилетают `???`. Текст писать файлом в UTF-8 (`[IO.File]::WriteAllText(...)`) и передавать `--input`/`-F`.
- **`adb shell '…'` с `|` и кавычками**: PowerShell ломает аргументы (`sh: yandex: not found`). Длинные
  команды — отдельным файлом и `ssh … 'sh -s' < file`.
