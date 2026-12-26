#!/bin/bash
# ============================================================================
# e2e_voice_test.sh — атомарный голосовой e2e-тест rob_box_project (v2, 10.08)
#
# Отличия от e2e_remote.sh (шляпа):
#  1. Синтез команды Yandex TTS НА ЛЕТУ (голос + текст выбирает запускающий),
#     а не закоммиченный .ogg.
#  2. Атомарный цикл: play → ждём ПОЛНЫЙ цикл в логах робота
#     (STT ПРИНЯТО → LLM INPUT → LLM ответ → TTS finished → Воспроизведение
#     завершено). Шаг зелёный только когда цикл завершился целиком.
#  3. Таймаут акцепта (STT не принял команду) → повтор команды сам, N попыток.
#  4. Отказ LLM/TTS (429, Empty, error) → тест КРАСНЕЕТ сразу, не чинит.
#  5. Сценарии: JSON-файл со шагами, каждый шаг — свой голос + свой текст +
#     ожидаемые паттерны в логах (проверка фичи, напр. save_speaker_profile).
#
# Usage:
#   e2e_voice_test.sh --text "Робот, меня зовут Саша" [--voice anton]
#   e2e_voice_test.sh --scenario /tmp/scenario.json [--acceptance /tmp/acceptance.json]
#   e2e_voice_test.sh --scenario ... --hold-e2e-for-next-act   # #3904: следующий акт марафона наследует этот
#   e2e_voice_test.sh --scenario ... --e2e-marathon-phase first|middle|last  # #3972: режим e2e держит раннер марафона
#   e2e_voice_test.sh --text "..." --voice ermil --retries 3 --react-window 40
#
# ADR-0022 GATE-1 (acceptance.json gate, issue #1428 / t_ba114e5c):
#   Если --scenario задан, по умолчанию требуется acceptance.json (next to
#   scenario.json либо через --acceptance <path>). Без acceptance.json →
#   FAIL c понятным сообщением. Отключить: --acceptance-skip (НЕ
#   рекомендуется — smoke-false-PASS, ADR-0022 §4.1 R1).
#
# Env (обязательные): YANDEX_API_KEY
# Вход на Sound Pi — по ключу (#5400): его держит ssh-агент запустившего (SSH_AUTH_SOCK). Workflow поднимает агент
#                     сам; руками — `ssh -A ros2@<katana>`.
# Env (адрес Sound Pi): ROBOT_HOST и ROBOT_SSH_PORT. Не заданы — 192.168.2.121 и 2222: так katana видит
#                     Sound Pi через проброс порта на роутере робота (#4375, #5411). Внутри сети робота
#                     задайте ROBOT_HOST=10.1.1.22; порт без ROBOT_SSH_PORT тогда 22.
# Env (опциональные): E2E_MAX_ATTEMPTS=3, E2E_REACTION_WINDOW=40,
#                     E2E_RETRY_PAUSE=10, E2E_RECORD_EXTRA=20,
#                     E2E_ACCEPT_WINDOW=15 (v2: нет ПРИНЯТО за столько секунд -- переиграть фразу, #3954),
#                     GITHUB_RUN_ID (для OUT_DIR и симлинка
#                                    /tmp/dialog_e2e_<run_id>.wav —
#                                    workflow передаёт ${{ github.run_id }})
#
# Output (на запускающем хосте 249):
#   /tmp/e2e_v2_<run_id>/{model.json, scenario.json, step_N.log,
#                          recording.wav, verdict.txt}
#   Симлинк: /tmp/dialog_e2e_${RUN_ID}.wav -> recording.wav
#            (контракт для workflow L-E2E Voice Test.yml артефакта
#             e2e-voice-recording-<run_id>)
#   stdout: "E2E_STEP <N> OK|FAIL|SKIP" + "E2E_VERDICT PASS|FAIL"
# ============================================================================
set -u

# --- defaults ---------------------------------------------------------------
E2E_MAX_ATTEMPTS="${E2E_MAX_ATTEMPTS:-3}"
E2E_REACTION_WINDOW="${E2E_REACTION_WINDOW:-40}"   # сек ждём полный цикл после play
E2E_RETRY_PAUSE="${E2E_RETRY_PAUSE:-10}"
E2E_RECORD_EXTRA="${E2E_RECORD_EXTRA:-15}"          # хвост записи после реакции
E2E_RECORDING="${E2E_RECORDING:-1}"                 # 1 = писать микрофон (issue #1353)
# Sound Pi: voice-assistant и telegram-bot, ADR-0159 (PR-7). С 10.12.2026 katana стоит вне сети робота (#4375)
# и видит Sound Pi через проброс порта на роутере робота. Адрес задан, а порт нет — порт 22: так же считает
# деплой (scripts/ci/board_ssh_targets.sh) и шаг «E2E hosts» в L-E2E Voice Test.yml.
if [ -n "${ROBOT_HOST:-}" ]; then
    ROBOT_SSH_PORT="${ROBOT_SSH_PORT:-22}"
else
    ROBOT_HOST="192.168.2.121"
    ROBOT_SSH_PORT="${ROBOT_SSH_PORT:-2222}"
fi
ROBOT_USER="${ROBOT_USER:-ros2}"
# GITHUB_RUN_ID — передаётся из workflow L-E2E Voice Test.yml (${{ github.run_id }}),
# используется как RUN_ID (→ OUT_DIR и симлинк /tmp/dialog_e2e_<run_id>.wav).
# Если не задан (локальный запуск) — RUN_ID будет локальный timestamp. См. issue #1353.
GITHUB_RUN_ID="${GITHUB_RUN_ID:-}"
# NOTE (retro t_0a5d65af, round-50): НЕЛЬЗЯ ставить "LC_ALL=C " префиксом в
# ROBOT_SSH — при раскрытии ${ROBOT_SSH} bash выполняет "LC_ALL=C" как КОМАНДУ
# (rc=127 command not found), весь ROBOT_SSH возвращает пусто. С issue #2933
# check_cycle различает такой сбой SSH (rc!=0 → rc=3 «логи недоступны, не
# переигрывать») от «робот действительно не принял» (rc=1) — но лучше
# в такой сбой вообще не попадать: locale-префикс работает только как
# литерал перед командой, не через переменную.
# ConnectTimeout=10: недостижимый робот не держит харнесс ~127 с до TCP-таймаута
# на каждом ssh (#3921). BatchMode: ключа в агенте нет -- отказ сразу, а не вопрос про пароль (#5400).
ROBOT_SSH="ssh -n -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o ConnectTimeout=10 -p ${ROBOT_SSH_PORT} ${ROBOT_USER}@${ROBOT_HOST}"
# Override для локального тестирования (юнит-тесты): если задан ROBOT_SSH_OVERRIDE,
# используем его вместо ssh-команды. Позволяет bash-юнит-тестам подсунуть
# stub без реального робота.
if [ -n "${ROBOT_SSH_OVERRIDE:-}" ]; then
    ROBOT_SSH="$ROBOT_SSH_OVERRIDE"
fi
YANDEX_TTS_VOICE="${YANDEX_TTS_VOICE:-anton}"       # голос по умолчанию
YANDEX_SPEED="${YANDEX_SPEED:-1.0}"

# --- Провайдер синтеза КОМАНД харнесса -------------------------------------
# ВАЖНО: это провайдер, которым БИЛД-МАШИНА озвучивает команду в колонку, а
# НЕ провайдер, которым отвечает робот (тот живёт в tts_node на роботе).
# Исторически харнесс умел только Yandex, и когда доступ к папке Yandex Cloud
# отвалился (PERMISSION_DENIED на folder), КАЖДЫЙ шаг КАЖДОГО прогона падал
# "FAIL synth" — робота при этом никто даже не спрашивал (run 35533542706).
#
#   yandex  — gRPC SpeechKit v3, нужен YANDEX_API_KEY (историческое поведение);
#   minimax — HTTP T2A v2, нужен MINIMAX_API_KEY;
#   silero  — ЛОКАЛЬНЫЙ torch-синтез, ключ не нужен вообще.
#
# ГДЕ ИСПОЛНЯЕТСЯ ЭТОТ ФАЙЛ (22.09.2026): не в раннер-контейнере, а на ХОСТЕ
# katana — ros2@192.168.2.122 (до 10.12.2026 — 10.1.1.249). Job `runs-on: e2e` только scp'ит харнесс туда и
# дёргает его по ssh (L-E2E Voice Test.yml, шаг «Push atomic harness»). Поэтому
# зависимости silero живут на ХОСТЕ, а не внутри build-github-runner-*: во всех
# девяти раннер-контейнерах (образ myoung34/github-runner) стоит python 3.8 БЕЗ
# torch и numpy — и это нормально, synth_silero там не выполняется никогда.
# `docker exec build-github-runner-e2e python3 -c "import torch"` проверяет НЕ ТУ
# машину; правильная проверка —
#   ssh ros2@192.168.2.122 'python3 -c "import torch, numpy; print(torch.__version__)"'
#
# Состояние 249 на 22.09.2026: python 3.10.12, torch 2.8.0+cu128, numpy 2.2.6
# (в ~ros2/.local), модель — ~/.cache/rob_box_voice/tts_models/v4_ru.pt (40 МБ,
# ПЯТЫЙ кандидат списка в synth_silero; v5_ru на katana нет, он только на
# роботе). Голоса v4_ru — aidar/baya/kseniya/xenia/eugene, ровно тот набор, в
# который переводит map_tts_voice silero, так что подмена на дефолт не нужна.
#
# auto (дефолт) = пройтись по E2E_TTS_PROVIDER_ORDER и взять первого, кто
# реально синтезирует пробную фразу. Проба делается ОДИН раз за прогон, до
# первого шага: иначе 40-шаговый сценарий 40 раз ждал бы таймаут мёртвого
# провайдера. silero стоит последним и не требует ключа — это гарантированный
# донор, поэтому «облака легли» больше не равно «e2e красный».
#
# Проверено вживую 22.09.2026 при мёртвом Yandex (PERMISSION_DENIED на folder)
# и без MINIMAX_API_KEY: probe yandex FAIL → minimax «пропуск — нет ключа» →
# probe silero OK за 3.9 s → «E2E_TTS_PROVIDER silero auto». Фолбек рабочий.
#
# Чем гарантия держится: torch и модель на 249 поставлены РУКАМИ и в репозитории
# ничем не воспроизводятся. Если их смоют (переустановка хоста, чистка ~/.local),
# synth_silero упадёт в fail("PythonError") → probe FAIL → «E2E_TTS_PROVIDER
# none», и шаг разбора вердикта напечатает «это инфра, не робот»
# (L-E2E Voice Test.yml:363) — тихо зелёным прогон при этом не станет.
E2E_TTS_PROVIDER="${E2E_TTS_PROVIDER:-auto}"
E2E_TTS_PROVIDER_ORDER="${E2E_TTS_PROVIDER_ORDER:-yandex,minimax,silero}"
# Результат резолва (заполняется resolve_tts_provider, кэш на весь прогон).
E2E_TTS_PROVIDER_RESOLVED=""
# Issue #3875 — синтез фраз на katana падал на мигающем DNS (NameResolutionError →
# MINIMAX_NETWORKERROR → `E2E_STEP … FAIL synth`, runs 39862350722 и 39863945631).
#   E2E_SYNTH_RETRY_DELAYS   паузы перед повторами сетевого отказа: 3 повтора через 2/5/10 с;
#   E2E_SYNTH_CACHE          1 — кэш между прогонами, 0 — только внутри прогона;
#   E2E_SYNTH_CACHE_DIR      каталог кэша: ВНЕ /tmp/e2e_v2_* (его чистит cleanup прогона);
#   E2E_SYNTH_CACHE_TTL_DAYS файлы, не бывшие в деле дольше этого срока, удаляются.
E2E_SYNTH_RETRY_DELAYS="${E2E_SYNTH_RETRY_DELAYS:-2 5 10}"
E2E_SYNTH_CACHE="${E2E_SYNTH_CACHE:-1}"
E2E_SYNTH_CACHE_DIR="${E2E_SYNTH_CACHE_DIR:-${HOME:-/tmp}/.cache/rob_box_e2e/synth}"
E2E_SYNTH_CACHE_TTL_DAYS="${E2E_SYNTH_CACHE_TTL_DAYS:-30}"
#   E2E_PRESYNTH             0 — не пред-синтезировать акт (отладка; тесты гейтов без TTS).
# 1 — пред-синтез акта не удался: акт не начинается (E2E_INFRA_FAIL synth|scenario_too_long|eq|eq_duration).
E2E_PRESYNTH="${E2E_PRESYNTH:-1}"
E2E_PRESYNTH_FAILED=0
# MiniMax T2A v2 — те же дефолты, что у tts_node (docker/sound/config/voice_assistant/tts_node.yaml).
MINIMAX_TTS_MODEL="${MINIMAX_TTS_MODEL:-speech-02-hd}"
MINIMAX_TTS_BASE_URL="${MINIMAX_TTS_BASE_URL:-https://api.minimax.io}"
# Silero v5/v4 ru: torch.package-файл. Пути — как в tts_node (/models/silero),
# плюс кеши билд-машины; последний шанс — скачать через torch.hub.
E2E_SILERO_MODEL="${E2E_SILERO_MODEL:-}"
E2E_SILERO_SAMPLE_RATE="${E2E_SILERO_SAMPLE_RATE:-48000}"
# Причина FAIL (для пост-валидатора и e2e-process::detect_fail_kind).
# feature > llm_error > synth > no_reaction. feature всегда побеждает:
# если фича-ассерт (patterns/acceptance/GATE-1) зафейлился — это баг кода,
# а НЕ «робот не ответил» (иначе e2e-process классифицирует как infra).
E2E_FAIL_KIND=""
# Сколько шагов акта получили ПОДТВЕРЖДЁННЫЙ цикл (run_step вернул 0: акцепт и
# закрытый ход, в обоих режимах судьи). Ноль к моменту GATE-1 значит: робот не
# ответил ни на один шаг, и провал агрегата (ноль вызовов тулов) -- следствие
# молчания, а не «ответил, но не сделал». Без этого счётчика GATE-1 перекрашивал
# молчание в feature, и гард марафона не останавливал акт (run 44963710006).
E2E_CONFIRMED_CYCLES=0

# RUN_ID — уникальный идентификатор прогона. Используем github.run_id если
# передан (workflow L-E2E Voice Test.yml передаёт GITHUB_RUN_ID в env), иначе
# локальный timestamp. Это позволяет workflow'у надёжно находить OUT_DIR и
# забирать все артефакты через конкретный путь /tmp/e2e_v2_<run_id>/...
# (issue #1353).
RUN_ID="${GITHUB_RUN_ID:-$(date +%Y%m%d_%H%M%S)}"
OUT_DIR="/tmp/e2e_v2_${RUN_ID}"
RECORDING_RAW="/tmp/e2e_raw_${RUN_ID}.pcm"
RECORDING_WAV="${OUT_DIR}/recording.wav"
mkdir -p "$OUT_DIR"

# Агрегатный GATE-1 (check_gate1_aggregate) сканирует docker logs с
# ``--since <before>``. Раньше E2E_RUN_BEFORE нигде не задавался → fallback
# ``date -u +%Y-%m-%dT%H:%M:%SZ`` вычислялся В КОНЦЕ прогона (== "now") →
# docker logs возвращал пустоту → GATE-1 всегда FAIL («expected tool calls
# not invoked»), хотя tool calls в логах были. Фикс: фиксируем момент старта
# прогона ПО ЧАСАМ РОБОТА (docker logs --since сравнивает с timestamp
# контейнера робота) до первого шага.
# #5031: сам вызов стоит ПОСЛЕ refuse_first_mid_series. Дата ничего не стирает,
# но отказ first посреди серии не должен ходить на робота вообще — иначе
# тест не отличит «базы целы» от «уже сходили, и enter_e2e_mode мог стереть».

# --- самовосстановление артефакт-дира (ретро 11.08 t_26a6d362) -------------
# Параллельный infra-cleanup на 249 (t_0a5d65af) удалял /tmp/e2e_v2_* ВО ВРЕМЯ
# прогона → paplay open(): No such file → ложный FAIL (round-49, run 31544057593).
# Каждая запись в OUT_DIR идёт через ensure_outdir — дир пересоздаётся, если
# её удалили между шагами. Перед play файл пере-синтезируется, если пропал.
ensure_outdir() {
    if [ ! -d "$OUT_DIR" ]; then
        log "WARN: $OUT_DIR удалён (внешний cleanup?) — пересоздаю"
        mkdir -p "$OUT_DIR"
    fi
}

# --- запись микрофона (issue #1353) ------------------------------------------
# Старый e2e_remote.sh писал parec в /tmp/e2e_raw.pcm → /tmp/dialog_e2e_<id>.wav
# (контракт артефакта e2e-voice-recording-<run_id>). Atomic v2 (10.08) запись
# убрал → workflow L-E2E Voice Test.yml:381-387 пытается загрузить файл,
# которого нет, и молча пропускает артефакт (if-no-files-found: ignore).
# Фикс: пишем ВЕСЬ retry-цикл (все попытки всех шагов) в $RECORDING_RAW, в
# конце конвертируем в $RECORDING_WAV и делаем симлинк на путь, который
# ждёт workflow.
#
# Best-effort: если parec/ffmpeg отсутствуют — e2e НЕ падает (запись — это
# артефакт для пост-анализа, не критерий приёма). Если запись короткая
# (<1KB) — пишем warning в лог, но тест идёт дальше.
REC_PID=""
start_recording() {
    if [ "$E2E_RECORDING" != "1" ]; then
        log "RECORDING: выключен через E2E_RECORDING=0"
        return 0
    fi
    if ! command -v parec >/dev/null 2>&1; then
        log "WARN RECORDING: parec не найден (Katana без PulseAudio?) — пропускаю запись"
        return 0
    fi
    # Длительность: все попытки всех шагов + хвост. С запасом — scenario с 3
    # шагами по 3 попытки = 9 циклов; +E2E_RECORD_EXTRA секунд тишины после
    # последней реакции. timeout корректно убивает parec (SIGTERM → EOF),
    # дальше ffmpeg доводит raw PCM до валидного WAV.
    # Используем дефолтный source (PulseAudio @DEFAULT_SOURCE@) — он же
    # использовался в старом e2e_remote.sh.
    local max_steps="${E2E_MAX_STEPS:-5}"
    # e2e run 32595628905: хардкод max_steps=5 обрезал запись — voice_core_suite
    # содержит 11 шагов, и parec умирал до конца теста (в артефакт попадал
    # только кусок прогона). Считаем число шагов из scenario.json, если задан.
    if [ -n "$SCENARIO_FILE" ] && [ -f "$SCENARIO_FILE" ]; then
        local _n
        _n="$(python3 -c 'import json,sys; print(len(json.load(open(sys.argv[1], encoding="utf-8")).get("steps", [])))' "$SCENARIO_FILE" 2>/dev/null || echo 0)"
        case "$_n" in
            ''|*[!0-9]*) : ;;
            *) [ "$_n" -gt "$max_steps" ] && max_steps="$_n" ;;
        esac
    fi
    local total_secs=$(( E2E_MAX_ATTEMPTS * max_steps * (E2E_REACTION_WINDOW + E2E_RETRY_PAUSE) + E2E_RECORD_EXTRA + 30 ))
    log "RECORDING: старт parec → ${RECORDING_RAW} (timeout ${total_secs}s)"
    rm -f "$RECORDING_RAW"
    # shellcheck disable=SC2086
    timeout "$total_secs" parec --format=s16le --channels=1 --rate=16000 "$RECORDING_RAW" \
        >/tmp/e2e_rec_$$.log 2>&1 &
    REC_PID=$!
    # Дать parec ~1s подняться, иначе первые 0.5с могут пропасть
    sleep 1
    if ! kill -0 "$REC_PID" 2>/dev/null; then
        log "WARN RECORDING: parec не запустился ($(tail -1 /tmp/e2e_rec_$$.log))"
        REC_PID=""
        return 0
    fi
    log "RECORDING: pid=${REC_PID}"
}

# shellcheck disable=SC2329  # вызывается через trap 'stop_recording' EXIT
stop_recording() {
    if [ -z "$REC_PID" ]; then return 0; fi
    # 🔴 e2e run 32595628905: старый `if ! kill -0; then ... return 0; fi`
    # делал РАННИЙ ВЫХОД, когда parec уже умер от timeout (всегда так для
    # длинного scenario — max_steps был хардкодом 5 < 11 шагов). В итоге
    # сырой /tmp/e2e_raw_<RID>.pcm (25MB) НИКОГДА не конвертировался в
    # recording.wav, симлинк не создавался, а workflow collect падал на
    # stale-аудио другого прогона. Теперь: если parec ещё жив — гасим его,
    # если уже умер — просто конвертируем записанный RAW (он валиден).
    if kill -0 "$REC_PID" 2>/dev/null; then
        log "RECORDING: stop (SIGTERM pid=${REC_PID})"
        kill -TERM "$REC_PID" 2>/dev/null || true
        # Дать parec корректно закрыть pipe (graceful shutdown → корректный EOF)
        for _ in 1 2 3 4 5; do
            if ! kill -0 "$REC_PID" 2>/dev/null; then break; fi
            sleep 1
        done
    else
        log "RECORDING: parec уже завершился (timeout) — конвертирую записанный RAW"
    fi
    wait "$REC_PID" 2>/dev/null || true
    REC_PID=""

    ensure_outdir
    if [ ! -s "$RECORDING_RAW" ]; then
        log "WARN RECORDING: ${RECORDING_RAW} пустой (parec умер?) — запись не будет загружена"
        return 0
    fi
    # Конвертация raw PCM → WAV (как в e2e_remote.sh:55-89). Гарантирует
    # корректный RIFF header даже если SIGTERM пришёл раньше EOF.
    if ! command -v ffmpeg >/dev/null 2>&1; then
        log "WARN RECORDING: ffmpeg не найден — запись остаётся в raw PCM"
        return 0
    fi
    if ffmpeg -nostdin -y -f s16le -ar 16000 -ac 1 -i "$RECORDING_RAW" "$RECORDING_WAV" 2>/dev/null; then
        local size
        size=$(stat -c %s "$RECORDING_WAV" 2>/dev/null || echo 0)
        log "RECORDING_DONE: ${RECORDING_WAV} (${size} bytes)"
        rm -f "$RECORDING_RAW"
        # Симлинк для совместимости со старым контрактом workflow.
        # /tmp/dialog_e2e_${RUN_ID}.wav — путь, который ждёт
        # actions/upload-artifact (L-E2E Voice Test.yml:385). RUN_ID берётся
        # из GITHUB_RUN_ID если передан, иначе timestamp (issue #1353).
        local compat_path="/tmp/dialog_e2e_${RUN_ID}.wav"
        ln -sfn "$RECORDING_WAV" "$compat_path"
        log "RECORDING_LINK: ${compat_path} -> ${RECORDING_WAV}"
    else
        log "WARN RECORDING: ffmpeg-конвертация не удалась — оставляю raw PCM"
    fi
}

# --- parse args -------------------------------------------------------------
TEXT=""
SCENARIO_FILE=""
ACCEPTANCE_FILE=""
ACCEPTANCE_SKIP=0
VOICE=""
PATTERNS=""
CHECK_TG_ECHO=0
E2E_MARATHON_PHASE="${E2E_MARATHON_PHASE:-}"
E2E_PRIOR_STEPS="${E2E_PRIOR_STEPS:-}"
# #5077 — признак серии. Маркер пишет раннер ($REPORT/series.id), id приходит
# сюда env. Пустой id — прогон без серии: e2e-БД удаляется при снятии режима.
E2E_SERIES_ID="${E2E_SERIES_ID:-}"
# Маркер по умолчанию — на машине прогона (249), не в репо: раннер и харнесс
# исполняются на разных машинах, а решение читает файл там, где он лежит.
E2E_SERIES_MARKER="${E2E_SERIES_MARKER:-/tmp/e2e_series.id}"
# Запас на обрыв, секунд. Живая серия обновляет mtime на каждом акте, поэтому
# посреди серии маркер не протухает. Дольше TTL — серия мертва (SIGKILL раннера),
# и e2e-БД можно удалить. Равен скользящему таймеру владельца (10800 с): режим
# и каст умирают вместе, а не порознь.
E2E_SERIES_TTL_S="${E2E_SERIES_TTL_S:-10800}"
while [ $# -gt 0 ]; do
    case "$1" in
        --text)     TEXT="$2"; shift 2 ;;
        --voice)    VOICE="$2"; shift 2 ;;
        --scenario) SCENARIO_FILE="$2"; shift 2 ;;
        --acceptance)        ACCEPTANCE_FILE="$2"; shift 2 ;;
        --acceptance-skip)   ACCEPTANCE_SKIP=1; shift 1 ;;
        --patterns) PATTERNS="$2"; shift 2 ;;
        --retries)  E2E_MAX_ATTEMPTS="$2"; shift 2 ;;
        --react-window) E2E_REACTION_WINDOW="$2"; shift 2 ;;
        --tts-provider) E2E_TTS_PROVIDER="$2"; shift 2 ;;
        --check-tg-echo) CHECK_TG_ECHO=1; shift 1 ;;
        # #3904 — раннер марафона: следующий акт наследует этот, режим e2e не снимать в trap.
        --hold-e2e-for-next-act) E2E_HOLD_FOR_NEXT_ACT=1; shift 1 ;;
        # #3972 — раннер марафона держит режим e2e на ВСЕ акты: first включает (стирает e2e-БД один раз),
        # middle/last подхватывают без стирания, last выключает. Без флага акт одиночный (как раньше).
        --e2e-marathon-phase) E2E_MARATHON_PHASE="$2"; shift 2 ;;
        # #4077 П4 -- итоги шагов прошлых актов марафона (label=СТАТУС,…) для поля requires.
        --prior-steps) E2E_PRIOR_STEPS="$2"; shift 2 ;;
        # #5031 — номер части серии (1 = с нуля). first на части > 1 — ошибка, не стирание.
        --e2e-marathon-part) E2E_MARATHON_PART="$2"; shift 2 ;;
        *) echo "unknown arg: $1" >&2; exit 2 ;;
    esac
done

case "$E2E_MARATHON_PHASE" in
    ""|first|middle|last) ;;
    *) echo "E2E_FATAL: --e2e-marathon-phase='$E2E_MARATHON_PHASE' — ожидается first|middle|last (issue #3972)" >&2; exit 2 ;;
esac

# #5077: решение «удалять ли e2e-БД при снятии режима» — функция, не текст.
# Source здесь, а не рядом с либами (строка ~942): refuse_first_mid_series
# зовётся ниже, на строке до тех source, и тест гоняет функцию напрямую.
# shellcheck disable=SC1091
SCRIPT_DIR_E2E="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR_E2E/e2e_series_marker.sh"

# --- issue #5031: first посреди серии стирает каст -------------------------
# enter_e2e_mode (ниже) на переходе OFF->ON стирает обе e2e-БД — это #2890,
# и для одиночного прогона так и должно быть. Но first — это «серия с нуля»:
# 21.11 часть 2 марафона запустили отдельным раннером с first, и стирание
# унесло каст и факты прошлой части (11 шагов покраснели ложно). middle базы
# не трогает. Тихого даунгрейда first->middle нет: оператор должен увидеть
# ошибку и выбрать middle (или осознанно удалить e2e-БД и начать с нуля).
# Гард стоит ДО первого обращения к роботу, которое может стереть: отказ
# выходит раньше enter_e2e_mode. Чтение профилей — только SELECT, файл не
# удаляется (стирает узел на переходе OFF->ON, #2890).
_e2e_speaker_profiles() {  # печатает число строк speakers; 0 — нет файла / ошибка / пусто
    # E2E_SPEAKERS_DB — офлайн-тест: файл на машине харнесса, робота нет.
    # Без него файл живёт в контейнере voice-assistant (/data/speakers.e2e.db),
    # не на хосте харнесса и не на хосте робота.
    local db="${E2E_SPEAKERS_DB:-}" n=""
    if [ -n "$db" ]; then
        [ -f "$db" ] || { echo 0; return 0; }
        n="$(python3 - "$db" <<'PY'
import sqlite3, sys
try:
    con = sqlite3.connect("file:%s?mode=ro" % sys.argv[1].replace("?", "%3f"), uri=True)
    n = con.execute("select count(*) from speakers").fetchone()[0]
except Exception:
    n = 0
print(int(n))
PY
)"
    else
        # bash -lc: так фейк тестов (и живой docker exec) разбирает команду.
        # mode=ro — файл не создаётся и не пишется. Ошибка (нет файла, нет
        # таблицы, нет контейнера) — 0, то есть «старт с нуля», не отказ.
        n="$(${ROBOT_SSH} "docker exec voice-assistant bash -lc 'python3 -c \"import sqlite3
try:
 print(int(sqlite3.connect(\\\"file:/data/speakers.e2e.db?mode=ro\\\",uri=True).execute(\\\"select count(*) from speakers\\\").fetchone()[0]))
except Exception:
 print(0)\"'" 2>/dev/null || echo 0)"
    fi
    case "$n" in
        ""|*[!0-9]*) echo 0 ;;
        *) echo "$n" ;;
    esac
}
# #6838: «серия с акта N» (START_FROM_ACT раннера) отдаёт метки пропущенных актов итогом RESUMED — эти акты в серии
# не играны, их метки нужны только полю requires. Такая серия начинается с нуля, и first ей честен. Итог сыгранного
# шага (OK/PASS/FAIL/SKIP/…) хоть у одной метки — продолжение серии: гард #5031 отказывает, как раньше.
prior_steps_played() {  # rc 0 — среди --prior-steps есть итог сыгранного шага
    local item
    local -a items=()
    IFS=',' read -r -a items <<<"$E2E_PRIOR_STEPS"
    for item in "${items[@]}"; do
        [ -n "$item" ] || continue
        [ "${item##*=}" = "RESUMED" ] || return 0
    done
    return 1
}
refuse_first_mid_series() {  # rc 0 — first честный (серия с нуля); иначе exit 2
    [ "$E2E_MARATHON_PHASE" = "first" ] || return 0
    local part="${E2E_MARATHON_PART:-}" why="" profiles=""
    case "$part" in
        ""|*[!0-9]*) part="" ;;
    esac
    if [ -n "$E2E_PRIOR_STEPS" ] && prior_steps_played; then
        why="переданы итоги шагов прошлых актов (--prior-steps)"
    elif [ -n "$part" ] && [ "$part" -gt 1 ]; then
        why="номер части ${part} > 1 (--e2e-marathon-part)"
    fi
    if [ -z "$why" ]; then
        # Профили в speakers.e2e.db — каст уже живёт. Нет файла или 0 строк —
        # это и есть старт с нуля (#2890), стирать можно.
        profiles="$(_e2e_speaker_profiles)"
        [ "$profiles" -gt 0 ] && why="в speakers.e2e.db уже ${profiles} профил(ей) каста"
    fi
    [ -n "$why" ] || return 0
    [ -n "$part" ] || part="?"
    echo "E2E_FATAL: часть ${part} серии запущена режимом first, а серия не с нуля (${why}). Часть ${part} запускается режимом middle; first стирает каст — если нужен чистый старт, удалите e2e-БД осознанно (issue #5031)" >&2
    exit 2
}
# #5077: удалить e2e-БД, когда серия не активна. Определение стоит ДО вызова:
# bash резолвит функцию в момент вызова, и вызов выше определения — command not found.
#
# Таймер владельца (e2e_release_after_s) снимает только флаг режима — он внутри
# контейнера и маркера серии не видит. Файлы остаются, и следующий first падает
# на гарде refuse_first_mid_series (run 44973642247: «уже 1 профил(ей)»).
# Удалять на каждом снятии нельзя: middle/last держат каст между актами (#3972).
#
# Поэтому удаляет харнесс, и только по решению e2e_series_should_delete
# (третий аргумент — id этой серии, пустой считается пустым):
# маркер отсутствует/пуст/битый, id в нём чужой, id этой серии пуст (одиночный
# прогон каст не держит) или маркер той же серии старше TTL — delete.
# keep — только когда id совпал и маркер свежий.
# SIGKILL раннера маркер не обновляет: mtime застывает, через TTL повтор той же
# серии видит мёртвую серию и удаляет. Повтор чужой серии удаляет сразу, не
# дожидаясь TTL: свежий маркер прошлой серии каст этой серии не держит
# (инцидент 22.11: повтор через 2 ч 04 мин < TTL 10800 с).
#
# Где вызывается. До гарда — только из maybe_delete_stale_series_before_guard,
# и только когда гард #5031 каст не защищает: фаза first или пустая, нет
# итогов сыгранных шагов в --prior-steps (метки RESUMED пропущенных актов
# не в счёт, #6838) и часть не больше 1. Признаки продолжения (итоги прошлых
# актов, часть > 1) значат, что оператор продолжает серию: гард обязан
# отказать, а базы остаться нетронутыми, чтобы перезапуск режимом middle
# подхватил каст. middle/last здесь не трогаются никогда (#3972).
# Второй вызов — в leave_e2e_mode, но туда прогон марафона не доходит:
# E2E_MODE_HELD=0 у всех актов, кроме последнего, а trap последнего акта
# снимает режим уже после того, как каст отработал.
#
# log к этому месту ещё не определена (она ниже по файлу): функция зовётся и
# из maybe_delete_stale_series_before_guard, до source'а либ. Прямой вызов log
# дал бы «log: command not found» и потерял бы предупреждение. Все строки здесь
# идут через _series_log: она зовёт log, только если та уже определена.
#
# Боевые /data/speakers.db и /data/voice_memory.db здесь не упоминаются:
# удаляются только e2e-файлы, и только внутри контейнера voice-assistant.
_series_log() {  # log определена ниже по файлу; до неё — обычный echo
    if declare -F log >/dev/null 2>&1; then
        log "$@"
    else
        echo ">>> $*"
    fi
}
delete_e2e_db_unless_series_active() {
    local decision
    # Четвёртый аргумент — фаза. Для first решение требует вторую строку маркера
    # «opened»: её пишет только акт, прошедший гард. Без неё id совпал и TTL не
    # истёк, но серия ещё не открыта — каст принадлежит оборванному прогону.
    decision="$(e2e_series_should_delete "$E2E_SERIES_MARKER" "$E2E_SERIES_TTL_S" \
        "$E2E_SERIES_ID" "$E2E_MARATHON_PHASE")"
    case "$decision" in
        keep)
            _series_log "🔗 серия ${E2E_SERIES_ID} активна (маркер свежее ${E2E_SERIES_TTL_S} с) — e2e-БД не тронуты, каст остаётся следующему акту (issue #5077)"
            echo "E2E_SERIES keep marker=$(basename "$E2E_SERIES_MARKER")"
            return 0
            ;;
        delete) ;;
        *)
            # Неизвестное решение — не удалять: потеря каста живой серии хуже
            # повторного прогона. Гард first поймает остаток и скажет прямо.
            _series_log "⚠️ решение по серии не распознано ('$decision') — e2e-БД не тронуты (issue #5077)"
            return 0
            ;;
    esac
    _series_log "🧹 серия не активна (маркер отсутствует, чужой серии или старше ${E2E_SERIES_TTL_S} с) — удаляю e2e-БД, чтобы следующий first стартовал с нуля (issue #5077)"
    # E2E_SPEAKERS_DB — офлайн-тест: файл на машине харнесса, робота нет.
    # Без него файл в контейнере voice-assistant, как у _e2e_speaker_profiles.
    # Офлайн-ветка удаляет тот же набор, что и живая: обе e2e-БД и их -wal/-shm.
    # Раньше memory и журналы оставались, и тест зеленел на удалении одного файла.
    if [ -n "${E2E_SPEAKERS_DB:-}" ]; then
        local voice_db="${E2E_VOICE_MEMORY_DB:-}"
        if [ -z "$voice_db" ]; then
            voice_db="$(dirname "$E2E_SPEAKERS_DB")/voice_memory.e2e.db"
        fi
        rm -f -- "$E2E_SPEAKERS_DB" "${E2E_SPEAKERS_DB}-wal" "${E2E_SPEAKERS_DB}-shm" \
            "$voice_db" "${voice_db}-wal" "${voice_db}-shm" 2>/dev/null || true
    else
        # Имена файлов зашиты: боевые /data/speakers.db и /data/voice_memory.db
        # в команду не попадают. -wal/-shm — журнал sqlite, без него файл
        # «вернётся» при следующем открытии.
        ${ROBOT_SSH} "docker exec voice-assistant bash -lc 'rm -f -- /data/speakers.e2e.db /data/speakers.e2e.db-wal /data/speakers.e2e.db-shm /data/voice_memory.e2e.db /data/voice_memory.e2e.db-wal /data/voice_memory.e2e.db-shm'" \
            >/dev/null 2>&1 || _series_log "⚠️ e2e-БД не удалились (контейнер недоступен) — следующий first честно упадёт на гарде, а не сотрёт чужой каст молча (issue #5077)"
    fi
    echo "E2E_SERIES delete"
}
# До гарда — только когда гард #5031 каст не защищает. Признаки продолжения
# (итоги прошлых актов, часть > 1) и фазы middle/last значат, что каст нужен
# следующему акту: базы не трогаем, решение остаётся за гардом и за #3972.
# first без этих признаков и одиночный прогон каст не держат — остаток
# оборванной серии (маркер протух по TTL) убираем здесь, до гарда, иначе
# гард увидит профили мёртвой серии и честно уронит чистый старт
# (run 44973642247). Живой маркер здесь даёт keep, и базы остаются.
maybe_delete_stale_series_before_guard() {
    case "$E2E_MARATHON_PHASE" in
        first|"") ;;
        *) return 0 ;;
    esac
    # Метки только пропущенных актов (RESUMED, #6838) продолжением серии не считаются.
    if [ -n "$E2E_PRIOR_STEPS" ] && prior_steps_played; then
        return 0
    fi
    local part="${E2E_MARATHON_PART:-}"
    case "$part" in
        ""|*[!0-9]*) ;;
        *) [ "$part" -le 1 ] || return 0 ;;
    esac
    delete_e2e_db_unless_series_active
}
maybe_delete_stale_series_before_guard
refuse_first_mid_series
# Часы робота — первое обращение, которое ничего не пишет. Стоит после гарда:
# first посреди серии выходит здесь, не дойдя ни до даты, ни до enter_e2e_mode.
E2E_RUN_BEFORE="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%SZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%SZ)"
case "$E2E_TTS_PROVIDER" in
    auto|yandex|minimax|silero) ;;
    *) echo "E2E_FATAL: --tts-provider='$E2E_TTS_PROVIDER' — ожидается auto|yandex|minimax|silero" >&2; exit 2 ;;
esac
# Ключ требуем ТОЛЬКО у явно выбранного облачного провайдера. В auto отсутствие
# ключа — это не фатал, а «этот кандидат пропускается» (см. resolve_tts_provider):
# silero в конце очереди не требует ключей вообще, и прогон всё равно состоится.
if [ "$E2E_TTS_PROVIDER" = "yandex" ] && [ -z "${YANDEX_API_KEY:-}" ]; then
    echo "E2E_FATAL: YANDEX_API_KEY не задан (--tts-provider=yandex)" >&2; exit 2
fi
if [ "$E2E_TTS_PROVIDER" = "minimax" ] && [ -z "${MINIMAX_API_KEY:-}" ]; then
    echo "E2E_FATAL: MINIMAX_API_KEY не задан (--tts-provider=minimax)" >&2; exit 2
fi
if [ "$E2E_TTS_PROVIDER" = "auto" ] && [ -z "${YANDEX_API_KEY:-}" ] && [ -z "${MINIMAX_API_KEY:-}" ]; then
    echo "E2E_WARN: ни YANDEX_API_KEY, ни MINIMAX_API_KEY не заданы — auto пойдёт сразу в silero" >&2
fi
if [ -z "$TEXT" ] && [ -z "$SCENARIO_FILE" ]; then
    echo "E2E_FATAL: нужен --text или --scenario" >&2; exit 2
fi

# --- issue #2750: изоляция БД дикторов для акта «Знакомство» ---------------
# Акт 2 ночного марафона (night_marathon_act2_acquaintance_*) по сценарию
# регистрирует НАСТОЯЩИЕ голосовые профили ("Саша"/"Борис") в speakers.db.
# Раньше чистую базу под это получали ssh-командой СНАРУЖИ кода перед каждым
# прогоном (подтверждено владельцем в issue #2750): бэкап боевой
# /data/speakers.db в .bak-<UTC>Z + DELETE FROM embeddings/speakers — и один
# раз это стёрло профиль живого человека через 19 минут после регистрации.
#
# Замена — параметр узла speaker_id_node (e2e_mode, bool), НЕ топик: первая
# версия этой правки заводила /voice/speaker/e2e_mode, но
# scripts/lint/seam_without_consumer.py (ADR-0021) справедливо пометил его
# новым швом без потребителя — паблишер живёт здесь, в bash, а Python-сканер
# топиков видит только src/. Включение ГАРАНТИРУЕТ пустую e2e-базу (узел сам
# стирает e2e_db_path на переходе false→true — см.
# speaker_id_node.py:_apply_e2e_mode), боевая db_path не открывается на
# запись, пока режим включён. deactivate — из trap EXIT: что бы ни случилось
# со сценарием (PASS/FAIL/обрыв), робот обязан вернуться на боевую БД для
# мастерской.
#
# ⚠️ ГДЕ ЖИВЁТ ros2 (issue #2763, замер на Vision Pi 22.09.2026)
# ------------------------------------------------------------------
# Первая редакция звала ``${ROBOT_SSH} "ros2 param set ..."`` — то есть на
# ХОСТ Vision Pi. ROS на хосте НЕТ вообще:
#
#   ls /opt/ros            → No such file or directory
#   bash -lc 'ros2 --help' → FAIL
#
# Команда возвращала rc=127, активация уходила в ветку предупреждения, и
# акт 2 спокойно ехал по боевой /data/speakers.db — ровно то, что issue
# #2750 закрывал. Защита не срабатывала НИ РАЗУ с момента мержа #2759:
# 22.09 в боевой базе мастерской нашлись синтетические «Саша» и «Борис» от
# утренних прогонов рядом с профилем живого человека.
#
# ROS живёт только внутри контейнера, в /ws/install (НЕ /ros2_ws/install).
# Все прочие два десятка обращений в этом файле уже обёрнуты в
# ``docker exec voice-assistant`` — эти два были единственным исключением.
# ``--no-daemon`` — потому что демон ros2cli на роботе периодически умирает
# и роняет CLI в ``Fault 1: !rclpy.ok()`` (видели в vision-hailo, #2703).
robot_ros() {
    # ADR-0129 вариант B: сериализуем каждый аргумент через printf %q
    # локально, затем экранируем ВСЮ команду как один аргумент для bash -lc.
    # Важно: cmd не экспортируется и не раскрывается на роботе — он уже
    # встроен в remote_cmd. eval выполняется только внутри удалённого bash.
    local cmd remote_cmd remote_cmd_quoted
    cmd="$(printf '%q ' "$@")"
    cmd="${cmd% }"
    # Дистрибутив не зашит: \${ROS_DISTRO:-lyrical} доходит до оболочки контейнера как есть (printf %q ниже)
    # и берётся из окружения образа; умолчание - как в ros_tool.sh и стартовых скриптах служб.
    remote_cmd="source /opt/ros/\${ROS_DISTRO:-lyrical}/setup.bash; source /ws/install/setup.bash; eval $cmd"
    remote_cmd_quoted="$(printf '%q' "$remote_cmd")"
    ${ROBOT_SSH} "docker exec voice-assistant bash -lc $remote_cmd_quoted"
}
# ⚠️ ЯКОРЬ — СОДЕРЖИМОЕ СЦЕНАРИЯ, А НЕ ЕГО ИМЯ (issue #2763, инцидент
# 22.09.2026, run 35729958215)
# ------------------------------------------------------------------
# Первая редакция матчилась по имени файла:
#
#     case "$1" in *night_marathon_act2_acquaintance*) return 0 ;;
#
# Но воркфлоу копирует сценарий на билд-машину под ФИКСИРОВАННЫМ именем
# (шаг «Push atomic harness + scenario to build machine»):
#
#     CMD="/tmp/e2e_voice_test.sh --scenario /tmp/e2e_scenario.json"
#
# то есть $SCENARIO_FILE здесь ВСЕГДА /tmp/e2e_scenario.json. Шаблон не
# совпадал никогда, activate_e2e_speaker_db не вызывался ни разу — молча,
# без строки в логе (отсутствие И «🧪 e2e_mode=true», И E2E_FATAL — это и
# есть симптом). Акт «Знакомство» прогона 35729958215 записал
# синтетических «Сашу» и «Бориса» в боевую /data/speakers.db рядом с
# профилями живых людей мастерской — ровно то, что закрывал issue #2750.
#
# Имя файла тут вообще не якорь: его назначает воркфлоу, а не автор
# сценария. Признак берём семантический — сценарий РЕГИСТРИРУЕТ дикторов.
# Изоляция нужна любому такому сценарию, а не конкретному акту по
# названию. Ошибиться в плюс безопасно (лишняя изоляция ничего не портит),
# в минус — нет: это запись в боевую БД мастерской.
#
# На 22.09.2026 register_speaker встречается ровно в одном сценарии
# марафона (act2_acquaintance, 8 упоминаний) — поведение то же, что
# задумывал #2759, но теперь оно действительно срабатывает.
scenario_registers_speakers() {
    [ -f "$1" ] || return 1
    grep -q 'register_speaker' "$1"
}
# --- issue #2781: изоляция БД долгосрочной памяти (voice_facts) ------------
# Изоляция дикторов выше (#2750/#2763) накрывает ТОЛЬКО speakers.db. Акт
# «Знакомство» ночного марафона и регистрирует голоса (register_speaker,
# изолировано), И называет LLM факты через memory_save (НЕ изолировано было
# до этой правки) — замер на Vision Pi 22.09.2026 нашёл 59 из 116 фактов
# боевой /data/voice_memory.db, упоминающих синтезированный каст марафона
# ("Саша не ест лук", "Борис болеет за Спартак") вперемешку с фактами живых
# людей мастерской (часть — с speaker_id=NULL, неотличимы по одному полю).
#
# Тот же паттерн, что у спикеров: якорь — СОДЕРЖИМОЕ сценария (memory_save
# упоминается в тексте сценария), не имя файла (issue #2763 — воркфлоу
# копирует сценарий под фиксированным /tmp/e2e_scenario.json, имя не несёт
# информации об авторе). Память переключает mcp_server (нода, которая
# реально исполняет memory_save, см. tools/memory.py:MemorySaveTool) —
# с #3904 не своим параметром, а как последователь общего режима e2e ниже.
scenario_writes_memory() {
    [ -f "$1" ] || return 1
    grep -q 'memory_save' "$1"
}

# --- issue #3904: ОДИН владелец режима e2e на весь марафон -----------------
# До #3904 режим жил тремя флагами с тремя временами жизни: e2e_mode у
# speaker_id_node (включал только сценарий с register_speaker), отдельный
# e2e_mode у mcp_server (register_speaker ИЛИ memory_save) и e2e_mode у
# dialog_node, и каждый снимался в trap СВОЕГО акта. Акт 3 марафона
# (inherits_previous_act=true, run 39910805388) пошёл на БОЕВУЮ speakers.db:
# trap акта 2 снял режим, а акт 3 его не включал — синтетический «Борис»
# стал «unknown», а голоса сценария опознались как живые «Дэнчик»/«Михаил».
#
# Теперь режим один (rob_box_core/e2e_mode.py): владелец — параметр
# /speaker_id_node e2e_mode (единственный, который ставит харнесс),
# последователи (mcp_server — память фактов) получают его из latched
# /e2e/mode и показывают применённое в e2e_mode_applied (только чтение).
# Время жизни — марафон, а не акт:
#   * акт с register_speaker/memory_save, не наследующий — enter_e2e_mode:
#     выкл/вкл со стиранием e2e-БД (свежий каст);
#   * наследующий акт — adopt_e2e_mode: режим ОБЯЗАН уже быть включён
#     прошлым актом; подхватывает его без стирания (каст прошлого акта на
#     месте) и отменяет таймер снятия; режима нет — E2E_FATAL, а не прогон
#     по боевой БД;
#   * trap — leave_e2e_mode: следующий акт марафона наследует этот
#     (--hold-e2e-for-next-act, решает раннер марафона — он один знает план)
#     → режим остаётся, владелец снимет его сам через E2E_HOLD_RELEASE_S,
#     если следующий акт не придёт (обрыв, дедлайн); иначе — выключить сейчас.
#   * #3972 - марафон целиком: раннер раздаёт актам --e2e-marathon-phase
#     first|middle|last (marathon_e2e_mode): стирает e2e-БД ОДИН first, акты 2b/2c
#     и дальше каст не трогают, режим снимает last; таймер владельца скользящий
#     (E2E_MARATHON_HOLD_S от начала каждого акта). Без флага - всё как выше.
# В начале каждого акта печатается E2E_PRECONDITION speaker_db=e2e|live.
#
# Значения ЧИТАЮТСЯ обратно, а не берутся из exit-кода: ros2cli печатает
# «Set parameter failed» при отказе колбэка и всё равно может выйти с 0, а
# цена ошибки — боевые БД мастерской с профилями живых людей.
E2E_MODE_FOLLOWERS="/mcp_server /dialog_node"   # ноды с rob_box_core.e2e_mode.E2EModeFollower
E2E_MODE_HELD=0                    # этот прогон держит режим: trap обязан снять или передать
E2E_HOLD_FOR_NEXT_ACT="${E2E_HOLD_FOR_NEXT_ACT:-0}"
E2E_HOLD_RELEASE_S="${E2E_HOLD_RELEASE_S:-1800}"
E2E_FOLLOWER_WAIT_S="${E2E_FOLLOWER_WAIT_S:-10}"
# #3972: запас владельца на марафонный режим, секунд от НАЧАЛА каждого акта (скользящий): обрыв раннера
# вернёт робота на боевые БД сам, а акт (до 45 мин) таймер посреди прогона не снимет.
E2E_MARATHON_HOLD_S="${E2E_MARATHON_HOLD_S:-10800}"

_read_e2e_mode() {
    robot_ros "ros2 param get /speaker_id_node e2e_mode --no-daemon" 2>/dev/null \
        | grep -aoE 'Boolean value is: (True|False)' | tail -1
}
_set_e2e_mode() {  # $1 = true|false — единственная запись режима в харнессе
    robot_ros "ros2 param set /speaker_id_node e2e_mode $1 --no-daemon" >/dev/null 2>&1
}
_read_e2e_applied() {  # $1 = нода-последователь
    robot_ros "ros2 param get $1 e2e_mode_applied --no-daemon" 2>/dev/null \
        | grep -aoE 'Boolean value is: (True|False)' | tail -1
}
_wait_e2e_followers() {  # $1 = True|False; rc 1 + имя ноды в stdout — не применила
    local want="$1" node tries
    for node in $E2E_MODE_FOLLOWERS; do
        tries=0
        until [ "$(_read_e2e_applied "$node")" = "Boolean value is: $want" ]; do
            tries=$((tries + 1))
            if [ "$tries" -ge "$E2E_FOLLOWER_WAIT_S" ]; then
                echo "$node"
                return 1
            fi
            sleep 1
        done
    done
    return 0
}
_set_e2e_release_after() {  # $1 = целые секунды (0 — отменить таймер снятия); rc 0 — владелец подтвердил
    local want="$1.0"
    robot_ros "ros2 param set /speaker_id_node e2e_release_after_s $want --no-daemon" >/dev/null 2>&1
    [ "$(robot_ros "ros2 param get /speaker_id_node e2e_release_after_s --no-daemon" 2>/dev/null \
        | grep -aoE 'Double value is: [0-9.]+' | tail -1)" = "Double value is: $want" ]
}
_e2e_followers_or_fatal() {  # $1 = True|False, $2 = что было бы без режима
    local stuck
    stuck="$(_wait_e2e_followers "$1")" && return 0
    echo "E2E_FATAL: $stuck не применил режим e2e владельца (e2e_mode_applied≠$1 за ${E2E_FOLLOWER_WAIT_S} с) — $2 (issue #3904)" >&2
    echo "           проверь вручную: ssh <robot> \"docker exec voice-assistant /ros_scripts/ros_tool.sh ros2 param get $stuck e2e_mode_applied --no-daemon\"" >&2
    exit 2
}
enter_e2e_mode() {
    # Issue #2890 — узлы стирают e2e-БД только на переходе false→true. Режим,
    # оставленный прошлым прогоном (или его таймером снятия), сделал бы
    # включение no-op, и акт унаследовал бы чужой каст — выключаем и проверяем.
    case "$(_read_e2e_mode)" in
        *True*)
            log "⚠️ e2e-режим остался включён с прошлого прогона — выключаю, чтобы включение стёрло e2e-БД заново"
            _set_e2e_mode false
            case "$(_read_e2e_mode)" in
                *False*) ;;
                *)
                    echo "E2E_FATAL: speaker_id_node не выключил застрявший e2e_mode — e2e-БД не будут стёрты перед актом (issue #2890)" >&2
                    exit 2
                    ;;
            esac
            ;;
    esac
    _set_e2e_mode true
    case "$(_read_e2e_mode)" in
        *True*) E2E_MODE_HELD=1 ;;
        *)
            # Фатал, не предупреждение: лучше не прогнать акт совсем, чем
            # прогнать его по боевой базе (issue #2750).
            echo "E2E_FATAL: не удалось включить e2e_mode у speaker_id_node — сценарий писал бы в боевую /data/speakers.db" >&2
            echo "           проверь вручную: ssh <robot> \"docker exec voice-assistant /ros_scripts/ros_tool.sh ros2 param get /speaker_id_node e2e_mode --no-daemon\"" >&2
            exit 2
            ;;
    esac
    _e2e_followers_or_fatal True "сценарий писал бы факты memory_save в боевую /data/voice_memory.db"
    log "🧪 e2e-режим включён (владелец /speaker_id_node, последователи: $E2E_MODE_FOLLOWERS) — e2e-БД стёрты, боевые /data/speakers.db и /data/voice_memory.db не тронуты"
}
adopt_e2e_mode() {
    case "$(_read_e2e_mode)" in
        *True*) ;;
        *)
            echo "E2E_PRECONDITION speaker_db=live"
            echo "E2E_FATAL: акт наследует прошлый (inherits_previous_act=true), а режим e2e снят — голоса сценария опознавались бы по боевой /data/speakers.db как живые люди мастерской. Наследующий акт гоняется только марафоном после своего предшественника (scripts/e2e/run_night_marathon.sh, issue #3904)" >&2
            exit 2
            ;;
    esac
    E2E_MODE_HELD=1
    if ! _set_e2e_release_after 0; then
        echo "E2E_FATAL: speaker_id_node не подтвердил отмену таймера снятия e2e-режима (e2e_release_after_s≠0.0) — режим снялся бы посреди акта (issue #3904)" >&2
        exit 2
    fi
    _e2e_followers_or_fatal True "сценарий писал бы факты memory_save в боевую /data/voice_memory.db"
    log "🔗 e2e-режим подхвачен от прошлого акта: таймер снятия отменён, e2e-БД не стёрты — каст прошлого акта на месте"
}
marathon_e2e_mode() {  # $1 = first|middle|last — режим держит раннер марафона (#3972)
    # #5077: живая серия обновляет mtime маркера на каждом акте. Без этого TTL
    # истёк бы посреди длинного марафона и снятие режима унесло бы каст (#3972).
    # Пустой E2E_SERIES_ID — прогон без серии, маркера нет, и это правильно:
    # одиночный прогон каст не держит, снятие режима e2e-БД удалит.
    # «opened» пишется здесь, а не до гарда: до этого места доходит только акт,
    # прошедший refuse_first_mid_series. Оборванный first сюда не доходит, его
    # маркер остаётся без второй строки, и повтор той же серии видит серию
    # неоткрытой — даже если id совпал и TTL не истёк (повтор через 2 ч 04 мин,
    # run 44973642247).
    if [ -n "$E2E_SERIES_ID" ]; then
        if ! e2e_series_marker_touch "$E2E_SERIES_MARKER" "$E2E_SERIES_ID"; then
            echo "E2E_FATAL: маркер серии не записан ($E2E_SERIES_MARKER, issue #5077)" >&2
            echo "           без него снятие режима не отличит живую серию от оборванной" >&2
            exit 2
        fi
        if ! e2e_series_marker_opened "$E2E_SERIES_MARKER" "$E2E_SERIES_ID"; then
            echo "E2E_FATAL: маркер серии не открыт ($E2E_SERIES_MARKER, issue #5077)" >&2
            echo "           повтор first не отличит оборванный прогон от живой серии" >&2
            exit 2
        fi
    fi
    # Одно включение на марафон: first стирает e2e-БД (свежий каст), остальные акты каст не трогают —
    # иначе акты 2b/2c стирали Сашу и Бориса из акта 2, и в акте 3 диктор был unknown (разбор 23.10, §1.B).
    local phase="$1"
    if [ "$phase" = "last" ]; then   # режим снимет trap этого акта, а не «передаст» дальше
        E2E_MODE_HELD=1
        E2E_HOLD_FOR_NEXT_ACT=0
    fi
    if [ "$phase" = "first" ]; then
        enter_e2e_mode
    else
        case "$(_read_e2e_mode)" in
            *True*) ;;
            *)
                echo "E2E_PRECONDITION speaker_db=live"
                echo "E2E_FATAL: акт марафона (phase=$phase) идёт после first, а режим e2e снят (таймер владельца, перезапуск ноды или акт first не выполнялся) — голоса сценария опознавались бы по боевой /data/speakers.db как живые люди мастерской (issue #3972)" >&2
                exit 2
                ;;
        esac
        _e2e_followers_or_fatal True "сценарий писал бы факты memory_save в боевую /data/voice_memory.db"
    fi
    if ! _set_e2e_release_after "$E2E_MARATHON_HOLD_S"; then
        echo "E2E_FATAL: speaker_id_node не принял таймер снятия e2e-режима (${E2E_MARATHON_HOLD_S} с) — оборванный марафон оставил бы робота на e2e-БД без срока (issue #3972)" >&2
        exit 2
    fi
    [ "$phase" = "last" ] || E2E_MODE_HELD=0
    log "🔗 e2e-режим марафона (phase=$phase): e2e-БД $([ "$phase" = "first" ] && echo 'стёрты один раз' || echo 'НЕ стёрты, каст прошлых актов на месте'); таймер владельца ${E2E_MARATHON_HOLD_S} с, $([ "$phase" = "last" ] && echo 'режим снимет этот акт' || echo 'режим остаётся следующему акту')"
}
leave_e2e_mode() {
    [ "$E2E_MODE_HELD" = "1" ] || return 0
    E2E_MODE_HELD=0
    if [ "$E2E_HOLD_FOR_NEXT_ACT" = "1" ]; then
        if _set_e2e_release_after "$E2E_HOLD_RELEASE_S"; then
            log "🔗 e2e-режим оставлен следующему акту марафона (он наследует этот): снимет последний акт или таймер владельца через ${E2E_HOLD_RELEASE_S} с"
            echo "E2E_MODE held_for_next_act release_after_s=${E2E_HOLD_RELEASE_S}"
            return 0
        fi
        log "⚠️ speaker_id_node не принял таймер снятия — выключаю e2e-режим сейчас (следующий акт честно упадёт на E2E_PRECONDITION, а не оставит робота на e2e-БД без срока)"
    fi
    _set_e2e_mode false
    case "$(_read_e2e_mode)" in
        *False*)
            log "🧪 e2e-режим выключен — вернулись на боевые /data/speakers.db и /data/voice_memory.db"
            ;;
        *)
            # Робот остался на e2e-базе: в мастерской он перестанет узнавать
            # живых людей. Это обязано быть видно в отчёте прогона.
            log "❌ ВНИМАНИЕ: speaker_id_node НЕ вышел из e2e-режима — робот сейчас на e2e-БД и не узнаёт живых людей!"
            log "   почини вручную: ssh <robot> \"docker exec voice-assistant /ros_scripts/ros_tool.sh ros2 param set /speaker_id_node e2e_mode false --no-daemon\""
            ;;
    esac
    local stuck
    stuck="$(_wait_e2e_followers False)" \
        || log "❌ ВНИМАНИЕ: $stuck не вернулся на боевую БД (e2e_mode_applied≠False) — долгосрочная память пишется в e2e-базу!"
    echo "E2E_MODE off"
    # #5077: режим снят — e2e-БД больше некому держать, если серия мертва или
    # чужая. Та же серия со свежим маркером каст не трогает: его подхватит
    # следующий акт. middle/last сюда не доходят (E2E_MODE_HELD=0), каст посреди
    # серии не теряется.
    delete_e2e_db_unless_series_active
}

# --- issue #2890: изоляция АКТА, а не только БД дикторов --------------------
# До этой правки акт был изолирован только по speakers.e2e.db. Окно ходов
# LLM в dialog_node переживало переход между актами, а e2e-память фактов
# включалась лишь сценариям с memory_save. Прогон акта 2b 35903232434 сразу
# после акта 2 35900007906: в контексте LLM стоял ход акта 2 «[Spkr:Саша]
# поищи … про чай», и новой Саше (профиль 5baad325; старая 243092d7 стёрта)
# робот сказал факт старой — «зелёный чай без сахара и лук ни в каком виде».
#
# Теперь в начале КАЖДОГО прогона сценария (isolate_act_start):
#   1. окно диалога сбрасывается молча — сервисом /dialog/control (reset,
#      set_by=tars); без ok=True в ответе — FATAL (reset_dialog_v2_session_for_act);
#   2. сценарий, который стирает каст дикторов (register_speaker), стирает
#      и e2e-память фактов: факты о стёртых людях — тот же каст.
#
# Намеренная зависимость от предыдущего акта — ТОЛЬКО явным флагом сценария
# ``"inherits_previous_act": true`` (генерируемые акты 3-10 ночного марафона:
# манифест «акт N опирается на состояние актов < N», акт 10 пересказывает
# всю ночь). Флаг не спасает от стирания БД и несовместим с register_speaker:
# акт, стирающий каст, не может наследовать разговор об этом касте.

# rc: 0 — наследует, 1 — нет (или файла нет), 2 — ошибка схемы (не булево).
scenario_inherits_previous_act() {
    [ -f "$1" ] || return 1
    python3 - "$1" <<'PY'
import json, sys
try:
    with open(sys.argv[1], encoding="utf-8") as fh:
        data = json.load(fh)
except Exception:
    sys.exit(1)
value = data.get("inherits_previous_act", False) if isinstance(data, dict) else False
if value is True:
    sys.exit(0)
if value is False:
    sys.exit(1)
print(f"E2E_FATAL: inherits_previous_act обязан быть true|false, а не {value!r} (issue #2890)", file=sys.stderr)
sys.exit(2)
PY
}
# --- диалог v2 (единственный движок, #4354 A4) ------------------------------
# Диалог ведёт dialog_node: сессию сбрасывает сервис /dialog/control (reset,
# set_by=tars), а текст ходов для приёмки (turn_metrics.py --db,
# honesty_audit.py --db) пишется в e2e-БД только при e2e_mode и пути ВНЕ /data
# (rob_box_dialog.e2e_events). Ноды v1 нет и опрашивать нечего.
E2E_DIALOG_DB_PATH="${E2E_DIALOG_DB_PATH:-/tmp/e2e_dialog/dialog_events_${RUN_ID:-local}.db}"
E2E_DIALOG_DB_ACTIVATED=0
_read_dialog_param() {  # $1 = имя параметра /dialog_node → True|False|строка
    robot_ros "ros2 param get /dialog_node $1 --no-daemon" 2>/dev/null \
        | grep -aoE '(Boolean|String) value is: .*' | tail -1 | sed -E 's/^(Boolean|String) value is: //'
}
reset_dialog_v2_session_for_act() {
    local out
    out="$(robot_ros "/ros_scripts/ros_tool.sh -t 30 ros2 service call /dialog/control rob_box_dialog_msgs/srv/DialogControl '{action: 2, set_by: tars}'" 2>&1)"
    if printf '%s' "$out" | grep -q 'ok=True'; then
        log "🧹 dialog_node (v2): новая сессия перед актом (/dialog/control reset, $(printf '%s' "$out" | grep -oE 'epoch=[0-9]+' | tail -1)) — ходы прошлых актов LLM не увидит"
        return 0
    fi
    echo "E2E_FATAL: dialog_node (v2) не подтвердил сброс сессии перед актом (/dialog/control reset без ok=True) — акт увидел бы ходы прошлого акта (issue #2890)" >&2
    printf '%s\n' "$out" | tail -3 >&2
    exit 2
}
activate_e2e_dialog_db() {
    case "$E2E_DIALOG_DB_PATH" in
        /data | /data/*)
            echo "E2E_FATAL: E2E_DIALOG_DB_PATH=$E2E_DIALOG_DB_PATH внутри боевой /data — e2e-БД ходов только вне неё" >&2
            exit 2 ;;
    esac
    # #3904: журнал ходов включает сам непустой путь (своего e2e_mode у
    # dialog_node больше нет — режим e2e робота один, у /speaker_id_node).
    # Колбэк параметров ноды переоткрывает БД по значению, которое ещё не
    # записано (rclpy пишет его после колбэка): второй set того же пути
    # переоткрывает БД с уже записанным путём.
    robot_ros "ros2 param set /dialog_node e2e_db_path $E2E_DIALOG_DB_PATH --no-daemon" >/dev/null 2>&1
    robot_ros "ros2 param set /dialog_node e2e_db_path $E2E_DIALOG_DB_PATH --no-daemon" >/dev/null 2>&1
    if [ "$(_read_dialog_param e2e_db_path)" = "$E2E_DIALOG_DB_PATH" ]; then
        E2E_DIALOG_DB_ACTIVATED=1
        log "🧪 dialog_node: e2e_db_path задан — текст ходов пишется в e2e-БД вне /data"
        echo "E2E_DIALOG_DB ${E2E_DIALOG_DB_PATH}"
        return 0
    fi
    log "⚠️ dialog_node: e2e-БД не включилась (e2e_db_path не прочитался обратно) — метрик хода по этому акту не будет"
    echo "E2E_DIALOG_DB off"
}
deactivate_e2e_dialog_db() {
    [ "$E2E_DIALOG_DB_ACTIVATED" = "1" ] || return 0
    robot_ros "ros2 param set /dialog_node e2e_db_path '' --no-daemon" >/dev/null 2>&1
    robot_ros "ros2 param set /dialog_node e2e_db_path '' --no-daemon" >/dev/null 2>&1
    log "🧪 dialog_node: e2e_db_path='$(_read_dialog_param e2e_db_path)' — запись ходов остановлена, БД осталась в контейнере: $E2E_DIALOG_DB_PATH"
}
isolate_act_start() {  # $1 = файл сценария
    local scenario="$1" inherits=0 registers=1 memory=1
    scenario_inherits_previous_act "$scenario" || inherits=$?
    [ "$inherits" = "2" ] && exit 2
    scenario_registers_speakers "$scenario" && registers=0
    scenario_writes_memory "$scenario" && memory=0
    if [ "$inherits" = "0" ] && [ "$registers" = "0" ]; then
        echo "E2E_FATAL: сценарий регистрирует дикторов (стирает каст) и при этом inherits_previous_act=true — наследовать разговор о стёртом касте нельзя (issue #2890)" >&2
        exit 2
    fi
    # Issue #3904 — режим e2e один (см. enter/adopt/leave_e2e_mode выше), ДО
    # первого шага. Якорь — СОДЕРЖИМОЕ сценария (issue #2763), не имя файла:
    # register_speaker (#2750) или memory_save (#2781) — свежий режим со
    # стиранием e2e-БД; наследующий акт — режим прошлого акта, без стирания.
    if [ -n "$E2E_MARATHON_PHASE" ]; then
        marathon_e2e_mode "$E2E_MARATHON_PHASE"
        echo "E2E_PRECONDITION speaker_db=e2e"
    elif [ "$inherits" = "0" ]; then
        adopt_e2e_mode
        echo "E2E_PRECONDITION speaker_db=e2e"
    elif [ "$registers" = "0" ] || [ "$memory" = "0" ]; then
        enter_e2e_mode
        echo "E2E_PRECONDITION speaker_db=e2e"
    else
        case "$(_read_e2e_mode)" in
            *True*)
                log "ℹ️ акт без записи в БД дикторов/памяти, а e2e-режим держит таймер прошлого акта — акт идёт на e2e-БД"
                echo "E2E_PRECONDITION speaker_db=e2e" ;;
            *) echo "E2E_PRECONDITION speaker_db=live" ;;
        esac
    fi
    if [ "$inherits" = "0" ]; then
        log "🔗 акт наследует окно диалога прошлого акта (inherits_previous_act=true) — сброс сессии пропущен намеренно"
        # #5548: без сброса нет и возврата голоса по умолчанию (ADR-0150 A10), а прошлый акт вернул голос владельца
        use_robot_default_voice_for_act
    else
        reset_dialog_v2_session_for_act
    fi
    activate_e2e_dialog_db
}

# --- issue #2809 — node_params: сценарий форсирует зону сомнения переспроса --
# Акт «переспрос личности» (night_marathon_act2b_identity_question) должен
# ГАРАНТИРОВАННО попасть в зону tentative (single/contested), а не confident —
# синтетические голоса MiniMax опознаются 0.87-0.96, выше band_high=0.80 по
# умолчанию, и переспрос почти никогда не случается на синтетике. Top-level
# поле сценария ``node_params`` форсирует конкретный параметр конкретного
# узла на время акта:
#
#   "node_params": {"/speaker_id_node": {"name_confidence_band_high": 0.99}}
#
# Реализация (apply_node_params/restore_node_params/_ros2_param_*) вынесена в
# e2e_voice_lib.sh — она чистые функции (никакого ENV на этапе source),
# юнит-тестируется отдельно от главного скрипта (scripts/testing/
# test_e2e_node_params.sh, robot_ros() подменяется стабом через
# ROBOT_SSH_OVERRIDE, как и весь остальной харнесс).
#
# Контракт (тот же принцип честности, что e2e_mode выше): значение не
# ВЕРИТСЯ на слово exit-коду ``ros2 param set`` — его читают ОБРАТНО и
# сравнивают с запрошенным, иначе колбэк параметров мог отклонить значение
# (или узел вообще не перехватывать этот параметр — см. issue #2809 fix в
# speaker_id_node.parameters_callback) и харнесс решил бы, что переопределение
# сработало, хотя оно тихо провалилось. Восстановление — К ИСХОДНОМУ
# значению, ПРОЧИТАННОМУ ДО изменения (не к хардкоду в этом файле), и делается
# ИЗ trap EXIT — что бы ни случилось со сценарием (PASS/FAIL/обрыв связи),
# узел обязан вернуться на калиброванное 0.80/0.15, иначе следующий прогон на
# этом же роботе (или живая мастерская, если робот не был перезапущен)
# получит зону сомнения, растянутую до 0.99, и все живые люди станут
# "tentative".
E2E_NODE_PARAM_ORIGINALS_FILE="${OUT_DIR}/.node_param_originals.tsv"
: > "$E2E_NODE_PARAM_ORIGINALS_FILE" 2>/dev/null || true

# --- helpers ----------------------------------------------------------------
log() { echo ">>> $*"; }

# mark_fail_kind() — запоминает самую информативную причину FAIL.
# Приоритет: feature > infra > llm_error > synth > no_reaction
# (feature не понижается).
# emit_step() — единственная точка публикации результата шага.
# Кроме stdout-маркера (контракт пост-валидатора, ADR-0015) дописывает строку
# в steps.jsonl. Раньше счёта шагов не существовало вообще: любой FAIL ронял
# весь прогон через `PASS=0; break`, а сколько шагов реально прошло — нигде не
# сохранялось. Человек видел только PASS/FAIL и не мог отличить «робот умер на
# первом шаге» от «10 из 11 прошло, споткнулись на последнем».
#
# Дубли по label — норма: run_step печатает свой FAIL, а scenario-цикл потом
# печатает итог шага. Сводка берёт ПОСЛЕДНЮЮ запись на label (см. write_summary).
emit_step() {  # $1="<label> <STATUS> [detail]"
    echo "E2E_STEP $1"
    ensure_outdir
    python3 - "$1" "$OUT_DIR/steps.jsonl" <<'PY'
import sys, json, time
parts = sys.argv[1].split(None, 2)
record = {
    "label": parts[0] if parts else "",
    "status": parts[1] if len(parts) > 1 else "",
    "detail": parts[2] if len(parts) > 2 else "",
    "at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
}
with open(sys.argv[2], "a", encoding="utf-8") as fh:
    fh.write(json.dumps(record, ensure_ascii=False) + "\n")
PY
}

mark_fail_kind() {  # $1=kind
    local kind="$1"
    case "$kind" in
        feature)     E2E_FAIL_KIND="feature" ;;
        # infra — звук не доехал до STT (audio_node отбросил фразу по длине /
        # захват мёртв / нет ReSpeaker). Ставится выше llm_error/synth/
        # no_reaction, потому что при таком отказе робот-логика вообще не
        # исполнялась и обвинять её нельзя (run 35658231116: `FAIL backlog_miss`
        # при `Речь отклонена: 17.37с`). Ниже feature: если в том же прогоне
        # есть настоящий acceptance-фейл, он актуальнее для разбора.
        infra)       [ "$E2E_FAIL_KIND" = "feature" ] || E2E_FAIL_KIND="infra" ;;
        llm_error)   { [ "$E2E_FAIL_KIND" = "feature" ] || [ "$E2E_FAIL_KIND" = "infra" ]; } || E2E_FAIL_KIND="llm_error" ;;
        synth)       { [ "$E2E_FAIL_KIND" = "feature" ] || [ "$E2E_FAIL_KIND" = "infra" ] || [ "$E2E_FAIL_KIND" = "llm_error" ]; } || E2E_FAIL_KIND="synth" ;;
        # stand (#4608) — сбой СТЕНДА (PulseAudio на машине воспроизведения): фраза не сыграна или сервер звука
        # недоступен. Робот тут не виноват и не судится; ниже synth, выше no_reaction (слабый дефолт).
        stand)       { [ "$E2E_FAIL_KIND" = "feature" ] || [ "$E2E_FAIL_KIND" = "infra" ] || [ "$E2E_FAIL_KIND" = "llm_error" ] || [ "$E2E_FAIL_KIND" = "synth" ]; } || E2E_FAIL_KIND="stand" ;;
        no_reaction) { [ -z "$E2E_FAIL_KIND" ] || [ "$E2E_FAIL_KIND" = "stand" ]; } && E2E_FAIL_KIND="${E2E_FAIL_KIND:-no_reaction}" ;;
    esac
}

# BUG-B (t_f0612a43): имя wav файла строится из ${label} и идёт в heredoc-Python
# synth_yandex, а также в paplay/ffmpeg. Раньше, если label содержал кириллицу
# и/или спец-символы (,?!«»), имя файла получалось невалидным для оболочки
# (pathname expansion ломал '?', запятая в Python heredoc путала аргументы),
# и synth_yandex возвращал YANDEX_EMPTY / permission denied с текстом вместо
# voice — шаг помечался FAIL synth без реального запуска команды.
#
# Фикс: транслитерация + ASCII slug ДО подстановки в out_wav. Исходный label
# сохраняется для логов и transcript.json (человекочитаемость).
#
# Реализация: safe_label определена в отдельном файле e2e_voice_lib.sh,
# чтобы можно было source'ить её из unit-тестов без побочных эффектов
# (source основного файла выполняет main flow и валится на проверке ENV).
SCRIPT_DIR_E2E="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "$SCRIPT_DIR_E2E/e2e_voice_lib.sh"
# ADR-0029 §2.3 wake-gate pre-flight helpers (retro t_be491fba). Source'ится
# ПОСЛЕ e2e_voice_lib.sh, но ДО любых операций с docker logs. Pure functions
# only — никакого main flow, никакого чтения ENV.
# shellcheck disable=SC1091
source "$SCRIPT_DIR_E2E/e2e_voice_wake_gate.sh"
# Issue #3857: ожидание событий робота живёт в e2e_events.py рядом с харнессом. На 249 его кладёт
# шаг workflow "Push atomic harness"; без файла опрос молча крутился до потолка (run 39847097177).
if [ "${E2E_EVENT_WAITS:-1}" != "0" ] && [ ! -f "${E2E_EVENTS_PY:-$SCRIPT_DIR_E2E/e2e_events.py}" ]; then
    echo "E2E_FATAL: нет модуля ${E2E_EVENTS_PY:-$SCRIPT_DIR_E2E/e2e_events.py} -- workflow не скопировал e2e_events.py на билд-машину" >&2
    exit 2
fi

# bug(run 35658231116, 22.09.2026): этот блок стоял на строке ~124 — ДО
# парсинга аргументов (--scenario разбирается ниже, ~300) и ДО source
# e2e_voice_wake_gate.sh (~397). Под set -u обращение ${SCENARIO_FILE:-}
# не падало, а молча резолвилось в пустую строку, поэтому условие
# `[ -n "${SCENARIO_FILE:-}" ]` было ВСЕГДА ложным: любой scenario-прогон
# уходил в else-ветку, форсил WAKE_GATE_CLEARED=1 и писал в артефакт
# "single-text mode — preflight N/A". Проверено на живом прогоне
# 35658231116 (запуск был --scenario, а wake_gate_preflight.json содержал
# именно этот single-text reason). Следствие: SKIP-гард для
# expect="wake-gated" (ADR-0029 §2.3) не срабатывал никогда, и cold-start
# wake-gate флак краснел как acceptance/feature-fail — ровно тот
# misdiagnosis, против которого фича и делалась (ретро t_be491fba).
# Второй слой той же ошибки: run_wake_gate_preflight определяется в либе
# строкой выше — из старого места она была ещё и не видна.
# --- ADR-0029 §2.3: wake-gate pre-flight probe ----------------------------
# Retro t_be491fba: rounds 215-222 voice_core_suite_v1 показали fail-streak
# 3/3+ на cold-start wake-gate. dj02_stop_music шаг имеет ✅ ПОЛНЫЙ ЦИКЛ
# (акцепт + LLM + TTS) + PATTERN_MISS stop_music → aggregate GATE-1 фейлит
# "expected tool calls not invoked: stop_music". Root cause = cold-start
# wake-gate (TRANSCRIPT[dj02] = «стоп музыка» без «Робот»), а не LLM race
# как было misdiagnosed в t_9d229634.
#
# Probe: проверяем docker logs с момента E2E_RUN_BEFORE — есть ли ЛЮБОЕ
# ПРИНЯТО с wake-prefix (Робот/Робокс). Если нет → cold-start не пройден →
# step.expect="wake-gated" помечаются SKIP, не FAIL (backlog-аккумулятор
# копит «обот»/«как дела» без wake — это by design, не bug).
#
# Артефакт: $OUT_DIR/wake_gate_preflight.json — verdict, checked_at, before,
# reason, error. CI / ревью читают его для доказательства «это cold-start
# flake, а не acceptance fail».
WAKE_GATE_PREFLIGHT_FILE="${OUT_DIR}/wake_gate_preflight.json"
WAKE_GATE_CLEARED=0   # 1 = cold-start cleared, 0 = not cleared, 2 = probe error
# 1 = первый wake-gated шаг уже отыгран как cold-start проба. См. каскад-гард
# в run_step: без него непройденный гейт уводил в SKIP ВСЕ wake-gated шаги,
# потому что акцепта, который его откроет, взяться было неоткуда.
WAKE_GATE_PROBE_SPENT=0
# Сколько шагов РЕАЛЬНО пропущено из-за непройденного wake-gate. Именно это, а
# не сам факт «гейт не прогрелся», оправдывает пропуск агрегатного GATE-1:
# иначе оправдание применяется там, где оправдывать нечего (см. блок GATE-1
# SKIP-логики ниже и разбор прогона 35665111906).
WAKE_GATE_SKIPPED_STEPS=0
WAKE_GATE_PREFLIGHT_REASON=""
# Под set -u SCENARIO_FILE может быть не задан (single-text mode). Используем
# ${SCENARIO_FILE:-} для безопасного обращения.
if [ -n "${SCENARIO_FILE:-}" ]; then
    log "WAKE-GATE-PREFLIGHT: probe before=${E2E_RUN_BEFORE}"
    run_wake_gate_preflight "$E2E_RUN_BEFORE" "$WAKE_GATE_PREFLIGHT_FILE"
    case $? in
        0)  WAKE_GATE_CLEARED=1
            WAKE_GATE_PREFLIGHT_REASON="cold-start cleared"
            log "WAKE-GATE-PREFLIGHT: ✅ cold-start cleared" ;;
        1)  WAKE_GATE_CLEARED=0
            WAKE_GATE_PREFLIGHT_REASON="cold-start NOT cleared"
            log "WAKE-GATE-PREFLIGHT: ⚠️ cold-start NOT cleared — wake-gated steps will SKIP" ;;
        2)  WAKE_GATE_CLEARED=2
            WAKE_GATE_PREFLIGHT_REASON="probe error"
            log "WAKE-GATE-PREFLIGHT: ❌ probe error (no ROBOT_SSH / docker logs) — treating as not-cleared" ;;
    esac
else
    # single-text mode: preflight не применим (одиночный wake-step не
    # требует cold-start gate — он и ЕСТЬ cold-start probe). Пишем
    # минимальный JSON, чтобы артефакт всегда был.
    WAKE_GATE_CLEARED=1
    mkdir -p "$OUT_DIR"
    printf '{\n  "cleared": true,\n  "checked_at": "%s",\n  "before": "%s",\n  "reason": "single-text mode — preflight N/A (per-step wake-gated handled by run_step retry loop)",\n  "error": null\n}\n' \
        "$(date -u +%Y-%m-%dT%H:%M:%SZ)" \
        "$E2E_RUN_BEFORE" \
        > "$WAKE_GATE_PREFLIGHT_FILE"
fi


# --- ADR-0022 GATE-1 acceptance.json (gating only) -------------------------
# Issue #2300 (09.09.2026): auto-discovery списка кандидатов
# (acceptance.json / <base>_acceptance.json / <prefix>_acceptance_v<N>.json)
# теперь живёт ТОЛЬКО в agent-flow-e2e-process.sh:resolve_acceptance_candidate().
# Это единственный резолвер в системе — раньше та же логика дублировалась
# здесь (issue #1452 / #1456 / #1551 исторические false-FAIL из-за рассинхрона
# harness ↔ deploy-side). Контракт: e2e-process резолвит один раз и
# передаёт путь явно через `-f acceptance_file=<path>` в workflow input →
# env ACCEPTANCE_FILE → сюда. Харнесс читает как есть, без fallback-поиска.
#
# Gating оставлен как guard для ручного запуска workflow (без e2e-process):
# scenario.json задан + acceptance.json отсутствует + не --acceptance-skip
# → FAIL (ADR-0022 §4.1 R1: smoke-false-PASS).
# Single-shot --text без scenario не требует acceptance (legitimate smoke).
if [ -n "$SCENARIO_FILE" ] && [ -z "$ACCEPTANCE_FILE" ] && [ "$ACCEPTANCE_SKIP" != "1" ]; then
    log "❌ GATE-1 FAIL: --scenario задан, но ACCEPTANCE_FILE не передан"
    log "   Контракт ADR-0022 §4.1 / issue #2300: путь к acceptance.json"
    log "   должен резолвиться на deploy-стороне (agent-flow-e2e-process.sh:"
    log "   resolve_acceptance_candidate), а не здесь. Этот запуск либо"
    log "   ручной (workflow_dispatch без e2e-process) — укажи --acceptance <path>"
    log "   явно, либо e2e-process не отрезолвил путь (см. его логи)."
    log "   Ожидаемые кандидаты в <dir(scenario)>:"
    log "     1) acceptance.json"
    log "     2) <scenario_basename>_acceptance.json"
    log "     3) <scenario_prefix>_acceptance.json  (prefix = strip _v<N>/_suite)"
    log "     4) <scenario_prefix>_acceptance_v<N>.json"
    log "   Обход (НЕ рекомендуется): --acceptance-skip"
    log "   Подробнее: docs/adr/removed.md#0022-process-e2e-done-gates §4.1"
    mkdir -p "$OUT_DIR"
    cat > "$OUT_DIR/acceptance.json" <<EOF
{
  "gate": "GATE-1",
  "pass": false,
  "reason": "scenario.json provided but ACCEPTANCE_FILE env not set (issue #2300: auto-discovery is e2e-process-only)",
  "scenario_file": "$SCENARIO_FILE",
  "hint": "agent-flow-e2e-process.sh:resolve_acceptance_candidate resolves the acceptance path; harness reads it via env ACCEPTANCE_FILE. Manual runs must pass --acceptance <path> explicitly."
}
EOF
    echo "E2E_GATE1_MISSING_ACCEPTANCE"
    exit 1
fi

# --- ADR-0022 GATE-1 aggregate (top-level) ----------------------------------
# Возвращает 0 если PASS, 1 если FAIL.
# В отличие от per-step check_acceptance(), эта функция анализирует ВСЕ
# логи voice-assistant за весь прогон (агрегированно) и сверяет с
# top-level expected_tool_calls + must_not_call.
#
# Контракт acceptance.json:
#   expected_tool_calls: list[str]  — каждый должен встретиться хотя бы 1 раз
#   must_not_call:        list[str]  — НИ ОДНОГО не должно встретиться
#
# Пишет $OUT_DIR/acceptance.json (перезаписывает per-step формат, если
# был). Формат совместим с ADR-0022 §4.1.
check_gate1_aggregate() {  # $1=acceptance_file_path $2=before_rfc3339
    local acc_file="$1" before="${2:-$(date -u +%Y-%m-%dT%H:%M:%SZ)}"
    if [ ! -f "$acc_file" ]; then
        log "GATE-1: ❌ acceptance.json не найден: $acc_file"
        return 1
    fi

    local logs logs_file
    logs="$(${ROBOT_SSH} "docker logs voice-assistant --since '${before}' 2>&1" 2>/dev/null || echo '')"
    # Логи всего прогона могут превысить ARG_MAX (~2MB): передача через
    # env-переменную `LOGS="$logs" python3` падала с «Argument list too long»
    # (e2e run 32595628905, line 371 → пустой acceptance.json → GATE-1 ❌).
    # Пишем логи в файл и читаем их в Python из файла.
    logs_file="$OUT_DIR/.gate1_logs.txt"
    printf '%s' "$logs" > "$logs_file"

    # Парсим + валидируем acceptance.json в Python → пишем acceptance.json
    # с verdict в OUT_DIR.
    ACCEPTANCE_FILE="$acc_file" LOGS_FILE="$logs_file" \
        PYTHONPATH="$SCRIPT_DIR_E2E${PYTHONPATH:+:$PYTHONPATH}" \
        python3 - <<'PY' > "$OUT_DIR/acceptance.json"
import json, os, re, sys
# «тул вызван» != «тул есть в списке доступных»: dialog_node печатает
# tools(56) и системный промпт на каждом ходе (см. e2e_tool_match.py).
from e2e_tool_match import tool_invoked, strip_llm_request_dump
# Issue #2406: для discovery-тул ассерта нужен порядок «tool ДО voice».
from e2e_tool_match import (
    first_invocation_position,
    first_voice_cycle_position,
    TOOL_NAME_RE,
)

acc_path = os.environ["ACCEPTANCE_FILE"]
with open(os.environ["LOGS_FILE"], encoding="utf-8", errors="replace") as _f:
    # Issue #3860: дамп LLM-запроса (recent_actions с именами тулов прошлых ходов) -- не вызов.
    logs = strip_llm_request_dump(_f.read())

try:
    acc = json.load(open(acc_path))
except Exception as e:
    sys.stdout.write(json.dumps({
        "gate": "GATE-1",
        "pass": False,
        "reason": f"acceptance.json parse error: {e}",
        "acceptance_file": acc_path,
    }, ensure_ascii=False, indent=2))
    sys.exit(0)

# Schema validation: обязательные поля
expected_call = acc.get("expected_tool_calls", []) or []
must_not = acc.get("must_not_call", []) or []
if not isinstance(expected_call, list) or not isinstance(must_not, list):
    sys.stdout.write(json.dumps({
        "gate": "GATE-1",
        "pass": False,
        "reason": "expected_tool_calls and must_not_call must be list[str]",
        "acceptance_file": acc_path,
    }, ensure_ascii=False, indent=2))
    sys.exit(0)

# Substring search по всем логам прогона (case-insensitive).
# Tool names в логах: dialog_node печатает "Calling MCP tool: <name>" и
# "MCP tool result: <name>"; некоторая tool_call нода — JSON-RPC формат.
# Ищем substring — robust к формату, ловит оба.
def has(frag):
    return tool_invoked(logs, frag)

actual_calls = []
for c in (expected_call + must_not):
    if has(c) and c not in actual_calls:
        actual_calls.append(c)

found_expected = [c for c in expected_call if has(c)]
missing_expected = [c for c in expected_call if not has(c)]
forbidden_called = [c for c in must_not if has(c)]

# Issue #2406: discovery-tools order check (top-level aggregate).
# Семантика та же, что в per-step check_acceptance, но работает по
# агрегированным логам всего прогона. Применяется только если
# acceptance.json верхнего уровня объявляет discovery_tools.
discovery_tools_raw = acc.get("discovery_tools", []) or []
discovery_tools = []
discovery_tool_errors = []
for _dt in discovery_tools_raw:
    if not isinstance(_dt, str) or not TOOL_NAME_RE.match(_dt.lower()):
        discovery_tool_errors.append(
            f"discovery_tools entry {repr(_dt)} is not a tool name "
            f"(must match ^[a-z][a-z0-9_]*$)"
        )
        continue
    discovery_tools.append(_dt)
discovery_failures = []
discovery_records = []
voice_pos = first_voice_cycle_position(logs) if discovery_tools else None
for _dt in discovery_tools:
    tool_pos = first_invocation_position(logs, _dt)
    rec = {
        "tool": _dt,
        "first_invocation_pos": tool_pos,
        "first_voice_pos": voice_pos,
    }
    if tool_pos is None:
        discovery_failures.append(
            f"discovery tool {_dt!r} was NOT invoked during run "
            f"(issue #2406: LLM bypassed the required tool call)"
        )
    elif voice_pos is not None and tool_pos > voice_pos:
        discovery_failures.append(
            f"discovery tool {_dt!r} invoked at pos {tool_pos}, "
            f"AFTER verbal answer at pos {voice_pos} "
            f"(issue #2406: verbal-only LLM answer before required tool)"
        )
    discovery_records.append(rec)

failures = []
if missing_expected:
    failures.append(
        "expected tool calls not invoked during run: "
        + ", ".join(missing_expected)
    )
if forbidden_called:
    failures.append(
        "forbidden tool calls invoked during run: "
        + ", ".join(forbidden_called)
    )
# Issue #2406: discovery_tools — то же что в per-step check_acceptance, но
# для top-level aggregate. Порядок «тул ДО voice» ассертится через
# first_invocation_position vs first_voice_cycle_position.
if discovery_tool_errors:
    failures.extend(discovery_tool_errors)
if discovery_failures:
    failures.extend(discovery_failures)

# Ретро 22.08 t_c7761956 (A3): voice-cycle-but-no-tool-call hint.
# Если TTS finished есть (LLM ответил голосом), но expected_tool_calls
# missing — LLM сделал verbal-only answer, проигнорировав side-effect.
# Это типовой root cause для dj02_stop_music (RULE #MUSIC не enforced):
# юзер сказал «стоп музыку», робот ответил голосом, но stop_music не вызван.
# Маркируем как soft-fail с явной подсказкой в reason — ретро / worker
# сразу видят где искать.
soft_hints = []
tts_finished_count = logs.lower().count("tts finished")
speak_text_count = logs.lower().count("speak_text")
if missing_expected and tts_finished_count >= 1:
    # Какие tools ожидались, но не были вызваны при наличии voice cycle
    likely_voice_skipped = [c for c in missing_expected if c.lower() not in ("set_voice",)]
    if likely_voice_skipped:
        soft_hints.append(
            f"voice cycle completed (TTS finished x{tts_finished_count}, "
            f"speak_text x{speak_text_count}) but expected tool call(s) "
            f"skipped: {', '.join(likely_voice_skipped)}. "
            f"LLM сделал verbal-only answer (RULE #MUSIC для stop_music / "
            f"RULE #VOICE-MULTI для multi-voice могут не enforce). "
            f"Проверь промпт Личности (prompts/personality.txt ядра + persona.txt) и/или добавь explicit "
            f"tool-call enforcement в LLM-system reminder."
        )
        # Не добавляем к failures (это hint, не блокер GATE-1), но логируем
        # через stderr чтобы в verdict было видно.
        sys.stderr.write(
            f"[hint] GATE-1 soft-fail: voice-cycle OK but tool skipped — "
            f"{', '.join(likely_voice_skipped)}\n"
        )

result = {
    "gate": "GATE-1",
    "name": acc.get("name", ""),
    "acceptance_file": acc_path,
    "expected_tool_calls": expected_call,
    "must_not_call": must_not,
    "actual_tool_calls": actual_calls,
    "found_expected_calls": found_expected,
    "missing_expected_calls": missing_expected,
    "forbidden_calls": forbidden_called,
    "voice_cycle_count": tts_finished_count,
    "speak_text_count": speak_text_count,
    # Issue #2406: discovery-step enforcement (top-level aggregate).
    "discovery_tools": discovery_tools,
    "discovery_records": discovery_records,
    "discovery_first_voice_pos": voice_pos,
    "soft_hints": soft_hints,
    "pass": not failures,
    "reason": "; ".join(failures + soft_hints) if (failures or soft_hints) else "all checks passed",
}
sys.stdout.write(json.dumps(result, ensure_ascii=False, indent=2))
PY

    if grep -q '"pass": *true' "$OUT_DIR/acceptance.json"; then
        log "GATE-1: ✅ $(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["reason"])' "$OUT_DIR/acceptance.json")"
        return 0
    else
        log "GATE-1: ❌ $(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["reason"])' "$OUT_DIR/acceptance.json")"
        return 1
    fi
}
# Синтез Yandex TTS gRPC v3: text + voice → /tmp/e2e_v2_<run>/cmd.wav
# Тот же контракт что адаптер tts_providers.yandex (tts.api.cloud.yandex.net:443)
# Ретро 22.08 t_c7761956 (A2): synth failure теперь печатает JSON-строку с
# diagnostic (provider, error_class, http_code, latency_ms). Это позволяет
# сразу отличать network/quota/auth ошибки без grep stacktrace.
synth_yandex() {  # $1=text $2=voice $3=out_wav
    local text="$1" voice="$2" out="$3"
    local _start_ms _end_ms _latency_ms
    _start_ms="$(date +%s%3N 2>/dev/null || date +%s)000"
    python3 - "$text" "$voice" "$out" <<'PY'
import sys, grpc, wave, io, json, time, traceback
from yandex.cloud.ai.tts.v3 import tts_pb2, tts_service_pb2_grpc
text, voice, out = sys.argv[1], sys.argv[2], sys.argv[3]
import os
key = os.environ["YANDEX_API_KEY"]
start = time.monotonic()
err_class = "Unknown"
err_detail = ""
try:
    ch = grpc.secure_channel("tts.api.cloud.yandex.net:443", grpc.ssl_channel_credentials())
    stub = tts_service_pb2_grpc.SynthesizerStub(ch)
    req = tts_pb2.UtteranceSynthesisRequest(
        text=text,
        output_audio_spec=tts_pb2.AudioFormatOptions(
            container_audio=tts_pb2.ContainerAudio(container_audio_type=tts_pb2.ContainerAudio.WAV)
        ),
        hints=[tts_pb2.Hints(voice=voice), tts_pb2.Hints(speed=float(os.environ.get("YANDEX_SPEED","1.0")))],
        loudness_normalization_type=tts_pb2.UtteranceSynthesisRequest.LUFS,
    )
    resp = stub.UtteranceSynthesis(req, metadata=(("authorization", f"Api-Key {key}"),))
    data = b""
    for r in resp:
        data += r.audio_chunk.data
    if not data:
        err_class = "EmptyResponse"
        err_detail = "Yandex TTS returned empty audio stream"
        latency_ms = int((time.monotonic() - start) * 1000)
        sys.stderr.write(json.dumps({
            "provider": "yandex",
            "voice": voice,
            "result": "fail",
            "error_class": err_class,
            "detail": err_detail,
            "latency_ms": latency_ms,
        }) + "\n")
        sys.exit("YANDEX_EMPTY")
    with open(out, "wb") as f:
        f.write(data)
    latency_ms = int((time.monotonic() - start) * 1000)
    print(f"YANDEX_SYNTH_OK {len(data)} bytes voice={voice}")
    sys.stderr.write(json.dumps({
        "provider": "yandex",
        "voice": voice,
        "result": "ok",
        "bytes": len(data),
        "latency_ms": latency_ms,
    }) + "\n")
except grpc.RpcError as e:
    latency_ms = int((time.monotonic() - start) * 1000)
    code = e.code() if hasattr(e, "code") else None
    code_name = code.name if code and hasattr(code, "name") else "Unknown"
    details = e.details() if hasattr(e, "details") else str(e)
    # Классификация: Unavailable/Timeout/Deadline → NetworkError,
    # Unauthenticated/PermissionDenied → AuthError, ResourceExhausted → QuotaError
    if code_name in ("UNAVAILABLE", "DEADLINE_EXCEEDED", "CANCELLED"):
        err_class = "NetworkError"
    elif code_name in ("UNAUTHENTICATED", "PERMISSION_DENIED"):
        err_class = "AuthError"
    elif code_name in ("RESOURCE_EXHAUSTED", "OUT_OF_RANGE"):
        err_class = "QuotaError"
    elif code_name in ("INVALID_ARGUMENT",):
        err_class = "BadRequest"
    else:
        err_class = f"GrpcError_{code_name}"
    sys.stderr.write(json.dumps({
        "provider": "yandex",
        "voice": voice,
        "result": "fail",
        "error_class": err_class,
        "http_code": code_name,
        "detail": details[:500],
        "latency_ms": latency_ms,
    }) + "\n")
    sys.exit(f"YANDEX_{err_class.upper()}")
except Exception as e:
    latency_ms = int((time.monotonic() - start) * 1000)
    err_class = "PythonError"
    detail = f"{type(e).__name__}: {e}"
    sys.stderr.write(json.dumps({
        "provider": "yandex",
        "voice": voice,
        "result": "fail",
        "error_class": err_class,
        "detail": detail[:500],
        "trace": traceback.format_exc()[:500],
        "latency_ms": latency_ms,
    }) + "\n")
    sys.exit(f"YANDEX_{err_class.upper()}")
PY
}

# Синтез MiniMax T2A v2 (HTTP): text + voice → out_wav.
# Тот же контракт, что tts_node._synthesize_minimax → rob_box_llm
# MiniMaxTTSProvider (POST /v1/t2a_v2, hex-кодированное audio в data.audio).
# Просим сразу wav: харнесс не ресемплит сам, ffmpeg-EQ ниже разберётся.
#
# Классификация ошибок зеркалит minimax_tts.py:933-954 и НЕ читается по
# HTTP-статусу: «план не поддерживает модель» приезжает 500-м, а исчерпанная
# квота — 200-м с base_resp.status_code=2056. Поэтому проверяем ОБА канала.
synth_minimax() {  # $1=text $2=voice[:pitch[:speed]] $3=out_wav
    local text="$1" voice="$2" out="$3"
    python3 - "$text" "$voice" "$out" <<'PY'
import sys, os, json, time
text, voice, out = sys.argv[1], sys.argv[2], sys.argv[3]
# Голос роли приходит строкой voice:pitch:speed из map_tts_voice (#3931): питч в
# полутонах (-12..12), темп множится на глобальный YANDEX_SPEED.
_parts = voice.split(":")
voice = _parts[0]
pitch = int(_parts[1]) if len(_parts) > 1 and _parts[1] != "" else 0
role_speed = float(_parts[2]) if len(_parts) > 2 and _parts[2] != "" else 1.0
key = os.environ.get("MINIMAX_API_KEY", "")
start = time.monotonic()

def fail(err_class, detail, http_code=None):
    payload = {
        "provider": "minimax", "voice": voice, "result": "fail",
        "error_class": err_class, "detail": str(detail)[:500],
        "latency_ms": int((time.monotonic() - start) * 1000),
    }
    if http_code is not None:
        payload["http_code"] = http_code
    sys.stderr.write(json.dumps(payload, ensure_ascii=False) + "\n")
    sys.exit("MINIMAX_" + err_class.upper())

if not key:
    fail("AuthError", "MINIMAX_API_KEY не задан")
try:
    import requests
except ImportError as exc:
    fail("PythonError", "requests не установлен: %s" % exc)

payload = {
    "model": os.environ.get("MINIMAX_TTS_MODEL", "speech-02-hd"),
    "text": text,
    "stream": False,
    "voice_setting": {
        "voice_id": voice,
        "speed": round(role_speed * float(os.environ.get("YANDEX_SPEED", "1.0")), 4),
        "pitch": pitch,
    },
    "audio_setting": {
        "sample_rate": 32000, "bitrate": 128000, "format": "wav", "channel": 1,
    },
}
base = os.environ.get("MINIMAX_TTS_BASE_URL", "https://api.minimax.io").rstrip("/")
try:
    r = requests.post(
        base + "/v1/t2a_v2",
        headers={"Authorization": "Bearer " + key, "Content-Type": "application/json"},
        json=payload, timeout=60,
    )
except Exception as exc:
    fail("NetworkError", "%s: %s" % (type(exc).__name__, exc))

try:
    body = r.json()
except Exception:
    fail("BadResponse", "HTTP %s, не JSON: %s" % (r.status_code, r.text[:200]), r.status_code)

# Канал 1: HTTP >= 400 (тело — {"error": {"message": ...}}).
# Канал 2: HTTP 200 + base_resp.status_code != 0 (так приезжает квота).
base_resp = body.get("base_resp") or {}
status = int(base_resp.get("status_code", 0) or 0)
msg = str(base_resp.get("status_msg", "") or "")
if r.status_code >= 400 or status != 0:
    if not msg:
        msg = str((body.get("error") or {}).get("message", "") or r.text[:200])
    low = msg.lower()
    if "auth" in low or "key" in low or "token" in low or "plan" in low:
        err_class = "AuthError"
    elif "quota" in low or "rate" in low or "limit" in low or "balance" in low:
        err_class = "QuotaError"
    elif "invalid" in low or "param" in low or "voice" in low:
        err_class = "BadRequest"
    else:
        err_class = "ApiError"
    fail(err_class, "minimax API error %s: %s" % (status, msg), r.status_code)

audio_hex = (body.get("data") or {}).get("audio") or ""
if not audio_hex:
    fail("EmptyResponse", "minimax ответил без data.audio", r.status_code)
try:
    data = bytes.fromhex(audio_hex)
except ValueError as exc:
    fail("BadResponse", "data.audio не hex: %s" % exc, r.status_code)
with open(out, "wb") as f:
    f.write(data)
print("MINIMAX_SYNTH_OK %d bytes voice=%s" % (len(data), voice))
sys.stderr.write(json.dumps({
    "provider": "minimax", "voice": voice, "result": "ok",
    "bytes": len(data), "http_code": r.status_code,
    "latency_ms": int((time.monotonic() - start) * 1000),
}, ensure_ascii=False) + "\n")
PY
}

# Синтез Silero (локальный torch на ХОСТЕ katana, НЕ в раннер-
# контейнере — см. блок про E2E_TTS_PROVIDER_ORDER): text + voice → out_wav.
# Ключей не требует и в сеть не ходит — это тот самый «всегда живой» донор,
# ради которого затевался выбор провайдера.
#
# Модель — torch.package (НЕ torch.jit), как в tts_node:2007. Путь ищем в том
# же порядке, что нода, плюс кеши билд-машины; если нигде нет — тянем через
# torch.hub (один раз, дальше он кеширует в ~/.cache/torch/hub).
# Загрузка модели ~0.6s + синтез ~2s на фразу (замер на katana): дешевле
# сетевого round-trip, поэтому держать модель между шагами смысла нет.
synth_silero() {  # $1=text $2=voice $3=out_wav
    local text="$1" voice="$2" out="$3"
    python3 - "$text" "$voice" "$out" <<'PY'
import sys, os, json, time, wave, traceback
text, voice, out = sys.argv[1], sys.argv[2], sys.argv[3]
start = time.monotonic()

def fail(err_class, detail):
    sys.stderr.write(json.dumps({
        "provider": "silero", "voice": voice, "result": "fail",
        "error_class": err_class, "detail": str(detail)[:500],
        "latency_ms": int((time.monotonic() - start) * 1000),
    }, ensure_ascii=False) + "\n")
    sys.exit("SILERO_" + err_class.upper())

def warn(detail):
    sys.stderr.write(json.dumps({
        "provider": "silero", "result": "warn", "detail": str(detail)[:500],
    }, ensure_ascii=False) + "\n")

try:
    import torch
    import numpy as np
except ImportError as exc:
    # hostname у раннер-контейнеров совпадает с хостовым, поэтому диагностируем
    # по интерпретатору: на 249 это /usr/bin/python3 3.10 с ~ros2/.local.
    fail("PythonError",
         "torch/numpy недоступны (%s). python=%s %s. Харнесс должен исполняться "
         "на ХОСТЕ katana, где они стоят в ~ros2/.local; внутри "
         "build-github-runner-* их нет и быть не должно."
         % (exc, sys.executable, sys.version.split()[0]))

torch.set_grad_enabled(False)
torch.set_num_threads(int(os.environ.get("E2E_SILERO_THREADS", "4")))

home = os.path.expanduser("~")
candidates = [c for c in [
    os.environ.get("E2E_SILERO_MODEL") or "",
    "/models/silero/v5_ru.pt",
    "/cache/tts/silero_v5_ru.pt",
    home + "/.cache/rob_box_voice/tts_models/v5_ru.pt",
    home + "/.cache/rob_box_voice/tts_models/v4_ru.pt",
    home + "/.cache/torch/hub/snakers4_silero-models_master/src/silero/model/v4_ru.pt",
] if c]

model = None
used = ""
for path in candidates:
    if not os.path.exists(path):
        continue
    try:
        model = torch.package.PackageImporter(path).load_pickle("tts_models", "model")
        used = path
        break
    except Exception as exc:
        warn("%s: %s: %s" % (path, type(exc).__name__, exc))
if model is None:
    try:
        model, _ = torch.hub.load(
            repo_or_dir="snakers4/silero-models", model="silero_tts",
            language="ru", speaker="v5_ru",
        )
        used = "torch.hub:v5_ru"
    except Exception as exc:
        fail("ModelMissing", "нет локальной модели %s и torch.hub упал: %s" % (candidates, exc))
model.to(torch.device("cpu"))

# Голос, которого нет у модели, Silero встречает исключением — подставляем
# дефолт ноды (aidar), а не роняем шаг: сценарий всё равно будет озвучен.
speakers = list(getattr(model, "speakers", []) or [])
if speakers and voice not in speakers:
    warn("голос %r не в каталоге %s — беру aidar" % (voice, speakers))
    voice = "aidar" if "aidar" in speakers else speakers[0]

rate = int(os.environ.get("E2E_SILERO_SAMPLE_RATE", "48000"))
try:
    audio = model.apply_tts(
        ssml_text='<speak><prosody pitch="medium">' + text + "</prosody></speak>",
        speaker=voice, sample_rate=rate,
        put_accent=True, put_yo=True,
    )
except Exception as exc:
    fail("SynthError", "%s: %s | %s" % (type(exc).__name__, exc, traceback.format_exc()[:300]))

samples = audio.numpy()
if samples.size == 0:
    fail("EmptyResponse", "Silero вернул пустой тензор")
pcm = (np.clip(samples, -1.0, 1.0) * 32767).astype(np.int16)
with wave.open(out, "wb") as w:
    w.setnchannels(1)
    w.setsampwidth(2)
    w.setframerate(rate)
    w.writeframes(pcm.tobytes())
size = os.path.getsize(out)
print("SILERO_SYNTH_OK %d bytes voice=%s model=%s" % (size, voice, used))
sys.stderr.write(json.dumps({
    "provider": "silero", "voice": voice, "result": "ok",
    "bytes": size, "model": used,
    "latency_ms": int((time.monotonic() - start) * 1000),
}, ensure_ascii=False) + "\n")
PY
}

# tts_probe_provider() — «этот провайдер вообще живой?». Синтезирует короткую
# фразу во временный файл. 0 = живой, 1 = нет.
tts_probe_provider() {  # $1=provider
    local provider="$1" probe_wav probe_log rc=0
    probe_wav="$(mktemp -u /tmp/e2e_tts_probe_XXXXXX.wav)"
    probe_log="$(mktemp -u /tmp/e2e_tts_probe_XXXXXX.log)"
    case "$provider" in
        yandex)
            [ -n "${YANDEX_API_KEY:-}" ] || { log "TTS probe yandex: пропуск — нет YANDEX_API_KEY"; return 1; }
            synth_with_retry yandex "проверка связи" "anton" "$probe_wav" > "$probe_log" 2>&1 || rc=$?
            ;;
        minimax)
            [ -n "${MINIMAX_API_KEY:-}" ] || { log "TTS probe minimax: пропуск — нет MINIMAX_API_KEY"; return 1; }
            synth_with_retry minimax "проверка связи" "Russian_ReliableMan" "$probe_wav" > "$probe_log" 2>&1 || rc=$?
            ;;
        silero)
            synth_silero "проверка связи" "aidar" "$probe_wav" > "$probe_log" 2>&1 || rc=$?
            ;;
        *)
            log "TTS probe: неизвестный провайдер '$provider' — пропуск"
            return 1
            ;;
    esac
    if [ "$rc" != "0" ] || [ ! -s "$probe_wav" ]; then
        log "TTS probe ${provider}: FAIL $(tail -1 "$probe_log" 2>/dev/null)"
        rm -f "$probe_wav" "$probe_log"
        return 1
    fi
    log "TTS probe ${provider}: OK $(head -1 "$probe_log" 2>/dev/null)"
    rm -f "$probe_wav" "$probe_log"
    return 0
}

# resolve_tts_provider() — один раз за прогон выбирает провайдера синтеза и
# кладёт его в E2E_TTS_PROVIDER_RESOLVED. Явно заданный провайдер НЕ
# пробуется: если запросили yandex — падаем на yandex'е, а не уезжаем тихо на
# silero (иначе прогон «зелёный», но проверяли не то, что просили).
resolve_tts_provider() {
    [ -n "$E2E_TTS_PROVIDER_RESOLVED" ] && return 0
    if [ "$E2E_TTS_PROVIDER" != "auto" ]; then
        E2E_TTS_PROVIDER_RESOLVED="$E2E_TTS_PROVIDER"
        log "TTS provider: ${E2E_TTS_PROVIDER_RESOLVED} (задан явно, без пробы)"
        echo "E2E_TTS_PROVIDER ${E2E_TTS_PROVIDER_RESOLVED} explicit"
        return 0
    fi
    local candidate
    log "TTS provider: auto — пробую по очереди ${E2E_TTS_PROVIDER_ORDER}"
    IFS=',' read -r -a _tts_order <<< "$E2E_TTS_PROVIDER_ORDER"
    for candidate in "${_tts_order[@]}"; do
        candidate="$(printf '%s' "$candidate" | tr -d '[:space:]')"
        [ -n "$candidate" ] || continue
        if tts_probe_provider "$candidate"; then
            E2E_TTS_PROVIDER_RESOLVED="$candidate"
            log "TTS provider: выбран ${candidate} (auto)"
            echo "E2E_TTS_PROVIDER ${candidate} auto"
            return 0
        fi
    done
    log "TTS provider: ни один кандидат из ${E2E_TTS_PROVIDER_ORDER} не синтезирует"
    echo "E2E_TTS_PROVIDER none auto"
    return 1
}

# synth_dispatch() — вызов конкретного провайдера, без ретраев и кэша.
synth_dispatch() {  # $1=provider $2=text $3=native_voice $4=out_wav
    local provider="$1" text="$2" native="$3" out="$4"
    case "$provider" in
        yandex)  synth_yandex  "$text" "$native" "$out" ;;
        minimax) synth_minimax "$text" "$native" "$out" ;;
        silero)  synth_silero  "$text" "$native" "$out" ;;
        *)       echo "{\"provider\": \"$provider\", \"result\": \"fail\", \"error_class\": \"UnknownProvider\"}" >&2; return 1 ;;
    esac
}

# synth_net_error_class() — сетевой ли отказ в stderr провайдера ($1=файл).
# rc 0 + класс в stdout (самый конкретный из встреченных) — да; rc 1 — нет.
# Сетевой = ровно то, что провайдеры сами классифицируют `"error_class": "NetworkError"`
# (minimax: любое исключение requests, в т.ч. NameResolutionError/ConnectionError/таймаут;
# yandex: UNAVAILABLE/DEADLINE_EXCEEDED/CANCELLED). Auth/Quota/BadRequest/ApiError
# повторять бессмысленно: ответ тот же, а деньги и время тратятся.
synth_net_error_class() {
    local f="$1" c
    grep -qaE '"error_class": *"NetworkError"|_NETWORKERROR' "$f" 2>/dev/null || return 1
    for c in NameResolutionError ConnectTimeout ReadTimeout Timeout ConnectionError DEADLINE_EXCEEDED UNAVAILABLE; do
        if grep -qa "$c" "$f" 2>/dev/null; then printf '%s' "$c"; return 0; fi
    done
    printf 'NetworkError'
    return 0
}

# synth_with_retry() — провайдер + ретраи сетевых отказов. Поведение и rc те же,
# что у synth_dispatch; stderr провайдера каждой попытки остаётся в потоке (последняя
# строка потока — последний отказ, на неё смотрит `tail -1` вызывающих).
# Лог: `synth retry k/N (<класс>) …` перед каждой паузой.
synth_with_retry() {  # $1=provider $2=text $3=native_voice $4=out_wav
    local provider="$1" text="$2" native="$3" out="$4"
    local -a delays=()
    read -r -a delays <<< "$E2E_SYNTH_RETRY_DELAYS"
    local total=${#delays[@]} k=0 rc cls errf
    errf="$(mktemp 2>/dev/null)" || errf="/tmp/e2e_synth_err_$$"
    while :; do
        rc=0
        synth_dispatch "$provider" "$text" "$native" "$out" 2>"$errf" || rc=$?
        if [ "$rc" = "0" ]; then cat "$errf" >&2; rm -f "$errf"; return 0; fi
        if ! cls="$(synth_net_error_class "$errf")"; then
            cat "$errf" >&2; rm -f "$errf"; return "$rc"
        fi
        if [ "$k" -ge "$total" ]; then
            echo ">>> synth retry исчерпан: ${total} повтор(а) подряд сетевой отказ (${cls}), provider=${provider}"
            cat "$errf" >&2; rm -f "$errf"; return "$rc"
        fi
        cat "$errf" >&2
        k=$((k + 1))
        echo ">>> synth retry ${k}/${total} (${cls}) provider=${provider}, повтор через ${delays[$((k - 1))]}s"
        sleep "${delays[$((k - 1))]}"
    done
}

# Кэш синтеза. Кладём СЫРОЙ wav провайдера (до EQ): EQ — ffmpeg после синтеза, дёшев,
# и зависит только от кода харнесса, поэтому в ключе его нет. Ключ: версия формата,
# провайдер, голос провайдера, текст и параметры синтеза (модель/скорость/формат).
# У minimax питч и темп роли живут в самой строке голоса (voice:pitch:speed, #3931),
# поэтому попадают в ключ вместе с ним: смена питча не вернёт старые wav.
_synth_sha256() {
    if command -v sha256sum >/dev/null 2>&1; then sha256sum | cut -d' ' -f1
    else python3 -c 'import sys,hashlib; print(hashlib.sha256(sys.stdin.buffer.read()).hexdigest())'; fi
}

synth_cache_key() {  # $1=provider $2=native_voice $3=text
    local params
    case "$1" in
        minimax) params="model=${MINIMAX_TTS_MODEL:-}|speed=${YANDEX_SPEED:-1.0}|wav32000mono" ;;
        yandex)  params="speed=${YANDEX_SPEED:-1.0}|wav-lufs" ;;
        silero)  params="rate=${E2E_SILERO_SAMPLE_RATE:-48000}|model=${E2E_SILERO_MODEL:-}|wav" ;;
        *)       params="" ;;
    esac
    printf 'v1\x1f%s\x1f%s\x1f%s\x1f%s' "$1" "$2" "$3" "$params" | _synth_sha256
}

# Каталог кэша: постоянный на билд-машине; если выключен/недоступен — на время прогона
# (в OUT_DIR), чтобы пред-синтез акта всё равно доезжал до шагов.
synth_cache_dir() {
    local d
    if [ "${E2E_SYNTH_CACHE:-1}" = "1" ]; then
        d="$E2E_SYNTH_CACHE_DIR"
        if mkdir -p "$d" 2>/dev/null && [ -w "$d" ]; then printf '%s' "$d"; return 0; fi
    fi
    d="${OUT_DIR:-/tmp}/.synth_cache"
    mkdir -p "$d" 2>/dev/null && printf '%s' "$d"
}

synth_wav_ok() {  # $1=файл: есть и длиннее заголовка wav
    [ -f "$1" ] && [ "$(wc -c < "$1" 2>/dev/null || echo 0)" -gt 44 ]
}

synth_cache_prune() {  # $1=dir
    [ -d "$1" ] || return 0
    find "$1" -maxdepth 1 -type f -name '*.wav' -mtime "+${E2E_SYNTH_CACHE_TTL_DAYS:-30}" -delete 2>/dev/null || true
    find "$1" -maxdepth 1 -type f -name '*.tmp.*' -mmin +60 -delete 2>/dev/null || true
}

# synth_command() — единственная точка синтеза команды для run_step.
# Резолвит провайдера (лениво, один раз), переводит голос сценария в каталог
# провайдера (map_tts_voice из e2e_voice_lib.sh), берёт готовое из кэша либо
# синтезирует (с ретраями сетевых отказов, #3875) и кладёт результат в кэш.
synth_command() {  # $1=text $2=voice $3=out_wav
    local text="$1" voice="$2" out="$3" provider native cdir cfile key tmp
    if ! resolve_tts_provider; then
        echo '{"provider": "none", "result": "fail", "error_class": "NoProvider", "detail": "ни один TTS-провайдер не доступен"}' >&2
        return 1
    fi
    provider="$E2E_TTS_PROVIDER_RESOLVED"
    # Одиночное вейк-слово -- русским голосом, чей бы шаг ни был (05.11; список слов -- e2e_events.BARE_WAKE_WORDS).
    if [ "$(python3 "$(_events_py)" barewake --heard "$text" 2>/dev/null | _ev_kv bare)" = "1" ]; then
        echo ">>> synth wake-only: «${text}» русским голосом вместо ${voice:-по умолчанию}"
        native="$(wake_voice "$provider")"
    else
        native="$(map_tts_voice "$provider" "$voice")"
    fi
    case "$provider" in
        yandex|minimax|silero) ;;
        *) synth_dispatch "$provider" "$text" "$native" "$out"; return $? ;;
    esac
    cdir="$(synth_cache_dir)"
    key="$(synth_cache_key "$provider" "$native" "$text")"
    cfile="${cdir:+$cdir/${provider}_${key}.wav}"
    if [ -n "$cfile" ] && synth_wav_ok "$cfile" && cp -f "$cfile" "$out" 2>/dev/null && synth_wav_ok "$out"; then
        touch "$cfile" 2>/dev/null || true
        echo ">>> synth cache hit: ${provider}/${native} key=${key:0:12}"
        return 0
    fi
    synth_with_retry "$provider" "$text" "$native" "$out" || return $?
    if [ -n "$cfile" ] && synth_wav_ok "$out"; then
        tmp="${cfile}.tmp.$$"
        if cp -f "$out" "$tmp" 2>/dev/null && mv -f "$tmp" "$cfile" 2>/dev/null; then :; else rm -f "$tmp"; fi
    fi
    return 0
}

# synth_surface_log() — строки `synth retry`/`synth cache` из лога синтеза шага
# (stdout синтеза уходит в файл) поднимаем в основной лог прогона. $1=label $2=файл.
synth_surface_log() {
    local line
    [ -f "$2" ] || return 0
    while IFS= read -r line; do
        log "STEP ${1}: ${line#>>> }"
    done < <(grep -aE '^>>> synth (retry|cache|wake)' "$2" 2>/dev/null)
    return 0
}

# presynth_scenario() — пред-синтез ВСЕХ фраз акта до первого PLAY (#3875, #4077 П2).
# Сеть мигнула — узнаём на старте с ретраями, а не на n108 посреди акта.
# Не вышло — `E2E_INFRA_FAIL synth` сразу. Реплика длиннее окна VAD (бюджет
# speech_max_duration - VAD_OVERHEAD = 12.5 с, phrase_budget.VAD_BUDGET_S) —
# `E2E_INFRA_FAIL scenario_too_long` до первого PLAY (раньше run_step валил
# посреди акта: 27.10 n302/n702). Сбой eq WAV или пустой ffprobe —
# `E2E_INFRA_FAIL eq|eq_duration` до PLAY (не молчаливый skip). Готовые wav в OUT_DIR (и в кэше).
# $1=scenario_file; rc 0 — все фразы готовы, 1 — отказ (kind уже помечен).
presynth_scenario() {
    local scenario="$1" rows="$OUT_DIR/scenario_presynth.txt" n=0 hits=0 safe slog cdir eq_wav
    local idx label text voice patterns_json acceptance_json expect_raw retry_acceptance when_robot_asked
    local required_question sleep_before_sec next_when_robot_asked barge_in_json next_barge_in_json silent_ok
    local pattern_grace_sec
    local row_read="$E2E_SCENARIO_ROW_READ"
    ensure_outdir
    parse_scenario_to_tsv "$scenario" "$rows"
    cdir="$(synth_cache_dir)"
    synth_cache_prune "$cdir"
    log "PRESYNTH: синтез фраз акта до первого PLAY (кэш: ${cdir:-нет}, паузы ретраев: ${E2E_SYNTH_RETRY_DELAYS})"
    while IFS=$'\x1f' eval "$row_read"; do
        [ -z "$idx" ] && continue
        [ -n "$text" ] || continue
        safe="$(safe_label "$label")"
        slog="$OUT_DIR/synth_${safe}.log"
        n=$((n + 1))
        if synth_command "$text" "$voice" "$OUT_DIR/cmd_${safe}.wav" > "$slog" 2>&1 < /dev/null; then
            synth_surface_log "$label" "$slog"
            grep -qa '^>>> synth cache hit' "$slog" && hits=$((hits + 1))
            # #4077 П2: eq + замер окна VAD до PLAY — scenario_too_long / eq-сбой не посреди акта.
            eq_wav="$OUT_DIR/cmd_${safe}_eq.wav"
            if ! eq_command_wav "$OUT_DIR/cmd_${safe}.wav" "$eq_wav" "$voice" || [ ! -s "$eq_wav" ]; then
                log "PRESYNTH ${label}: FAIL — eq WAV не подготовлен (ffmpeg/eq_command_wav)"
                emit_step "${label} FAIL eq"
                mark_fail_kind infra
                echo "E2E_INFRA_FAIL eq"
                log "PRESYNTH: акт не начат — сбой подготовки WAV до PLAY, робот ни разу не вызывался"
                return 1
            fi
            if ! check_eq_vad_budget "$label" "$eq_wav" "PRESYNTH" "$voice"; then
                local reason="${E2E_EQ_FAIL_REASON:-scenario_too_long}"
                if [ "$reason" = "eq_duration" ]; then
                    emit_step "${label} FAIL eq_duration"
                    mark_fail_kind infra
                    echo "E2E_INFRA_FAIL eq_duration"
                    log "PRESYNTH: акт не начат — длительность eq не измерена (ffprobe), робот ни разу не вызывался"
                else
                    emit_step "${label} FAIL scenario_too_long (${E2E_EQ_DUR}s > ${E2E_VAD_BUDGET}s)"
                    mark_fail_kind infra
                    echo "E2E_INFRA_FAIL scenario_too_long"
                    log "PRESYNTH: акт не начат — реплика не влезает в окно VAD (баг сценария), робот ни разу не вызывался"
                fi
                return 1
            fi
        else
            synth_surface_log "$label" "$slog"
            log "PRESYNTH ${label}: FAIL — синтез ${E2E_TTS_PROVIDER_RESOLVED:-$E2E_TTS_PROVIDER} упал ($(tail -1 "$slog"))"
            emit_step "${label} FAIL synth"
            mark_fail_kind synth
            echo "E2E_INFRA_FAIL synth"
            log "PRESYNTH: акт не начат — робот ни разу не вызывался, это инфра билд-машины, не регресс робота"
            return 1
        fi
    done < "$rows"
    log "PRESYNTH: готово ${n} фраз (из кэша ${hits})"
    return 0
}

# Проверка полного цикла в логах робота с момента BEFORE.
# Судья v1 (и режима E2E_EVENT_WAITS=0): ищет строку ``TTS finished``. В v2-режиме событий run_step её НЕ зовёт --
# там единственный судья e2e_events.py (#3954).
# Возвращает: 0 = полный цикл (акцепт+LLM+TTS в ПРАВИЛЬНОМ ПОРЯДКЕ),
#             1 = нет акцепта (ПРИНЯТО в логах ДЕЙСТВИТЕЛЬНО нет — можно
#                 переигрывать реплику),
#             2 = LLM/TTS error,
#             3 = issue #2933 — ПРИНЯТО есть (робот реплику принял), но
#                 полный цикл ещё НЕ подтверждён: либо логи с робота не
#                 прочитались (SSH/docker недоступны), либо TTS/LLM ещё не
#                 закрылись в окне (ретрай гарда — 2× process_input/TTS —
#                 может не уложиться в E2E_REACTION_WINDOW). Это НЕ «нет
#                 акцепта»: caller (run_step) обязан ДОЖДАТЬСЯ цикла, а не
#                 переигрывать команду — иначе робот получает дубли (run
#                 35941885025, n704 ×3: три полных цикла в логах робота,
#                 харнесс трижды написал no_accept).
check_cycle() {  # $1=before_rfc3339
    local before="$1"
    local logs ssh_rc
    logs="$(${ROBOT_SSH} "docker logs voice-assistant --since '${before}' 2>&1" 2>/dev/null)"
    ssh_rc=$?
    if [ "$ssh_rc" != "0" ]; then
        # issue #2933: раньше `|| echo ''` схлопывал SSH-сбой в тот же rc=1,
        # что и «робот молчит» — и caller переигрывал реплику вслепую.
        # «Логи не прочитались» и «робот не принял» — разные диагнозы.
        log "check_cycle: ⚠️ docker logs недоступны по SSH (rc=${ssh_rc}) — не «нет акцепта», перечитываю"
        return 3
    fi
    # 1) акцепт STT
    if ! printf '%s' "$logs" | grep -q "ПРИНЯТО"; then
        return 1   # нет акцепта → retry команды
    fi
    # 2) LLM ошибки. "Empty assistant response|LLM.*(error|failed)" — красный,
    #    не чиним. 429/quota — НЕ красный: minimax квота (2056) исчерпана
    #    постоянно, но fallback-цепочка на deepseek (PR #1099) в develop
    #    работает — цикл завершается на следующем провайдере. Если TTS уже
    #    есть — fallback сработал, не ошибка; если TTS нет — ПРИНЯТО уже
    #    зафиксировано, ждём (return 3), не переигрываем (issue #2933).
    if printf '%s' "$logs" | grep -qE "Empty assistant response|LLM.*(error|failed)"; then
        printf '%s' "$logs" | grep -E "Empty assistant response|LLM.*(error|failed)" | tail -3 > "$OUT_DIR/llm_error.txt"
        return 2
    fi
    if printf '%s' "$logs" | grep -qE "429 Too Many|quota"; then
        if ! printf '%s' "$logs" | grep -q "TTS finished"; then
            printf '%s' "$logs" | grep -E "429|quota" | tail -3 > "$OUT_DIR/llm_quota.txt"
            log "⚠️ minimax 429/quota в логах, TTS не завершился, но ПРИНЯТО есть — жду (fallback deepseek), не переигрываю"
            return 3
        fi
    fi
    # 3) ПОРЯДОК: LLM INPUT команды должен быть ПОСЛЕ ПРИНЯТО,
    #    а TTS finished — ПОСЛЕ LLM INPUT (иначе это приветствие/старый цикл)
    #    Issue #1127: берём ПОСЛЕДНИЙ TTS finished после accept_ts
    #    (раньше head -1 брал самый первый = от приветствия/старого цикла,
    #    что давало stale_cycle и ложный NO_ACCEPT).
    local accept_ts llm_ts tts_ts
    accept_ts="$(printf '%s' "$logs" | grep 'ПРИНЯТО' | tail -1 | grep -oE '\[[0-9]+\.[0-9]+\]' | tail -1 | tr -d '[]')"
    llm_ts="$(printf '%s' "$logs" | grep 'LLM INPUT' | tail -1 | grep -oE '\[[0-9]+\.[0-9]+\]' | tail -1 | tr -d '[]')"
    # TTS finished должен быть СТРОГО ПОСЛЕ accept_ts — иначе это приветствие
    if [ -n "$accept_ts" ]; then
        tts_ts="$(printf '%s' "$logs" | grep 'TTS finished' | awk -v acc="$accept_ts" '
            {
                match($0, /\[[0-9]+\.[0-9]+\]/);
                ts = substr($0, RSTART+1, RLENGTH-2);
                if (ts+0 > acc+0) { print ts; exit }
            }')"
    fi
    # fallback: если ROS timestamp не спарсился — берём wall-clock из docker logs
    if [ -z "$tts_ts" ]; then
        tts_ts="$(printf '%s' "$logs" | grep 'TTS finished' | head -1 | grep -oE '[0-9]{2}:[0-9]{2}:[0-9]{2}' | head -1)"
    fi
    if [ -z "$accept_ts" ] || [ -z "$tts_ts" ]; then
        # issue #2933: ПРИНЯТО в логах ЕСТЬ (мы уже прошли проверку в п.1) —
        # либо timestamp не спарсился, либо «TTS finished» ещё не пришёл в
        # окно (ретрай гарда — 2 process_input/2 TTS — не уложился в
        # E2E_REACTION_WINDOW). Это НЕ «нет акцепта»: не переигрываем.
        return 3
    fi
    # LLM INPUT может отсутствовать (DJ/короткий ответ) — но если есть,
    # TTS должен быть ПОСЛЕ него. В любом случае TTS должен быть ПОСЛЕ акцепта.
    if [ -n "$llm_ts" ]; then
        if awk "BEGIN{exit !($tts_ts > $llm_ts)}"; then
            : # tts после llm — ок
        else
            printf '%s' "$logs" | grep -E "ПРИНЯТО|LLM INPUT|TTS finished" | tail -5 > "$OUT_DIR/stale_cycle.txt"
            # issue #2933: ПРИНЯТО есть — самый свежий «TTS finished» в окне
            # ещё относится к предыдущему циклу (ретрай гарда не успел
            # закрыться). Не «нет акцепта» — ждём, не переигрываем.
            return 3
        fi
    fi
    if awk "BEGIN{exit !($tts_ts > $accept_ts)}"; then
        printf '%s' "$logs" | grep -E "ПРИНЯТО|LLM INPUT|TTS finished|Воспроизведение завершено" | tail -8 > "$OUT_DIR/cycle_log.txt"
        return 0
    fi
    printf '%s' "$logs" | grep -E "ПРИНЯТО|LLM INPUT|TTS finished" | tail -5 > "$OUT_DIR/stale_cycle.txt"
    # issue #2933: ПРИНЯТО есть — найденный «TTS finished» лишь ВЫГЛЯДИТ
    # стоящим до акцепта (обычно wall-clock fallback без даты/суток).
    # Не «нет акцепта» — ждём подтверждения, не переигрываем.
    return 3
}

# Проверка ожидаемых паттернов (для фич, напр. speaker_analysis)
# $1=before, $2..=паттерны (grep -E). Печатает найденные, rc=0 если все найдены.
# Верхняя граница окна (#5002) — не позиционный аргумент: контракт
# test_e2e_voice_patterns_with_spaces.sh считает каждый аргумент после shift
# паттерном. Границу несёт E2E_PATTERN_UNTIL на месте вызова (env-префикс),
# чтобы она не протекла в _stt_step_executed и single-path (те без until).
# #5030: поздняя строка восприятия (speaker_id печатает Speaker уже после того,
# как STT-цикл шага закрылся) не должна красить шаг, если она пришла в пределах
# шага плюс грейс. E2E_PATTERN_GRACE_SEC -- сколько секунд ПОСЛЕ момента
# проверки строка ещё может прийти. Верхняя граница окна фиксируется ОДИН раз
# на старте ожидания: момент проверки + грейс. Дальше она не едет -- строка,
# пришедшая позже (уже ход следующего шага), не судится (гард #5002 сохранён).
# Ожидание -- поллинг логов того же окна, не ретрай шага: состояние робота
# не переигрывается, гард #2902 решает отдельно и по своим уликам.
check_patterns() {  # $1=before $2..=паттерны; until = $E2E_PATTERN_UNTIL
    local before="$1"; shift
    local until="${E2E_PATTERN_UNTIL:-}" logs pat rc=0
    local grace="${E2E_PATTERN_GRACE_SEC:-0}" poll="${E2E_PATTERN_GRACE_POLL:-}"
    local grace_left=0 t0 now missing deadline=""
    # Дробь отбрасывается вниз: грейс 30.9 ждёт 30 с, не 31. Кривое значение
    # (пусто, буквы) -- 0: ждать не то, что написал автор, хуже, чем не ждать.
    grace="${grace%%.*}"
    poll="${poll%%.*}"
    case "$grace" in
        ''|*[!0-9]*) grace=0 ;;
    esac
    # Каждый опрос -- ssh, docker logs за всё окно и строка в лог прогона.
    # Строку восприятия ждём секунды -- опрос раз в 2 с; смену трека (n605,
    # #4077) минутами -- раз в 10 с.
    case "$poll" in
        ''|*[!0-9]*|0)
            if [ "$grace" -gt 60 ]; then
                poll=10
            else
                poll=2
            fi
            ;;
    esac
    if [ "$grace" -gt 0 ]; then
        # Граница -- часы робота, как и timestamp'ы docker-лога (#5002).
        # Считается один раз: поллинг её не двигает.
        deadline="$(${ROBOT_SSH} "date -u -d '+${grace} seconds' +%Y-%m-%dT%H:%M:%S.%NZ" 2>/dev/null \
            || date -u -d "+${grace} seconds" +%Y-%m-%dT%H:%M:%S.%NZ 2>/dev/null || echo "")"
        [ -n "$deadline" ] && until="$deadline"
    fi
    t0="$(date +%s)"
    while :; do
        logs="$(fetch_step_window_logs "$before" "$until")"
        # Issue #3270: дамп LLM-запроса (tools(N), промпт) — не доказательство.
        logs="$(printf '%s
' "$logs" | strip_llm_request_dump)"
        rc=0
        missing=""
        for pat in "$@"; do
            if printf '%s' "$logs" | grep -qE "$pat"; then
                :
            else
                rc=1
                missing="${missing:+$missing, }$pat"
            fi
        done
        [ "$rc" = "0" ] && break
        [ -n "$deadline" ] || break
        now="$(date +%s)"
        grace_left=$((grace - (now - t0)))
        [ "$grace_left" -gt 0 ] || break
        [ "$poll" -gt "$grace_left" ] 2>/dev/null && poll="$grace_left"
        log "STEP ${STEP_LABEL:-?}: паттерн ещё не пришёл (${missing}), жду позднюю строку ${grace_left}s из ${grace}s, окно до ${until} (#5030)"
        sleep "$poll"
    done
    for pat in "$@"; do
        if printf '%s' "$logs" | grep -qE "$pat"; then
            echo "  PATTERN_OK: $pat"
        else
            echo "  PATTERN_MISS: $pat"
        fi
    done
    # Issue #1134: return bash-convention (0=success, 1=fail). Внутренняя
    # ``rc=0`` означала success — возвращаем как есть, callers через
    # ``if check_patterns; then`` получат SUCCESS при rc=0 и FAIL при rc=1.
    return $rc
}

# Issue #3971 — результат, видный только в сравнении с музыкой ДО шага (поле шага music_compare: «ускорь» — тот же трек
# быстрее, «выключи» — играла и выключена). Решает e2e_events.py compare по строкам деки за акт (какие строки — решает
# он, сюда — все строки [music]); итог — строкой паттерна. rc 0 — сверки у шага нет или она прошла; 1 — не прошла.
check_music_compare() {  # $1 = label, $2 = файл сценария, $3 = начало окна шага (UTC робота)
    local raw kind out
    [ -n "$2" ] && [ -f "$2" ] || return 0
    if ! raw="$(python3 "$(_events_py)" compare --scenario "$2" --label "$1" </dev/null 2>&1)"; then
        echo "  PATTERN_MISS: music_compare не разобрано: ${raw}"
        return 1
    fi
    kind="$(printf '%s\n' "$raw" | _ev_kv compare)"
    case "$kind" in ''|-) return 0 ;; esac
    # #5002: строки деки после конца шага не судятся. Судья compare и так режет
    # --since, верхней границы у него нет -- её ставит окно fetch.
    local until
    until="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%S.%NZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%S.%NZ)"
    out="$(_events_fetch "${E2E_RUN_BEFORE:-600s}" '\[music\] ' "$until" \
        | python3 "$(_events_py)" compare --scenario "$2" --label "$1" --since "$3" 2>&1)"
    if [ "$(printf '%s\n' "$out" | _ev_kv ok)" = "1" ]; then
        echo "  PATTERN_OK: music_compare=${kind}: $(printf '%s\n' "$out" | _ev_kv detail)"
        return 0
    fi
    echo "  PATTERN_MISS: music_compare=${kind}: $(printf '%s\n' "$out" | _ev_kv detail | grep . || printf '%s' "$out")"
    return 1
}

# Проверка эха диалога в Telegram (issue #1196, L2).
#
# После голосового e2e проверяем, что telegram_node получил ответ
# dialog_node. Без внешнего Telegram — дёшево, ловит разрыв
# диалог↔бот. Признак: счётчик ``telegram_message_total{out,...}`` на
# :9101/metrics вырос (бот отправил сообщение) ИЛИ в логах telegram-bot
# есть вызов send_message. Если метрики недоступны (prometheus_client
# не установлен / старый образ) — fallback на логи, SKIP если нет
# вообще никаких признаков эха (это ок: голосовой e2e не обязан
# отправлять сообщения в чат; проверка — полуавтомат для RUN_NOW).
#
# Usage: check_telegram_echo <before_rfc3339>
# Возвращает: 0 = эхо подтверждено (метрика out>0 или send_message в логах),
#             1 = эха нет (не баг — просто не было отправки)
#             2 = telegram_node недоступен (SSH/метрики) — SKIP
check_telegram_echo() {
    local before="$1"
    local tg_logs tg_metrics out_count

    # 1. Метрики telegram-bot (:9101) — самый надёжный признак.
    tg_metrics="$(${ROBOT_SSH} "docker exec telegram-bot python3 -c \"
import urllib.request
try:
    data = urllib.request.urlopen('http://localhost:9101/metrics', timeout=5).read().decode()
except Exception as e:
    print('METRICS_UNAVAILABLE', e)
    raise SystemExit(0)
for line in data.splitlines():
    if line.startswith('telegram_message_total') and 'direction=\"out\"' in line:
        print(line)
\" 2>/dev/null" 2>/dev/null || echo '')"
    if [ -z "$tg_metrics" ]; then
        log "TG_ECHO: метрики недоступны (нет prometheus_client / старый образ) — fallback на логи"
    else
        out_count="$(printf '%s\n' "$tg_metrics" | grep 'direction="out"' | grep -oE '[0-9]+$' | head -1)"
        if [ -n "$out_count" ] && [ "${out_count:-0}" -gt 0 ]; then
            log "TG_ECHO: ✅ telegram_message_total{out,...} = ${out_count} (бот отправлял сообщения)"
            return 0
        fi
        log "TG_ECHO: метрика out=0 (голосовой e2e обычно не шлёт сообщения в чат) — смотрим логи"
    fi

    # 2. Логи telegram-bot: наличие send_message / dialogue response echo.
    #    Для голосового e2e без активного чата эхо не уходит, но
    #    telegram_node ПРИНИМАЕТ /voice/dialogue/response и логирует
    #    "Dropping dialogue echo" — это и есть доказательство связи
    #    диалог↔бот (L2 ловит именно разрыв на этом участке).
    tg_logs="$(${ROBOT_SSH} "docker logs telegram-bot --since '${before}' 2>&1" 2>/dev/null || echo '')"
    if printf '%s' "$tg_logs" | grep -qiE "send_message|response_echo|dialogue.*echo|Echo.*chat|Dropping dialogue echo|Failed to echo"; then
        log "TG_ECHO: ✅ telegram_node получил ответ dialog_node (send_message / echo evidence)"
        printf '%s\n' "$tg_logs" | grep -iE "send_message|response_echo|dialogue.*echo|Echo.*chat|Dropping dialogue echo|Failed to echo" | tail -3 > "$OUT_DIR/tg_echo_evidence.txt" 2>/dev/null || true
        return 0
    fi

    # 3. Ни метрик, ни логов — сервис может быть не готов/не в этом контейнере.
    if ! ${ROBOT_SSH} "docker ps --filter name=telegram-bot --format '{{.Status}}'" 2>/dev/null | grep -q Up; then
        log "TG_ECHO: ⚠️ контейнер telegram-bot не запущен — SKIP"
        return 2
    fi
    log "TG_ECHO: эха нет (метрика out=0, send_message в логах нет) — голосовой e2e это допускает"
    return 1
}

# Проверка накопления фоновой речи в SpeechAccumulator (backlog-аккумулятор,
# 2026-08-20-voice-backlog-accumulator-design.md). Фраза БЕЗ wake-слова НЕ
# дропается, а копится; маркер — 🗒️ [backlog] accumulated (no_wake_word).
# Используется для шагов с expect=backlog (ds01/ds02 voice_core_suite_v1.json),
# где полного TTS-цикла не будет (wake-gate молча аккумулирует).
# Возвращает 0 если маркер найден, 1 если нет.
check_backlog_accumulated() {  # $1=before_rfc3339
    local before="$1"
    local logs
    logs="$(${ROBOT_SSH} "docker logs voice-assistant --since '${before}' 2>&1" 2>/dev/null || echo '')"
    # v1 (stt_admission_host): «🗒️ [backlog] accumulated (no_wake_word) …»;
    # v2 (dialog_node, ADR-0150 PR-8): «[backlog] accumulated reason=no_wake entries=N».
    printf '%s' "$logs" | grep -qE '\[backlog\] accumulated (\(no_wake_word\)|reason=no_wake)'
}

# vad_reject_reason() — почему шаг НЕ доехал до STT (issue: ложный диагноз).
#
# bug(run 35658231116, 22.09.2026). Шаги n303_bg_boris / n304_bg_grisha_unknown
# отчитались `FAIL backlog_miss` — «backlog accumulation не подтверждён», то
# есть обвинили фичу бэклога. В docker logs робота за то же окно лежало:
#
#   ❌ Речь отклонена: 17.37с (min=0.3, max=15.0)
#
# audio_node выбросил фразу ПО ДЛИНЕ, ещё до STT: реплики этих шагов в
# синтезе minimax звучат 16-17.4с против speech_max_duration=15.0. Ни бэклог,
# ни диаризация, ни LLM в этом не участвовали вообще. Рядом n305 прошёл на
# 14.81с — то есть сценарий был лотереей с зазором 0.19с, а не проверкой.
#
# Диагноз «backlog_miss» отправлял ретро-инженера искать регресс в
# dialog_node, которого там нет. По ADR-0018 честный FAIL обязан называть
# настоящую причину: возвращаем её отдельным kind'ом (vad_rejected), с
# измеренной длительностью и лимитом в тексте шага.
#
# Печатает в stdout человекочитаемую причину и возвращает 0, если фраза была
# отброшена до STT. Если отказа не было — печатает пусто и возвращает 1.
vad_reject_reason() {  # $1=before_rfc3339
    local before="$1" logs hit
    logs="$(${ROBOT_SSH} "docker logs voice-assistant --since '${before}' 2>&1" 2>/dev/null || echo '')"
    # ВАЖЕН ПОРЯДОК: 0.00с проверяем ДО общего «вне окна», иначе общая ветка
    # перехватывает пустой буфер и теряет подсказку про restart (поймано
    # тестом scripts/testing/test_e2e_vad_reject_diagnosis.sh, CASE 4).
    #
    # Захват аудио мёртв (ретро 17.09: «простоял ночь — не слышит голос»):
    # 0.00с означает, что буфер пуст, а не что фраза короткая.
    if printf '%s' "$logs" | grep -qE 'Речь отклонена: 0\.00с'; then
        printf 'vad_rejected — audio_node отдаёт пустой буфер (Речь отклонена: 0.00с): захват микрофона мёртв, лечится docker restart voice-assistant'
        return 0
    fi
    # Длина вне окна VAD (главный случай — слишком длинная реплика сценария).
    hit="$(printf '%s' "$logs" | grep -oE 'Речь отклонена: [0-9.]+с \(min=[0-9.]+, max=[0-9.]+\)' | tail -1)"
    if [ -n "$hit" ]; then
        printf 'vad_rejected — audio_node отбросил фразу ДО STT: %s' "$hit"
        return 0
    fi
    if printf '%s' "$logs" | grep -qE 'устройство не найдено'; then
        printf 'vad_rejected — audio_node не нашёл ReSpeaker (устройство не найдено): инфра, не робот-логика'
        return 0
    fi
    return 1
}

# emit_step_fail_or_vad() — единая точка вердикта для шагов, которые «не
# долетели». Если audio_node отбросил звук до STT, пишем настоящую причину;
# иначе — исходный kind, как было.
#   $1=label  $2=before_rfc3339  $3=fallback_marker  $4=fallback_kind
emit_step_fail_or_vad() {
    local label="$1" before="$2" fallback_marker="$3" fallback_kind="$4" reason
    if reason="$(vad_reject_reason "$before")"; then
        log "STEP ${label}: ❌ ${reason}"
        log "STEP ${label}: это НЕ регресс робота — фраза сценария не доехала до STT"
        emit_step "${label} FAIL vad_rejected"
        printf '%s\n' "$reason" >> "$OUT_DIR/vad_rejects.log" 2>/dev/null || true
        mark_fail_kind infra
        return 1
    fi
    emit_step "${label} ${fallback_marker}"
    mark_fail_kind "$fallback_kind"
    return 1
}

# eq_command_wav IN OUT [VOICE] — фильтр реплики перед колонкой: highpass + громкость + лимитер (клиппинг-фикс 514e7e87) и
# 1.5 с тишины спереди (adelay; модель окна VAD -- test_e2e_scenario_playable.sh). Одно место на все реплики шага.
eq_command_wav() {  # $1=синтезированный wav $2=wav для колонки $3=голос сценария (необязательный)
    local filter="highpass=f=100,volume=3.0,alimiter=limit=0.98,adelay=1500|all=1"
    case "${3:-}" in
        # #4693: живой A/B/C — только шёпот Валеры получает измеренные +12 dB перед limiter; другие голоса не меняются.
        filipp|kostya) filter="highpass=f=100,volume=3.0,volume=12dB,alimiter=limit=0.98,adelay=1500|all=1" ;;
    esac
    ffmpeg -nostdin -y -i "$1" -af "$filter" -ac 1 -ar 16000 "$2" 2>/dev/null
}

# check_eq_vad_budget LABEL EQ_WAV [PREFIX=STEP] [VOICE]
# Бюджет eq-файла = E2E_VAD_MAX_DURATION - E2E_VAD_OVERHEAD (дефолт 15.0-2.5=12.5 =
# phrase_budget.VAD_BUDGET_S; рассинхрон ловит test_e2e_scenario_playable.sh).
# Печатает "${prefix} ${label}: eq=…s …". Пишет E2E_EQ_DUR / E2E_VAD_BUDGET /
# E2E_EQ_FAIL_REASON (scenario_too_long | eq_duration).
# rc 0 — влезает; 1 — отказ. PREFIX=PRESYNTH: пустой/битый ffprobe = отказ (eq_duration),
# иначе до PLAY не дойдём честно. PREFIX=STEP: ffprobe-сбой advisory (как раньше).
# Один код для presynth_scenario и run_step (#4077 П2).
check_eq_vad_budget() {  # $1=label $2=eq.wav $3=log_prefix $4=voice
    local label="$1" eq_wav="$2" prefix="${3:-STEP}" voice="${4:-}"
    E2E_VAD_MAX_DURATION="${E2E_VAD_MAX_DURATION:-15.0}"
    E2E_VAD_OVERHEAD="${E2E_VAD_OVERHEAD:-2.5}"
    E2E_EQ_FAIL_REASON=""
    local cmd_dur vad_budget
    cmd_dur="$(ffprobe -v error -show_entries format=duration -of csv=p=0 \
        "$eq_wav" 2>/dev/null | head -1)"
    # LC_ALL=C: иначе awk printf даёт "12,50" и сравнение d>b ломается (ru_RU).
    vad_budget="$(LC_ALL=C awk -v m="$E2E_VAD_MAX_DURATION" -v o="$E2E_VAD_OVERHEAD" 'BEGIN{printf "%.2f", m-o}')"
    E2E_EQ_DUR="$cmd_dur"
    E2E_VAD_BUDGET="$vad_budget"
    case "$cmd_dur" in
        ''|*[!0-9.]*)
            if [ "$prefix" = "PRESYNTH" ]; then
                # До PLAY нельзя молча пропустить: eq мог быть битый/ffprobe мёртв.
                log "PRESYNTH ${label}: длительность реплики не измерена (ffprobe) — акт не начинаем"
                E2E_EQ_FAIL_REASON=eq_duration
                return 1
            fi
            # STEP: ffprobe нет или ответил мусором — не валим прогон (advisory).
            log "${prefix} ${label}: длительность реплики не измерена (ffprobe недоступен) — проверка окна VAD пропущена"
            return 0 ;;
    esac
    # #4077 П2: явный eq=… в логе (presynth и run_step) — для --learn и разбора.
    log "${prefix} ${label}: eq=${cmd_dur}s budget=${vad_budget}s"
    if LC_ALL=C awk -v d="$cmd_dur" -v b="$vad_budget" 'BEGIN{exit !(d>b)}'; then
        log "${prefix} ${label}: ❌ реплика ${cmd_dur}s не влезает в окно VAD робота (бюджет ${vad_budget}s = speech_max_duration ${E2E_VAD_MAX_DURATION}s - VAD-накладка ${E2E_VAD_OVERHEAD}s)"
        if [ "$prefix" = "STEP" ]; then
            log "STEP ${label}: audio_node отбросит её до STT — играть бессмысленно. Это баг СЦЕНАРИЯ (реплику надо разбить), не робота."
        fi
        printf '%s %s: eq=%ss > budget %ss (speech_max_duration=%s, overhead=%s, provider=%s voice=%s)\n' \
            "$prefix" "$label" "$cmd_dur" "$vad_budget" "$E2E_VAD_MAX_DURATION" "$E2E_VAD_OVERHEAD" \
            "${E2E_TTS_PROVIDER_RESOLVED:-$E2E_TTS_PROVIDER}" "$voice" \
            >> "$OUT_DIR/vad_rejects.log" 2>/dev/null || true
        E2E_EQ_FAIL_REASON=scenario_too_long
        return 1
    fi
    # Меньше секунды запаса — шаг-лотерея (n305 набрал 12.41s при бюджете 12.50s).
    if LC_ALL=C awk -v d="$cmd_dur" -v b="$vad_budget" 'BEGIN{exit !(b-d<1.0)}'; then
        log "${prefix} ${label}: ⚠️ реплика ${cmd_dur}s при бюджете ${vad_budget}s — запас < 1s, шаг на грани отказа"
    fi
    return 0
}

# play_eq_wav WAV — громкость динамика 100% (по умолчанию; явный >100% доступен через inputs.volume в workflow,
# e.g. -f volume=120) и реплика в колонку.
#
# #4608: результат paplay проверяется (код возврата + `pa_context_connect() failed` в выводе). Провал -- до
# E2E_PLAY_RETRIES повторов (по умолчанию 2) с паузой E2E_PLAY_RETRY_PAUSE; не вышло -- E2E_PLAY_FAILED=1,
# E2E_PLAY_FAIL_REASON и rc=1: вызывающий шаг краснеет `FAIL stand_play_failed` (сбой стенда, не «робот не принял
# фразу»). Раньше PLAY_FAIL только печатался, и 16 шагов с мёртвым PulseAudio записались роботу как no_accept.
play_eq_wav() {  # $1=wav после eq_command_wav
    E2E_PLAY_FAILED=0
    E2E_PLAY_FAIL_REASON=""
    pactl set-sink-volume @DEFAULT_SINK@ 100% 2>/dev/null || true
    local try=1 max=$(( ${E2E_PLAY_RETRIES:-2} + 1 )) out rc reason
    while :; do
        out="$(paplay "$1" 2>&1)"; rc=$?
        if [ "$rc" = "0" ] && ! printf '%s' "$out" | grep -q 'pa_context_connect() failed'; then
            log "  PLAY_DONE"
            return 0
        fi
        if printf '%s' "$out" | grep -q 'pa_context_connect() failed'; then reason="pulse_connect_failed"; else reason="paplay_rc=${rc}"; fi
        log "  PLAY_FAIL (попытка ${try}/${max}, ${reason}): $(printf '%s' "$out" | head -n 1)"
        [ "$try" -ge "$max" ] && break
        try=$(( try + 1 ))
        sleep "${E2E_PLAY_RETRY_PAUSE:-3}"
    done
    E2E_PLAY_FAILED=1
    E2E_PLAY_FAIL_REASON="$reason"
    return 1
}

# step_stand_play_failed LABEL -- шаг не может судиться: фраза не сыграна (#4608). Итог шага `FAIL stand_play_failed`,
# причина FAIL -- stand (маркер E2E_STAND_FAIL). Сводка считает такие шаги отдельно от сбоев робота.
step_stand_play_failed() {  # $1=label
    log "STEP $1: ❌ фраза не сыграна (${E2E_PLAY_FAIL_REASON:-?}) после ${E2E_PLAY_RETRIES:-2} повторов -- сбой СТЕНДА, роботу фраза не звучала"
    emit_step "$1 FAIL stand_play_failed (${E2E_PLAY_FAIL_REASON:-?})"
    mark_fail_kind stand
}

# phrase_eq_wav TEXT VOICE BASE — синтез фразы восстановления (тот же synth_command с кэшем, что у фраз шага) в
# BASE.wav и фильтр в BASE_eq.wav. rc 1 -- синтез не удался (лог -- BASE.log).
phrase_eq_wav() {  # $1=text $2=voice $3=base (без .wav)
    ensure_outdir
    synth_command "$1" "$2" "$3.wav" > "$3.log" 2>&1 || return 1
    eq_command_wav "$3.wav" "$3_eq.wav" "$2"
}

# --- issue #3989 — ОДНО восстановление шага ---------------------------------------------------------------
# Судья (e2e_events.py) сказал: фраза ушла в бэклог без вейка (no_wake: STT потерял «Робот», n301/n704/n1004 марафона
# 23.10) или ход проглотила тишина (silenced: «замолчи» прошлого шага/акта). Харнесс делает то, что сделал бы человек,
# один раз за шаг: no_wake -- «Робот!» (голый вейк подхватывает свежий бэклог, ответ -- по подхвату), silenced --
# «Робот, говори.» и фраза шага ещё раз (что именно -- RECOVERY в e2e_events.py, кому можно -- recover_kinds).
# В лог акта -- маркер E2E_RECOVER <вид> <шаг> (recover_mark, тот же вид, что на старте акта), итог шага --
# «OK recovered_<вид>», не чистый OK (scenario-цикл).
# Выход: E2E_WAIT_RC/E2E_REPLY_* последнего ожидания, BEFORE -- начало его окна. Восстановления не было (нельзя,
# уже было) или оно не сработало -- E2E_WAIT_RC=4: run_step пишет честный FAIL turn_<вид>.
step_recover() {  # $1=label $2=text $3=voice $4=safe
    local label="$1" voice="$3" safe="$4" kind="$E2E_REPLY_VERDICT" phrase replay keep_silent
    if [ -n "${E2E_STEP_RECOVERED:-}" ]; then
        log "STEP ${label}: ${kind} -- восстановление шага уже было (${E2E_STEP_RECOVERED}), второго нет"
        return 0
    fi
    if ! recover_allowed "$kind"; then
        log "STEP ${label}: ${kind} -- восстановление шагу не разрешено (recover: ${E2E_STEP_RECOVER_KINDS:--})"
        return 0
    fi
    phrase="$(recovery_field "$kind" phrase)"
    replay="$(recovery_field "$kind" replay)"
    if ! phrase_eq_wav "$phrase" "$voice" "$OUT_DIR/rec_${kind}_${safe}"; then
        log "STEP ${label}: ❌ восстановление ${kind}: синтез «${phrase}» не удался ($(tail -1 "$OUT_DIR/rec_${kind}_${safe}.log" 2>/dev/null)) -- роботу ничего не сказано"
        return 0
    fi
    E2E_STEP_RECOVERED="$kind"
    recover_mark "$kind" "$label" "phrase=«${phrase}» replay=${replay} after=${E2E_REPLY_AFTER:-?}s"
    BEFORE="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%SZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%SZ)"
    E2E_LAST_PLAY_SINCE="$BEFORE"
    log "STEP ${label}: восстановление ${kind}: «${phrase}»"
    play_eq_wav "$OUT_DIR/rec_${kind}_${safe}_eq.wav"
    if [ "$replay" != "1" ]; then
        step_wait_after_play "$BEFORE" 0
        return 0
    fi
    # Снятие тишины -- ход без речи (Tier-1 unsilence): ждём его конца как silent_ok-шага.
    keep_silent="${E2E_STEP_SILENT_OK:-0}"
    E2E_STEP_SILENT_OK=1
    wait_reply_done "$BEFORE" 0
    E2E_WAIT_RC=$?
    E2E_STEP_SILENT_OK="$keep_silent"
    if [ "$E2E_WAIT_RC" != "0" ]; then
        log "STEP ${label}: ❌ восстановление ${kind}: «${phrase}» не сработало (verdict=${E2E_REPLY_VERDICT}, ${E2E_REPLY_REASON:--}) -- фразу шага не повторяю"
        E2E_WAIT_RC=4
        E2E_REPLY_VERDICT="$kind"
        return 0
    fi
    BEFORE="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%SZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%SZ)"
    E2E_LAST_PLAY_SINCE="$BEFORE"
    log "STEP ${label}: восстановление ${kind}: тишина снята -- фраза шага ещё раз"
    play_eq_wav "$OUT_DIR/cmd_${safe}_eq.wav"
    step_wait_after_play "$BEFORE" 0
}

# step_wake_replay LABEL SAFE -- решение Шифу 06.11 (глухота вейка): ОДНО правило для любого шага с вейком -- при no_wake
# (фраза принята без вейка и ушла в бэклог, хода не было) фраза шага звучит ещё раз, ВСЕГО до E2E_WAKE_MAX_ATTEMPTS попыток
# (e2e_events.WAKE_MAX_ATTEMPTS, считая первую). Решает код e2e_events.py (``wake-retry``): повтор разрешён и шагу,
# запретившему recover (это глухота STT, а не ответ робота); повтора НЕТ, если ход был, шаг сам проверяет вейк
# (expect: backlog), перебивает речь (barge_in) или попытки кончились. Номер попытки -- E2E_STEP_WAKE_ATTEMPT (на шаг,
# через retry_acceptance), в отчёте шага -- wake_attempt=N/3. В лог акта -- E2E_RECOVER wake_replay <шаг>, итог шага,
# прошедшего на 2-й/3-й попытке, -- «OK recovered_wake_replay», не чистый OK. Выход как у step_recover:
# E2E_WAIT_RC/E2E_REPLY_* последнего ожидания, BEFORE -- начало его окна.
step_wake_replay() {  # $1=label $2=safe
    local label="$1" safe="$2" out attempt
    while [ "${E2E_WAIT_RC:-0}" = "4" ] && [ "${E2E_REPLY_VERDICT:-}" = "no_wake" ]; do
        attempt="${E2E_STEP_WAKE_ATTEMPT:-1}"
        out="$(python3 "$(_events_py)" wake-retry --expect "${expect:-cycle}" --verdict "${E2E_REPLY_VERDICT:-}"             --attempt "$attempt" --text "${text:-}" --barge-in "${_barge_mode:-0}")"
        if [ "$(printf '%s
' "$out" | _ev_kv retry)" != "1" ]; then
            log "STEP ${label}: no_wake -- повтора фразы нет ($(printf '%s
' "$out" | _ev_kv reason), wake_attempt=${attempt}/${E2E_WAKE_MAX_ATTEMPTS})"
            return 0
        fi
        E2E_STEP_WAKE_ATTEMPT=$((attempt + 1))
        E2E_STEP_WAKE_REPLAYED=1
        E2E_STEP_RECOVERED="wake_replay"
        recover_mark wake_replay "$label" "wake_attempt=${E2E_STEP_WAKE_ATTEMPT}/${E2E_WAKE_MAX_ATTEMPTS} after=${E2E_REPLY_AFTER:-?}s"
        BEFORE="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%SZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%SZ)"
        E2E_LAST_PLAY_SINCE="$BEFORE"
        log "STEP ${label}: вейк потерян -- фраза шага ещё раз (wake_attempt=${E2E_STEP_WAKE_ATTEMPT}/${E2E_WAKE_MAX_ATTEMPTS})"
        play_eq_wav "$OUT_DIR/cmd_${safe}_eq.wav"
        step_wait_after_play "$BEFORE" 0
    done
}

# step_stt_replay LABEL SAFE — #4196 (n411/n506 марафона-3: STT «говори» -> «гарри», «темп» исказил): ход БЫЛ, но принятая
# фраза (``✅ ПРИНЯТО``) разошлась с фразой шага по ключевому слову (поле ``stt_keys``) -- судить робота по входу, которого
# человек не говорил, нельзя. Шаг, которому разрешён ``stt_replay`` (``recover``), играет свою фразу ЕЩЁ РАЗ, один раз за
# шаг; судит судья e2e_events.py (``stt``). Окно шага (STEP_BEFORE: паттерны, acceptance, music_compare) начинается с
# повтора -- искажённый ход не судится. Итог шага -- «OK recovered_stt_replay», маркер E2E_RECOVER stt_replay <шаг>; повтор
# снова искажён -- второго звукового нет. Последняя попытка -- не звуком, а топиком: судья stt-replay-inject
# (e2e_events.py) говорит inject, и шаг зовёт step_stt_inject (оригинал фразы в /voice/stt/utterance). Ход после
# инъекции -- «OK recovered_stt_inject after_recover_stt_replay», не чистый PASS; инъекция не легла -- прежний
# честный FAIL с меткой inject_failed. Не инжектить: исход шага уже в окне (#4955), инъекция в шаге уже была,
# шаг её запретил, barge_in. Восстановленный другим видом шаг не сверяется: первый ПРИНЯТО окна --
# уже «Робот!» подхвата или реплика тишины, а не фраза шага. Выход как у step_wake_replay: E2E_WAIT_RC/E2E_REPLY_*
# последнего ожидания, BEFORE -- начало его окна.
#
# #4196 (n506 марафона-6): повтор допустим, только если первое исполнение НЕ состоялось. Исход шага (его паттерны и
# сверка music_compare) в окне первой попытки уже есть -- «ускорь» 134 -> 145 BPM исполнено; второй раз команда даёт
# другой исход («потолок»), и шаг краснеет за харнесс, а не за робота. Тогда повтора нет, шаг судится по первому
# исполнению (``stt --executed 1`` -> ``kept=executed``). Паттернов у шага нет -- исход не определён, повтор как раньше.
#
# #4694 (17.11, n805b run 43636148539): STT вернул не команду, а мусор («говори» -> «колории»), и судья сказал
# silenced -- ход проглотила тишина, потому что команда до неё не дошла. Это не FAIL с первой попытки. Решает
# e2e_events.stt_garbage_retry (``stt-retry``): слово шага потеряно и ПРИНЯТО не похоже на команду -- фраза ещё раз,
# пока попытка меньше STT_GARBAGE_MAX_ATTEMPTS (считая первую). Исчерпание -- честный FAIL, не зелёный. Шагу без
# stt_replay повтор не даётся: команда узнана, а робот её проглотил -- это настоящая тишина, FAIL как раньше.
#
# #4741/#4738 + Шифу 17.11: heard≠expected без stt_keys (ниже, цикл step_stt_replay) -- тот же потолок, не один повтор.
# Каждая попытка пишет stt_attempt=N/max; в вердикте шага счётчик тот же. Падение тула и отказ действия не повторяются.
# #4955 (n812/n903, марафон #4950): у шага без stt_keys той же проверки исхода не было -- харнесс повторял фразу
# поверх уже исполненного хода (все паттерны шага в окне первой попытки), повтор терял вейк и шаг краснел за харнесс.
# Теперь повтор разрешён судьёй stt_miss_retry, но исход шага уже в окне -- повтора нет, шаг судится по первому
# исполнению (тот же лог, что у ветки #4196). Исчерпание (retry=0, attempts_exhausted) эту проверку не проходит.
_stt_step_executed() {  # $1=label $2=начало окна первой попытки; rc 0 -- исход шага в окне уже есть
    local -a pats=()
    # #4981: у шага нет паттернов, но ожидаемый тул уже вызван в окне первой попытки --
    # ход исполнен, повторять фразу поверх него нельзя (тот же смысл, что #4955).
    # Решает e2e_events.tool_called_since; bash только спрашивает.
    if _stt_tools_executed "$1" "$2"; then
        return 0
    fi
    [ -n "${patterns_json:-}" ] && [ "$patterns_json" != "[]" ] || return 1
    mapfile -t pats < <(printf '%s' "$patterns_json" \
        | python3 -c 'import json,sys
for p in json.load(sys.stdin):
    print(p.replace("\n", " "))' | tr -d '\015')
    [ "${#pats[@]}" -gt 0 ] || return 1
    check_patterns "$2" "${pats[@]}" > /dev/null || return 1
    check_music_compare "$1" "${SCENARIO_FILE:-}" "$2" > /dev/null || return 1
    return 0
}

# _stt_tools_executed LABEL SINCE — rc 0, если каждый expected_tool_calls шага вызван не раньше SINCE.
# Пустой список / нет сценария / лог не прочитан -- rc 1 (исход не доказан, повтор как раньше).
_stt_tools_executed() {
    local label="$1" since="$2" tools raw called
    [ -n "${SCENARIO_FILE:-}" ] && [ -f "$SCENARIO_FILE" ] || return 1
    tools="$(python3 -c 'import json,sys
scen=json.load(open(sys.argv[1], encoding="utf-8"))
label=sys.argv[2]
for step in scen.get("steps") or []:
    if step.get("label") == label:
        acc=step.get("acceptance") or {}
        names=acc.get("expected_tool_calls") or []
        sys.stdout.write(",".join(str(n) for n in names))
        break
' "$SCENARIO_FILE" "$label" 2>/dev/null || true)"
    [ -n "$tools" ] || return 1
    # Окно режет docker logs --since (на роботе). Второй фильтр по метке строки здесь не нужен:
    # фейк --since не режет, а строки фикстур -- {NOW-x}, старше UTC-штампа BEFORE. Судья
    # tool_called_since с since режет окно сам, когда его зовут напрямую (приёмка после повтора).
    raw="$(${ROBOT_SSH} "date +%s.%N; docker logs voice-assistant --since '${since}' 2>&1" 2>/dev/null || echo '')"
    called="$(printf '%s\n' "$raw" | python3 "$(_events_py)" tool-since --tools "$tools" 2>/dev/null | _ev_kv called)"
    [ "$called" = "1" ]
}

# step_heard -- последний «✅ ПРИНЯТО» окна BEFORE, который не эхо собственного TTS (#4981).
# Пустая строка -- фразу STT не принял (или принял только эхо колонки). Решает e2e_events.step_answer:
# приём внутри SpeechEvent started … finished/cancelled/rejected (или до «Воспроизведение завершено»)
# и приём с флагом hardware AEC «во время TTS» -- не ответ шага. Текст фразы не сравнивается.
# Последний не-эхо, не первый: окно повтора начинается с нового PLAY, и принятая там фраза --
# ответ на повтор. Первая строка всего файла -- ПРИНЯТО прошлого хода, его судить уже нельзя.
step_heard() {
    local raw heard
    # Окно режет docker logs --since (на роботе). --since в step-answer не передаём: фейк его не
    # режет, а строки фикстур -- {NOW-x}, старше UTC-штампа BEFORE. Эхо TTS отсекает сам судья.
    raw="$(${ROBOT_SSH} "date +%s.%N; docker logs voice-assistant --since '${BEFORE}' 2>&1" 2>/dev/null || echo '')"
    heard="$(printf '%s\n' "$raw" | python3 "$(_events_py)" step-answer 2>/dev/null | _ev_kv heard)"
    case "$heard" in ""|-) printf '' ;; *) printf '%s' "$heard" ;; esac
}

step_stt_replay() {  # $1=label $2=safe
    local label="$1" safe="$2" heard out kept keys timeout=0 decision attempt reason replay_inj
    [ -z "${E2E_STEP_STT_REPLAYED:-}" ] || return 0
    [ "${_barge_mode:-0}" = "1" ] && return 0
    heard="$(step_heard)"
    # #4196: opt-in stt_keys, ход был (rc=0). Не return 0 на «не этот путь» -- ниже общий промах без ключей.
    if [ "${E2E_WAIT_RC:-0}" = "0" ] && recover_allowed stt_replay \
        && [ -z "${E2E_STEP_RECOVERED:-}" ] \
        && [ -n "${SCENARIO_FILE:-}" ] && [ -f "$SCENARIO_FILE" ] && [ -n "$heard" ]; then
        out="$(python3 "$(_events_py)" stt --scenario "$SCENARIO_FILE" --label "$label" --heard "$heard" 2>&1)" || {
            log "STEP ${label}: ❌ сверка ПРИНЯТО со словами шага не разобрана: ${out}"
            return 0
        }
        if [ "$(printf '%s\n' "$out" | _ev_kv stt_ok)" = "0" ]; then
            if _stt_step_executed "$label" "${STEP_BEFORE:-$BEFORE}" \
                && kept="$(python3 "$(_events_py)" stt --scenario "$SCENARIO_FILE" --label "$label" --heard "$heard" --executed 1 2>&1)" \
                && [ "$(printf '%s\n' "$kept" | _ev_kv kept)" = "executed" ]; then
                log "STEP ${label}: STT исказил фразу (услышано «${heard}», нет слов: $(printf '%s\n' "$kept" | _ev_kv missing)), но исход шага в окне уже есть -- команда исполнена, повтора нет (stt_replay не нужен), шаг судится по первому исполнению"
                return 0
            fi
            E2E_STEP_STT_REPLAYED=1
            E2E_STEP_RECOVERED="stt_replay"
            recover_mark stt_replay "$label" "heard=«${heard}» missing=$(printf '%s\n' "$out" | _ev_kv missing)"
            [ -n "${STEP_FIRST_BEFORE:-}" ] || STEP_FIRST_BEFORE="${STEP_BEFORE:-$BEFORE}"
            BEFORE="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%SZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%SZ)"
            E2E_LAST_PLAY_SINCE="$BEFORE"
            STEP_BEFORE="$BEFORE"
            log "STEP ${label}: STT исказил фразу (услышано «${heard}», нет слов: $(printf '%s\n' "$out" | _ev_kv missing)) -- фраза шага ещё раз (stt_replay), окно шага с повтора"
            play_eq_wav "$OUT_DIR/cmd_${safe}_eq.wav"
            step_wait_after_play "$BEFORE" 0
            # Повтор снова исказил ключевое слово -- второго звукового нет. Последняя попытка топиком, если
            # судья stt-replay-inject её разрешил (слова снова не нашлись, исход шага в окне ещё не наступил,
            # инъекция шагу не запрещена и в шаге её ещё не было). Ход после инъекции -- recovered_stt_inject,
            # не чистый PASS; инъекция не легла -- метка inject_failed, и run_step пишет прежний честный FAIL.
            heard="$(step_heard)"
            out="$(python3 "$(_events_py)" stt --scenario "$SCENARIO_FILE" --label "$label" --heard "$heard" 2>&1)" || {
                log "STEP ${label}: сверка ПРИНЯТО после stt_replay не разобрана: ${out} -- инъекции нет"
                return 0
            }
            if [ "$(printf '%s\n' "$out" | _ev_kv stt_ok)" = "0" ]; then
                replay_inj="$(python3 "$(_events_py)" stt-replay-inject --stt-ok 0 --replayed 1 \
                    --fallback "${E2E_STT_INJECT_FALLBACK:-1}" --injected "${E2E_STEP_STT_INJECTED:-0}" \
                    --barge-in "${_barge_mode:-0}" \
                    --executed "$(_stt_step_executed "$label" "${STEP_BEFORE:-$BEFORE}" && echo 1 || echo 0)" 2>&1)" || {
                    log "STEP ${label}: решение об инъекции после stt_replay не разобрано: ${replay_inj} -- инъекции нет"
                    return 0
                }
                if [ "$(printf '%s\n' "$replay_inj" | _ev_kv inject)" = "1" ]; then
                    if step_stt_inject "$label" "${text:-}"; then
                        return 0
                    fi
                    E2E_STT_REPLAY_INJECT_FAILED=1
                    E2E_STT_MISS_FAIL=1
                    log "STEP ${label}: инъекция после stt_replay не легла (inject_failed) -- шаг судится по повторному промаху, честный FAIL"
                else
                    log "STEP ${label}: после stt_replay слова снова не нашлись, инъекции нет ($(printf '%s\n' "$replay_inj" | _ev_kv reason))"
                fi
            fi
            return 0
        fi
    fi
    # #4741/#4738 + Шифу 17.11: шаг без stt_keys, гипотеза не пустая, но не та фраза. rc=0 (ход на чужом
    # входе) или rc=1 (ПРИНЯТО есть, цикл не закрылся -- «Thank you.»). Повтор, пока попытка меньше потолка
    # stt-miss (STT_GARBAGE_MAX_ATTEMPTS, считая первую). Каждая попытка логируется. Исчерпание -- честный
    # FAIL со счётчиком stt_attempt, не PASS. Таймаут без гипотезы / совпавшая фраза / падение -- не этот
    # класс. Словаря подмен нет. Числа потолка в bash нет: его отдаёт stt-miss.
    case "${E2E_WAIT_RC:-0}" in 0|1) ;; *) return 0 ;; esac
    if [ -n "${SCENARIO_FILE:-}" ] && [ -f "$SCENARIO_FILE" ]; then
        keys="$(python3 "$(_events_py)" stt --scenario "$SCENARIO_FILE" --label "$label" --heard "${heard:--}" 2>/dev/null | _ev_kv keys)"
        [ "${keys:-0}" = "0" ] || return 0
    fi
    while :; do
        case "${E2E_WAIT_RC:-0}" in 0|1) ;; *) return 0 ;; esac
        timeout=0
        [ "${E2E_WAIT_RC:-0}" = "1" ] && timeout=1
        attempt="${E2E_STEP_STT_ATTEMPT:-1}"
        decision="$(python3 "$(_events_py)" stt-miss --text "${text:-}" --heard "$heard" \
            --attempt "$attempt" --timeout "$timeout" --barge-in "${_barge_mode:-0}" \
            --fallback "${E2E_STT_INJECT_FALLBACK:-1}" --injected "${E2E_STEP_STT_INJECTED:-0}" 2>&1)" || {
            log "STEP ${label}: решение о промахе STT не разобрано: ${decision} -- повтора нет"
            return 0
        }
        reason="$(printf '%s\n' "$decision" | _ev_kv reason)"
        max="$(printf '%s\n' "$decision" | _ev_kv max)"
        if [ "$(printf '%s\n' "$decision" | _ev_kv retry)" != "1" ]; then
            # #4951: честные повторы кончились -- последняя попытка топиком (#4951, решение Шифу 19.11).
            # Инъекции не было (rc 2/3) -- ниже прежний честный FAIL stt_miss.
            if [ "$reason" = "inject" ] && step_stt_inject "$label" "${text:-}"; then
                return 0
            fi
            if [ "$reason" = "attempts_exhausted" ] || [ "$reason" = "inject" ]; then
                log "STEP ${label}: STT промах на всех попытках (услышано «${heard}», stt_attempt=${attempt}/${max}) -- повтора нет, честный FAIL"
                emit_step "${label} FAIL stt_miss stt_attempt=${attempt}/${max}"
                mark_fail_kind no_reaction
                E2E_STT_MISS_FAIL=1
            else
                log "STEP ${label}: услышано «${heard:-}» -- повтора по промаху STT нет (${reason}, stt_attempt=${attempt}/${max})"
            fi
            return 0
        fi
        # #4955: судья разрешил повтор, но исход шага (его паттерны и сверка music_compare) в окне первой попытки
        # уже есть -- команда исполнена, второй раз дал бы другой исход. Повтора нет, шаг судится по первому
        # исполнению. Паттернов нет -- исход не определён, повтор как раньше. Второй промах сюда не входит:
        # у него retry=0 (attempts_exhausted), проверка стоит только на пути retry=1.
        if _stt_step_executed "$label" "${STEP_BEFORE:-$BEFORE}"; then
            log "STEP ${label}: STT промах (услышано «${heard}», ждали «${text}»), но исход шага в окне уже есть -- команда исполнена, повтора нет (stt_replay не нужен), шаг судится по первому исполнению"
            return 0
        fi
        E2E_STEP_STT_ATTEMPT=$((attempt + 1))
        E2E_STEP_STT_REPLAYED=1
        E2E_STEP_RECOVERED="stt_replay"
        recover_mark stt_replay "$label" "heard=«${heard}» stt_miss=1 stt_attempt=${E2E_STEP_STT_ATTEMPT}/${max}"
        [ -n "${STEP_FIRST_BEFORE:-}" ] || STEP_FIRST_BEFORE="${STEP_BEFORE:-$BEFORE}"
        BEFORE="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%SZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%SZ)"
        E2E_LAST_PLAY_SINCE="$BEFORE"
        STEP_BEFORE="$BEFORE"
        log "STEP ${label}: STT промах (услышано «${heard}», ждали «${text}») -- фраза шага ещё раз (stt_attempt=${E2E_STEP_STT_ATTEMPT}/${max}), окно шага с повтора"
        play_eq_wav "$OUT_DIR/cmd_${safe}_eq.wav" || return 0
        step_wait_after_play "$BEFORE" 0
        heard="$(step_heard)"
    done
}

# step_stt_garbage_retry LABEL SAFE — #4694 (17.11): вердикт silenced, но ПРИНЯТО -- не команда шага, а мусор STT
# («говори» -> «колории», n805b run 43636148539). Харнесс не ставит FAIL с первой попытки: e2e_events.stt_garbage_retry
# (``stt-retry``) разрешает повтор, пока попытка меньше STT_GARBAGE_MAX_ATTEMPTS (считая первую). Каждая попытка
# логируется (stt_attempt=N/max). Окно шага -- с повтора, как у step_stt_replay; итог прошедшего повтора --
# «OK recovered_stt_replay», не чистый OK. Исчерпание (повтор тоже мусор) оставляет E2E_WAIT_RC=4, и run_step пишет
# честный FAIL со счётчиком stt_attempt. Потолок -- константа e2e_events (поле max ответа ``stt-retry``), не флаг
# «уже повторяли». Шагу без stt_replay, пустому ПРИНЯТО и шагу, уже спасённому другим видом, -- повтора нет.
# Команда узнана, а тишина осталась -- не этот класс (command_heard): отказ действия, FAIL сразу.
step_stt_garbage_retry() {  # $1=label $2=safe
    local label="$1" safe="$2" heard out missing decision attempt max reason
    # Цикл, как у step_wake_replay: повтор сам ждёт ответ, и второй мусор судится здесь же,
    # до того как run_step напишет FAIL по rc=4.
    while [ "${E2E_WAIT_RC:-0}" = "4" ] && [ "${E2E_REPLY_VERDICT:-}" = "silenced" ]; do
        recover_allowed stt_replay || return 0
        [ -z "${E2E_STEP_RECOVERED:-}" ] || [ "${E2E_STEP_RECOVERED}" = "stt_replay" ] || return 0
        [ -n "${SCENARIO_FILE:-}" ] && [ -f "$SCENARIO_FILE" ] || return 0
        heard="$(step_heard)"
        [ -n "$heard" ] || { log "STEP ${label}: silenced, ПРИНЯТО в окне нет -- повтора по мусору STT нет"; return 0; }
        out="$(python3 "$(_events_py)" stt --scenario "$SCENARIO_FILE" --label "$label" --heard "$heard" 2>&1)" || {
            log "STEP ${label}: сверка ПРИНЯТО со словами шага не разобрана: ${out} -- повтора по мусору STT нет"
            return 0
        }
        missing="$(printf '%s\n' "$out" | _ev_kv missing)"
        attempt="${E2E_STEP_STT_ATTEMPT:-1}"
        decision="$(python3 "$(_events_py)" stt-retry --text "${text:-}" --heard "$heard" \
            --attempt "$attempt" --missing "${missing:--}" --allowed 1 \
            --fallback "${E2E_STT_INJECT_FALLBACK:-1}" --injected "${E2E_STEP_STT_INJECTED:-0}" 2>&1)" || {
            log "STEP ${label}: решение о повторе мусора STT не разобрано: ${decision} -- повтора нет"
            return 0
        }
        # Потолок -- поле max того же решения (STT_GARBAGE_MAX_ATTEMPTS). Числа в bash нет.
        max="$(printf '%s\n' "$decision" | _ev_kv max)"
        reason="$(printf '%s\n' "$decision" | _ev_kv reason)"
        if [ "$(printf '%s\n' "$decision" | _ev_kv retry)" != "1" ]; then
            # #4951: повторы мусора кончились -- последняя попытка топиком, а не звуком (решение Шифу 19.11).
            # Инъекции не было (rc 2/3) -- тишина остаётся, прежний честный FAIL по rc=4.
            if [ "$reason" = "inject" ] && step_stt_inject "$label" "${text:-}"; then
                return 0
            fi
            log "STEP ${label}: silenced, услышано «${heard}» -- повтора нет (${reason}, stt_attempt=${attempt}/${max})"
            return 0
        fi
        E2E_STEP_STT_ATTEMPT=$((attempt + 1))
        E2E_STEP_STT_REPLAYED=1
        E2E_STEP_RECOVERED="stt_replay"
        recover_mark stt_replay "$label" "heard=«${heard}» missing=${missing:-?} stt_attempt=${E2E_STEP_STT_ATTEMPT}/${max}"
        [ -n "${STEP_FIRST_BEFORE:-}" ] || STEP_FIRST_BEFORE="${STEP_BEFORE:-$BEFORE}"
        BEFORE="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%SZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%SZ)"
        E2E_LAST_PLAY_SINCE="$BEFORE"
        STEP_BEFORE="$BEFORE"
        log "STEP ${label}: STT вернул не команду, а мусор (услышано «${heard}», нет слов: ${missing:-?}) -- фраза шага ещё раз (stt_attempt=${E2E_STEP_STT_ATTEMPT}/${max})"
        play_eq_wav "$OUT_DIR/cmd_${safe}_eq.wav"
        step_wait_after_play "$BEFORE" 0
    done
}

# step_stt_inject LABEL TEXT — #4951 (решение Шифу 19.11): STT не донёс оригинальную команду шага, и честные повторы
# харнесса кончились (no_accept после всех попыток, мусор до потолка, тишина после повтора). Последняя попытка -- не
# звуком, а топиком: харнесс публикует ОРИГИНАЛЬНУЮ фразу шага в /voice/stt/utterance (source=respeaker,
# provider=e2e_harness) ОДИН раз за шаг, только при живом подписчике (stt_inject_command; публикация в пустоту --
# не инъекция). Судья окна шага ищет в логе «✅ ПРИНЯТО», а пишет его только stt_node, поэтому харнесс пишет честную
# строку приёма сам -- «✅ ПРИНЯТО (e2e_harness): <фраза>». Ход после инъекции судится как обычный, но итог шага --
# «OK recovered_stt_inject» (маркер E2E_RECOVER stt_inject), не чистый PASS: команду вёз харнесс, а не микрофон.
# Ход не состоялся -- «FAIL no_accept_after_inject»: «робот не реагирует» теперь доказано (команда у него была).
# Ход принят, но цикл не подтверждён -- честный cycle_unconfirmed; ошибка LLM/TTS -- llm_error.
# rc: 0 -- вердикт уже поставлен (шаг прошёл или FAIL записан), вызывающему судить больше нечего; 2 -- не применимо
# (пустой текст, barge_in, E2E_STT_INJECT_FALLBACK=0, инъекция в шаге уже была или пыталась); 3 -- инъекции не было
# (нет подписчика / рабочий процесс не ответил) -- вызывающий пишет свой прежний честный FAIL.
step_stt_inject() {  # $1=label $2=text
    local label="$1" text="${2:-}" new_before ij_rc
    if [ -z "$text" ]; then
        log "STEP ${label}: инъекция команды в топик не применима: текста шага нет"
        return 2
    fi
    if [ "${E2E_STT_INJECT_FALLBACK:-1}" != "1" ]; then
        log "STEP ${label}: инъекция команды в топик выключена (E2E_STT_INJECT_FALLBACK=0)"
        return 2
    fi
    if [ -n "${E2E_STEP_STT_INJECTED:-}" ] || [ -n "${E2E_STEP_STT_INJECT_TRIED:-}" ]; then
        log "STEP ${label}: инъекция в этом шаге уже была -- второго захода нет (#4951)"
        return 2
    fi
    if [ "${_barge_mode:-0}" = "1" ]; then
        log "STEP ${label}: barge_in -- инъекции команды в топик нет (#4951)"
        return 2
    fi
    E2E_STEP_STT_INJECT_TRIED=1
    new_before="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%SZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%SZ)"
    log "STEP ${label}: STT не донёс команду -- последняя попытка через топик: «${text}» в /voice/stt/utterance (#4951)"
    stt_inject_command "$text"
    ij_rc=$?
    if [ "$ij_rc" = "1" ]; then
        log "STEP ${label}: инъекции не было -- шаг судится как раньше (честный FAIL)"
        return 3
    fi
    if [ "$ij_rc" = "2" ]; then
        log "STEP ${label}: ❌ реплика ушла, но приём в лог не записан -- ход не проверяем (injection_unverified)"
        emit_step "${label} FAIL injection_unverified"
        mark_fail_kind infra
        E2E_STT_MISS_FAIL=1
        return 0
    fi
    E2E_STEP_STT_INJECTED=1
    E2E_STEP_RECOVERED="stt_inject"
    recover_mark stt_inject "$label" "text=«${text}»"
    BEFORE="$new_before"
    E2E_LAST_PLAY_SINCE="$new_before"
    STEP_BEFORE="$new_before"
    log "STEP ${label}: инъекция удалась -- сужу ход как обычный; окно шага с инъекции, итог не чистый PASS (#4951)"
    step_wait_after_play "$BEFORE" 0
    case "${E2E_WAIT_RC:-0}" in
        0) return 0 ;;   # ход состоялся -- вызывающий продолжает обычное судейство/итог
        1) log "STEP ${label}: ❌ ПРИНЯТО после инъекции есть, но цикл LLM/TTS не подтверждён за потолок -- честный FAIL"
           emit_step "${label} FAIL cycle_unconfirmed_after_accept after_recover_stt_inject"
           mark_fail_kind no_reaction
           E2E_STT_MISS_FAIL=1
           return 0 ;;
        2) log "STEP ${label}: ❌ после инъекции ход закончен без ответа: ${E2E_REPLY_REASON:--}"
           emit_step "${label} FAIL turn_${E2E_REPLY_VERDICT:--} after_recover_stt_inject (${E2E_REPLY_REASON:--})"
           mark_fail_kind llm_error
           E2E_STT_MISS_FAIL=1
           return 0 ;;
        3) log "STEP ${label}: ❌ команда доставлена в топик, робот её не принял -- «робот не реагирует» теперь доказано"
           emit_step "${label} FAIL no_accept_after_inject"
           mark_fail_kind no_reaction
           E2E_STT_MISS_FAIL=1
           return 0 ;;
        *) log "STEP ${label}: ❌ после инъекции хода нет (verdict=${E2E_REPLY_VERDICT:--}, ${E2E_REPLY_REASON:--})"
           emit_step "${label} FAIL turn_${E2E_REPLY_VERDICT:--} after_recover_stt_inject"
           mark_fail_kind no_reaction
           E2E_STT_MISS_FAIL=1
           return 0 ;;
    esac
}

# presynth_recovery_phrases ROWS — #3989: фразы восстановления голосами акта -- в кэш синтеза до первого PLAY:
# «Робот!» обязано прозвучать, пока фраза шага свежая для подхвата бэклога (BACKLOG_PICKUP_S = 20 с), а сеть
# билд-машины мигает (#3875). Не вышло -- не отказ акта: step_recover синтезирует сам.
presynth_recovery_phrases() {  # $1 = строки сценария (parse_scenario_to_tsv)
    local kind phrase voice n=0 bad=0
    for kind in $(python3 "$(_events_py)" recovery | _ev_kv kinds | tr ',' ' '); do
        phrase="$(recovery_field "$kind" phrase)"
        for voice in $(awk -F'\037' '{ print $4 }' "$1" | sort -u); do
            n=$((n + 1))
            synth_command "$phrase" "$voice" "$OUT_DIR/.presynth_rec_${kind}_$(safe_label "$voice").wav" \
                > /dev/null 2>&1 < /dev/null || bad=$((bad + 1))
        done
    done
    log "PRESYNTH: фразы восстановления (#3989): синтезов ${n}, не вышло ${bad} (не вышло -- step_recover синтезирует сам)"
}

# --- один атомарный шаг -----------------------------------------------------
# Ожидаемое поведение определяется параметром $4 (expect_kind):
#   cycle       — полный цикл STT→LLM→TTS (по дефолту)
#   wake-gated  — то же, но ADR-0029 §2.3: если WAKE_GATE_CLEARED != 1
#                 (cold-start not cleared) → SKIP без fail (см. retro
#                 t_be491fba: cold-start wake-gate flake должен быть
#                 отделён от acceptance fail). Логирует `[skip:wake-gate-cold-start]`.
#   backlog     — фраза без wake-prefix копится в SpeechAccumulator
#
# run_step намеренно принимает уже-classified expect_kind (callers
# используют classify_step_expect для дефолта и override).
run_step() {  # $1=text $2=voice $3=step_label $4=expect_kind(cycle|wake-gated|backlog)
    local text="$1" voice="$2" label="$3" expect="${4:-cycle}"
    # BUG-B (t_f0612a43): если label содержит кириллицу/спецсимволы — slugify
    # для имени wav файла. Исходный label сохраняется для логов.
    local safe
    safe="$(safe_label "$label")"
    log "=== STEP ${label} (safe=${safe}): voice=${voice} text=\"${text}\" ==="

    # 0. ADR-0029 §2.3: wake-gated SKIP (retro t_be491fba). Если
    #    expect=wake-gated И preflight показал cold-start NOT cleared —
    #    шаг пропускается (SKIP), не FAIL. Это by design поведение
    #    backlog-аккумулятора: «Робот, ...» без wake → STT получает
    #    «...» (без «Робот»), dialog_node копит в [backlog] вместо
    #    вызова LLM. Acceptance fail (missing stop_music) — это
    #    симптом cold-start flake, а не acceptance flake.
    if [ "$expect" = "wake-gated" ] && [ "${WAKE_GATE_CLEARED:-0}" != "1" ]; then
        # ПЕРЕПРОБА перед пропуском.
        #
        # bug(22.09.2026, поймано на живом прогоне 35664554084 до того, как
        # испортило марафон). Preflight зовёт wake_gate_cleared_since
        # "$E2E_RUN_BEFORE", а это `docker logs --since <старт прогона>`:
        # в момент старта окно ПУСТО по определению, поэтому ответ всегда
        # «cold-start NOT cleared». Пока preflight был мёртвым кодом, это
        # никого не трогало. Как только он заработал, гард начал резать всё:
        # в night-marathon 101 шаг из 125 не имеет явного expect и начинается
        # с «Робот», а classify_step_expect авто-повышает такие шаги до
        # wake-gated. То есть прогон отдал бы 101 SKIP и выглядел «не
        # красным», не проверив ничего. Это хуже любого FAIL.
        #
        # Семантика гарда — «робот ещё не проснулся», а не «прогон только
        # начался». К моменту, когда до wake-gated шага дошла очередь,
        # предыдущие шаги акта уже отдали свои «✅ ПРИНЯТО (respeaker): Робот,
        # ...», и окно с E2E_RUN_BEFORE больше не пусто. Поэтому спрашиваем
        # ЗАНОВО, здесь и сейчас, и пропускаем шаг только если гейт всё ещё
        # не пройден.
        if wake_gate_cleared_since "$E2E_RUN_BEFORE"; then
            WAKE_GATE_CLEARED=1
            WAKE_GATE_PREFLIGHT_REASON="cold-start cleared (перепроба на шаге ${label})"
            log "STEP ${label}: wake-gate прогрелся к этому моменту (перепроба) — шаг выполняется, не пропускается"
        elif [ "${WAKE_GATE_PROBE_SPENT:-0}" != "1" ]; then
            # Каскад-гард. Если первый же wake-gated шаг акта пропустить,
            # акцепта не появится никогда, следующая перепроба снова будет
            # пустой — и весь акт уйдёт в SKIP, ничего не проверив.
            # Разрываем это тем же доводом, что уже записан в single-text
            # ветке preflight'а: одиночный wake-шаг НЕ требует гейта, он и
            # ЕСТЬ cold-start проба. Поэтому ПЕРВЫЙ wake-gated шаг прогона
            # всегда играем, а гейт применяем к следующим — когда у нас уже
            # есть настоящий ответ, прогрелся робот или нет.
            WAKE_GATE_PROBE_SPENT=1
            log "STEP ${label}: wake-gate ещё не пройден, но это ПЕРВЫЙ wake-gated шаг прогона — играем его как cold-start пробу (пропускать нечего: без акцепта гейт не пройдёт никогда)"
        else
            log "STEP ${label}: SKIP [skip:wake-gate-cold-start] — ${WAKE_GATE_PREFLIGHT_REASON:-cold-start not cleared} (перепроба подтвердила, cold-start проба уже израсходована)"
            emit_step "${label} SKIP wake-gate-cold-start"
            # Не помечаем fail_kind — это не fail. Возвращаем специальный
            # код 3, который callers (scenario loop) интерпретируют как
            # «пропущен по systemic, не считать в aggregate FAIL».
            return 3
        fi
    fi

    # 1. Синтез команды
    ensure_outdir
    if [ ! -f "$OUT_DIR/cmd_${safe}.wav" ]; then
        # Файл мог пропасть вместе с OUT_DIR (внешний cleanup на 249) —
        # пере-синтезируем, а не падаем с paplay open(): No such file.
        log "STEP ${label}: cmd_${safe}.wav отсутствует — повторный синтез (cleanup-resilience)"
    fi
    synth_command "$text" "$voice" "$OUT_DIR/cmd_${safe}.wav" > "$OUT_DIR/synth_${safe}.log" 2>&1
    local _synth_rc=$?
    synth_surface_log "$label" "$OUT_DIR/synth_${safe}.log"
    if [ "$_synth_rc" != "0" ]; then
        log "STEP ${label}: FAIL — синтез ${E2E_TTS_PROVIDER_RESOLVED:-$E2E_TTS_PROVIDER} упал ($(tail -1 "$OUT_DIR/synth_${safe}.log"))"
        emit_step "${label} FAIL synth"
        mark_fail_kind synth
        return 1
    fi
    ensure_outdir
    eq_command_wav "$OUT_DIR/cmd_${safe}.wav" "$OUT_DIR/cmd_${safe}_eq.wav" "$voice"

    # 1b. Реплика влезает в окно VAD робота? (#4077 П2: тот же check_eq_vad_budget,
    # что и presynth_scenario; порог E2E_VAD_MAX_DURATION-E2E_VAD_OVERHEAD=12.5 с).
    # bug(run 35658231116): длинная реплика → audio_node до STT → ложный backlog_miss.
    if ! check_eq_vad_budget "$label" "$OUT_DIR/cmd_${safe}_eq.wav" "STEP" "$voice"; then
        emit_step "${label} FAIL scenario_too_long (${E2E_EQ_DUR}s > ${E2E_VAD_BUDGET}s)"
        mark_fail_kind infra
        return 1
    fi

    # 2. Ждём тишины: робот не должен говорить перед командой (greeting/
    #    приветствие идёт через 12s после старта и может перебить команду).
    #    Ждём пока в логах нет свежих TTS-событий последние E2E_SILENCE_WAIT сек.
    # issue #3857: v2 -- ждём СОБЫТИЙ (SpeechEvent без пары finished/cancelled), а не 20+15 с по grep
    # строк синтеза; barge_in шага -- НЕ ждём тишины, а ждём якорь перебивания и играем поверх речи.
    E2E_STEP_SILENCE_SEC=0
    local _barge_mode=0 _barge_spec="${E2E_STEP_BARGE_IN:-}" _quiet_done=0 _barge_rc=0
    if [ -n "$_barge_spec" ]; then
        _barge_mode=1; _quiet_done=1
        if [ -n "${E2E_PENDING_ANCHOR_SINCE:-}" ] && [ "${E2E_PENDING_ANCHOR_SPEC:-}" = "$_barge_spec" ]; then
            :   # предыдущий шаг уже дождался этого якоря (E2E_ANCHOR_*)
        elif [ -n "${E2E_LAST_PLAY_SINCE:-}" ]; then
            wait_barge_anchor "$E2E_LAST_PLAY_SINCE" "$_barge_spec"; _barge_rc=$?
        else
            _barge_rc=1
        fi
        E2E_PENDING_ANCHOR_SINCE=""; E2E_PENDING_ANCHOR_SPEC=""
        if [ "$_barge_rc" = "2" ]; then
            log "STEP ${label}: ❌ ${E2E_ANCHOR_ERROR:-barge_in не разобран} -- это дефект СЦЕНАРИЯ"
            emit_step "${label} FAIL barge_in_invalid"
            mark_fail_kind infra
            return 1
        elif [ "$_barge_rc" != "0" ]; then
            log "STEP ${label}: ⏭ SKIP -- якорь перебивания ${_barge_spec} не наступил (за ${E2E_REACTION_WINDOW}s нет события в логе предыдущей фразы): перебивать было нечего, шаг НЕ засчитан как PASS"
            emit_step "${label} SKIP barge_in_anchor_missing"
            return 4
        fi
    elif [ "${E2E_EVENT_WAITS:-1}" != "0" ]; then
        _quiet_done=1
        if wait_robot_quiet; then
            log "STEP ${label}: робот молчит -- команду можно играть (silence_after=${E2E_STEP_SILENCE_SEC}s)"
        else
            log "STEP ${label}: ⚠️ робот не замолчал за ${E2E_STEP_SILENCE_SEC}s (потолок E2E_SILENCE_WAIT_MAX) -- играю команду поверх. Если шаг упадёт, смотри сюда: возможен SpeechEvent started без finished на роботе, а не регресс в обработке команды."
            printf 'STEP %s: silence wait exceeded %ss\n' "$label" "$E2E_STEP_SILENCE_SEC" \
                >> "$OUT_DIR/silence_wait_exceeded.log" 2>/dev/null || true
        fi
    fi
    if [ "$_quiet_done" != "1" ]; then
    E2E_SILENCE_WAIT="${E2E_SILENCE_WAIT:-15}"
    # Абсолютный предел ожидания. Окно тишины СБРАСЫВАЕТСЯ каждый раз, когда
    # робот заговорил, поэтому без такого предела цикл не завершается никогда:
    # зависший greeting/announce-луп, либо `docker logs --since 20s`, который
    # из-за гранулярности и расхождения часов продолжает отдавать те же старые
    # строки, — и шаг висит до внешнего таймаута job'а (45 мин). На выходе
    # «cancelled» без единого маркера шага, что для разбора хуже любого FAIL.
    E2E_SILENCE_WAIT_MAX="${E2E_SILENCE_WAIT_MAX:-$((E2E_SILENCE_WAIT * 6))}"
    local quiet_start quiet_end loop_start
    quiet_start="$(date -u +%s)"
    loop_start="$quiet_start"
    while true; do
        quiet_end="$(date -u +%s)"
        if [ $((quiet_end - quiet_start)) -ge "$E2E_SILENCE_WAIT" ]; then
            break
        fi
        if [ $((quiet_end - loop_start)) -ge "$E2E_SILENCE_WAIT_MAX" ]; then
            log "STEP ${label}: ⚠️ робот не замолчал за ${E2E_SILENCE_WAIT_MAX}s — играю команду поверх. Если шаг упадёт, смотри сюда: возможен зависший TTS-луп на роботе, а не регресс в обработке команды."
            printf 'STEP %s: silence wait exceeded %ss\n' "$label" "$E2E_SILENCE_WAIT_MAX" \
                >> "$OUT_DIR/silence_wait_exceeded.log" 2>/dev/null || true
            break
        fi
        local tts_recent
        tts_recent="$(${ROBOT_SSH} "docker logs voice-assistant --since 20s 2>&1 | grep -cE 'Синтез через|TTS finished|Воспроизведение' 2>/dev/null | tail -1" 2>/dev/null || echo 0)"
        tts_recent="$(printf '%s' "$tts_recent" | grep -oE '[0-9]+' | tail -1)"
        if [ "$tts_recent" = "0" ] || [ -z "$tts_recent" ]; then
            : # тихо — копим окно тишины
        else
            quiet_start="$(date -u +%s)"  # робот говорит — сбрасываем окно
        fi
        sleep 5
    done
    E2E_STEP_SILENCE_SEC=$(( $(date -u +%s) - loop_start ))
    log "STEP ${label}: робот молчит ${E2E_SILENCE_WAIT}s — команду можно играть (silence_after=${E2E_STEP_SILENCE_SEC}s)"
    fi

    # 3a. Backlog-аккумулятор (ds01/ds02 voice_core_suite_v1.json): фраза
    #     БЕЗ wake-слова копится в SpeechAccumulator, полного TTS-цикла НЕ
    #     будет (wake-gate молча аккумулирует). check_cycle тут неприменим —
    #     ждём маркер 🗒️ [backlog] accumulated (no_wake_word), а не реакцию.
    if [ "$expect" = "backlog" ]; then
        local battempt
        for battempt in $(seq 1 "$E2E_MAX_ATTEMPTS"); do
            BEFORE="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%SZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%SZ)"
            log "STEP ${label}: PLAY backlog attempt ${battempt}/${E2E_MAX_ATTEMPTS}"
            play_eq_wav "$OUT_DIR/cmd_${safe}_eq.wav" || { step_stand_play_failed "$label"; return 1; }
            # issue #3857: опрос маркера каждые 2 с до потолка, а не слепой sleep 40 с.
            local _bt0 _bfound=1
            _bt0="$(date +%s)"
            if [ "${E2E_EVENT_WAITS:-1}" = "0" ]; then
                sleep "$E2E_REACTION_WINDOW"
                check_backlog_accumulated "$BEFORE"; _bfound=$?
            else
                while :; do
                    check_backlog_accumulated "$BEFORE" && { _bfound=0; break; }
                    [ $(( $(date +%s) - _bt0 )) -ge "$E2E_REACTION_WINDOW" ] && break
                    sleep "${E2E_EVENT_POLL:-2}"
                done
                log "STEP ${label}: backlog reply_after=$(( $(date +%s) - _bt0 ))s"
            fi
            if [ "$_bfound" = "0" ]; then
                log "STEP ${label}: ✅ backlog accumulated (no_wake_word)"
                emit_step "${label} OK backlog"
                return 0
            fi
            log "STEP ${label}: backlog-маркер не найден (attempt ${battempt}) — повтор"
            sleep "$E2E_RETRY_PAUSE"
        done
        # Прежде чем обвинить бэклог — проверяем, доехал ли звук до STT вообще.
        # run 35658231116: n303/n304 отчитались backlog_miss, а в логах робота
        # лежало `Речь отклонена: 17.37с (max=15.0)` — audio_node выбросил
        # фразу по длине, dialog_node её не видел. BEFORE здесь — окно
        # последней попытки, ровно то, что нас интересует.
        log "STEP ${label}: ❌ backlog accumulation не подтверждён после ${E2E_MAX_ATTEMPTS} попыток"
        emit_step_fail_or_vad "$label" "$BEFORE" "FAIL backlog_miss" feature
        return 1
    fi

    # 3. Retry-цикл акцепта
    #
    # issue #2933 (run 35941885025, n704 ×3): робот трижды отработал ПОЛНЫЙ
    # цикл (ПРИНЯТО → LLM → TTS) в своих логах, а харнесс трижды написал
    # «нет акцепта» и переиграл реплику — робот получил три дубля одной
    # команды. Причина — check_cycle() не различал «ПРИНЯТО ЕСТЬ, но цикл
    # ещё не закрылся в окне проверки (ретрай гарда — 2×process_input/TTS —
    # не всегда укладывается в E2E_REACTION_WINDOW), либо логи с робота не
    # прочитались по SSH» и «робот реально не услышал» (rc=1). Теперь
    # check_cycle возвращает отдельный rc=3 для первого случая, и здесь мы
    # НЕ переигрываем paplay, пока не убедимся, что акцепта правда не было —
    # только продолжаем ждать/перечитывать логи ТОГО ЖЕ окна.
    local attempt reaction rc accepted_before=""
    E2E_PLAY_FAILED=0   # #4608: провал воспроизведения -- отдельный вердикт шага stand_play_failed
    : "${E2E_STEP_WAKE_ATTEMPT:=1}"   # wake_attempt шага (06.11); сброс -- на старте шага в scenario-цикле
    # Потолок попыток -- одна константа e2e_events (не копия числа в bash): вейк -- WAKE_MAX_ATTEMPTS,
    # флак STT -- STT_GARBAGE_MAX_ATTEMPTS (поле max ответа stt-retry на заведомый мусор).
    [ -n "${E2E_WAKE_MAX_ATTEMPTS:-}" ] || E2E_WAKE_MAX_ATTEMPTS="$(python3 "$(_events_py)" wake-retry --verdict "" | _ev_kv max)"
    [ -n "${E2E_STT_MAX_ATTEMPTS:-}" ] || E2E_STT_MAX_ATTEMPTS="$(python3 "$(_events_py)" stt-retry --text "говори" --heard "колории" --attempt 1 --missing "говори" --allowed 1 | _ev_kv max)"
    reaction=0
    for attempt in $(seq 1 "$E2E_MAX_ATTEMPTS"); do
        # silent_ok -- ход завершён без речи (rc=0 ниже, но робот не ответил). Флаг
        # per-attempt: без сброса здесь протечёт на следующую попытку и спрячет
        # настоящий ответ. Счётчик подтверждённых циклов такие шаги не считает.
        _silent_ok=0
        if [ -n "$accepted_before" ]; then
            # ПРИНЯТО уже зафиксировано на предыдущей проверке этого шага —
            # НЕ переигрываем команду повторно (issue #2933: дубли на
            # роботе), просто ждём/перечитываем логи того же окна.
            BEFORE="$accepted_before"
            log "STEP ${label}: attempt ${attempt}/${E2E_MAX_ATTEMPTS} — ПРИНЯТО уже было, PLAY пропущен, жду завершения цикла (issue #2933)"
        else
            if [ "$_barge_mode" = "1" ] && [ "$attempt" = "1" ]; then
                local _barge_after
                _barge_after="$(barge_hold "$_barge_spec")"
                log "STEP ${label}: barge_in after_started=${_barge_after}s (speech_id=${E2E_ANCHOR_ID:--}, якорь $(_barge_field "$_barge_spec" after)#$(_barge_field "$_barge_spec" n), delay_sec=$(_barge_field "$_barge_spec" delay_sec))"
            fi
            BEFORE="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%SZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%SZ)"
            E2E_LAST_PLAY_SINCE="$BEFORE"
            log "STEP ${label}: PLAY attempt ${attempt}/${E2E_MAX_ATTEMPTS}"
            # cleanup-resilience (ретро 11.08 t_26a6d362): если eq-файл пропал
            # (OUT_DIR удалён внешним cleanup на 249) — пере-синтезируем и EQ,
            # а не получаем ложный FAIL от paplay open(): No such file.
            if [ ! -f "$OUT_DIR/cmd_${safe}_eq.wav" ]; then
                log "STEP ${label}: cmd_${safe}_eq.wav отсутствует перед play — пере-синтез (cleanup-resilience)"
                ensure_outdir
                synth_command "$text" "$voice" "$OUT_DIR/cmd_${safe}.wav" > "$OUT_DIR/synth_${safe}.log" 2>&1 \
                    || { synth_surface_log "$label" "$OUT_DIR/synth_${safe}.log"; log "STEP ${label}: FAIL — повторный синтез ${E2E_TTS_PROVIDER_RESOLVED:-$E2E_TTS_PROVIDER} упал ($(tail -1 "$OUT_DIR/synth_${safe}.log"))"; emit_step "${label} FAIL synth"; mark_fail_kind synth; return 1; }
                ensure_outdir
                eq_command_wav "$OUT_DIR/cmd_${safe}.wav" "$OUT_DIR/cmd_${safe}_eq.wav" "$voice"
            fi
            play_eq_wav "$OUT_DIR/cmd_${safe}_eq.wav" || { step_stand_play_failed "$label"; return 1; }
        fi
        step_wait_after_play "$BEFORE" "$_barge_mode"
        # #3989: до хода не дошло (вейк потерян / тишина) -- одно восстановление шага, если оно ему разрешено.
        [ "${E2E_WAIT_RC:-0}" = "4" ] && step_recover "$label" "$text" "$voice" "$safe"
        # Решение Шифу 06.11: вейк так и не пробился -- фраза шага звучит ещё раз, всего до E2E_WAKE_MAX_ATTEMPTS попыток.
        [ "${E2E_WAIT_RC:-0}" = "4" ] && [ "${E2E_REPLY_VERDICT:-}" = "no_wake" ] && step_wake_replay "$label" "$safe"
        # #4694 (17.11): silenced, но ПРИНЯТО -- мусор STT, а не команда («говори» -> «колории»). Повтор фразы
        # до STT_GARBAGE_MAX_ATTEMPTS, не FAIL с первой попытки. Команда узнана -- повтора нет, FAIL как раньше.
        [ "${E2E_WAIT_RC:-0}" = "4" ] && [ "${E2E_REPLY_VERDICT:-}" = "silenced" ] && step_stt_garbage_retry "$label" "$safe"
        # #4196: ход был, но STT исказил ключевое слово фразы шага (поле stt_keys) -- шаг с stt_replay играет фразу ещё раз.
        # #4741/#4738 + 17.11: rc=0/1, гипотеза не пустая, но не та фраза -- повтор до потолка; исчерпание -- FAIL.
        case "${E2E_WAIT_RC:-0}" in
            0|1) step_stt_replay "$label" "$safe" ;;
        esac
        # #4955 (n812/n903): повтор stt_replay сам потерял вейк (E2E_WAIT_RC=4, no_wake) -- первой попытке на этот
        # исход давались step_recover и step_wake_replay, повтору нет, и case 4) писал жёсткий FAIL
        # turn_no_wake after_recover_stt_replay. Тот же шанс, только когда повтор реально был
        # (E2E_STEP_STT_REPLAYED=1): step_recover сам скажет «восстановление уже было» (фразу «Робот!» второй раз
        # не играет -- это нормально), step_wake_replay играет фразу шага ещё раз. Первую попытку, silenced,
        # barge_in и ветку #4196 не трогаем. После блока вердикт-case судит по новому E2E_WAIT_RC: успех --
        # «OK recovered_wake_replay», не чистый PASS; вейк так и не пробился -- честный FAIL как раньше.
        if [ "${E2E_WAIT_RC:-0}" = "4" ] && [ "${E2E_REPLY_VERDICT:-}" = "no_wake" ] \
            && [ "${E2E_STEP_STT_REPLAYED:-}" = "1" ]; then
            step_recover "$label" "$text" "$voice" "$safe"
            [ "${E2E_WAIT_RC:-0}" = "4" ] && [ "${E2E_REPLY_VERDICT:-}" = "no_wake" ] \
                && step_wake_replay "$label" "$safe"
        fi
        # #4951: повтор stt_replay сам мог кончиться тишиной с мусором в ПРИНЯТО -- этот класс судит мусорный
        # цикл (его потолок ведёт к инъекции). Гейт while внутри: не silenced -- no-op.
        [ "${E2E_WAIT_RC:-0}" = "4" ] && [ "${E2E_REPLY_VERDICT:-}" = "silenced" ] && step_stt_garbage_retry "$label" "$safe"
        if [ "${E2E_STT_MISS_FAIL:-0}" = "1" ]; then
            # #4196 + инъекция после stt_replay: топик не подхватил фразу -- вердикт ещё не записан
            # (step_stt_inject вернул 2/3). Прежний честный FAIL шага несёт метку inject_failed (#4978).
            if [ "${E2E_STT_REPLAY_INJECT_FAILED:-0}" = "1" ]; then
                log "STEP ${label}: ❌ повтор stt_replay снова исказил фразу, инъекция не легла -- честный FAIL"
                emit_step "${label} FAIL stt_replay_distorted after_recover_stt_replay inject_failed"
                mark_fail_kind no_reaction
            fi
            return 1
        fi
        # #4608: повтор/восстановление не удалось сыграть -- это сбой стенда, а не вердикт робота по шагу.
        [ "${E2E_PLAY_FAILED:-0}" = "1" ] && { step_stand_play_failed "$label"; return 1; }

        if [ "$E2E_WAIT_MODE" = "event" ]; then
            # #3954: v2 -- ОДИН судья, e2e_events.py (ПРИНЯТО + `📊 [turn]` + SpeechEvent). check_cycle с его
            # «TTS finished» -- наследие v1: в v2-ходе без речи такой строки нет, и он гонял ещё 2 попытки по 40 с.
            case "${E2E_WAIT_RC:-0}" in
                0) rc=0 ;;
                1) rc=3 ;;   # ПРИНЯТО есть, ход не кончился за потолок: ждём то же окно, PLAY не повторяем (#2933)
                3) rc=1 ;;   # ПРИНЯТО нет за E2E_ACCEPT_WINDOW: переигрываем сразу
                4)  # #3989: no_wake/silenced, а восстановления нет (нельзя, уже было или не сработало)
                    log "STEP ${label}: reply_after=${E2E_REPLY_AFTER:-?}s (wait=event, verdict=${E2E_REPLY_VERDICT})"
                    _no_wake_inject=""
                    if [ "$E2E_REPLY_VERDICT" = "no_wake" ]; then
                        # #4951 (марафон 20.11, акт 2 n210, run 44789967142): вейк так и не пробился
                        # (wake_replay вернул 0, попытки кончились) -- звуковых повторов больше нет, но
                        # оригинальная фраза шага в топик ещё не уходила. Последний шанс -- один вызов
                        # step_stt_inject. Сам решает, применима ли инъекция (флаг fallback выключен,
                        # E2E_STEP_STT_INJECTED / уже пытались, пустой текст, barge_in): нет -- rc 2/3,
                        # и ниже прежний честный FAIL turn_no_wake с маркером inject_failed. Ход после
                        # инъекции есть (rc 0, FAIL не записан) -- не чистый PASS:
                        # «OK recovered_stt_inject», как у веток stt_miss / stt_garbage.
                        # silenced сюда не входит: инъекция в тишину бессмысленна (#3989), её detail без маркера.
                        _no_wake_inject=" inject_failed"
                        if step_stt_inject "$label" "${text:-}"; then
                            if [ "${E2E_STT_MISS_FAIL:-0}" != "1" ]; then
                                log "STEP ${label}: ход после инъекции есть -- итог recovered_stt_inject, не PASS"
                                _nw_wake="wake_attempt=${E2E_STEP_WAKE_ATTEMPT:-1}/${E2E_WAKE_MAX_ATTEMPTS}"
                                _nw_stt="stt_attempt=${E2E_STEP_STT_ATTEMPT:-1}/${E2E_STT_MAX_ATTEMPTS}"
                                _nw_ok="OK recovered_stt_inject after_recover_wake_replay"
                                _nw_ok="${_nw_ok} ${_nw_wake} ${_nw_stt} (no_wake)"
                                emit_step "${label} ${_nw_ok}"
                                return 0
                            fi
                            return 1
                        fi
                        log "STEP ${label}: ❌ фраза без вейка ушла в бэклог (STT потерял «Робот») -- повторов нет"
                    else
                        log "STEP ${label}: ❌ ход проглотила тишина (stage=silenced) -- повторов нет"
                    fi
                    _nw_detail="turn_${E2E_REPLY_VERDICT}"
                    _nw_detail="${_nw_detail}${E2E_STEP_RECOVERED:+ after_recover_${E2E_STEP_RECOVERED}}"
                    _nw_wake_part=""
                    if [ -n "${E2E_STEP_WAKE_ATTEMPT:-}" ]; then
                        _nw_wake_part=" wake_attempt=${E2E_STEP_WAKE_ATTEMPT}/${E2E_WAKE_MAX_ATTEMPTS}"
                    fi
                    _nw_detail="${_nw_detail}${_nw_wake_part}"
                    _nw_stt_part=""
                    if [ -n "${E2E_STEP_STT_ATTEMPT:-}" ]; then
                        _nw_stt_part=" stt_attempt=${E2E_STEP_STT_ATTEMPT}/${E2E_STT_MAX_ATTEMPTS}"
                    fi
                    _nw_detail="${_nw_detail}${_nw_stt_part}"
                    _nw_detail="${_nw_detail}${_no_wake_inject} (${E2E_REPLY_REASON:--})"
                    emit_step "${label} FAIL ${_nw_detail}"
                    mark_fail_kind no_reaction
                    return 1 ;;
                *)
                    log "STEP ${label}: reply_after=${E2E_REPLY_AFTER:-?}s (wait=event, verdict=${E2E_REPLY_VERDICT})"
                    if [ "$E2E_REPLY_VERDICT" = "perform_ceiling" ]; then
                        log "STEP ${label}: ❌ выступление не кончилось за потолок (${E2E_REPLY_REASON:--}) -- повтора нет: он заказал бы второе (#3971 R4)"
                    else
                        log "STEP ${label}: ❌ ход закончен без ответа: ${E2E_REPLY_REASON:--} -- ПРИНЯТО было, повторов нет"
                    fi
                    emit_step "${label} FAIL turn_${E2E_REPLY_VERDICT} (${E2E_REPLY_REASON:--})"
                    if [ "$E2E_REPLY_VERDICT" = "failed" ]; then mark_fail_kind llm_error; else mark_fail_kind no_reaction; fi
                    return 1 ;;
            esac
        elif [ "$E2E_WAIT_MODE" = "anchor" ]; then
            # Следующий шаг перебивает: конца ответа не ждём (и не ждём TTS finished, его не будет).
            # Якорь невозможен без принятой фразы (e2e_events.anchor считает события ПОСЛЕ ПРИНЯТО).
            log "STEP ${label}: ответ начался -- якорь перебивания следующего шага наступил, конца ответа не ждём (barge_in)"
            rc=0
        else
            check_cycle "$BEFORE"
            rc=$?
            if [ "$rc" != "0" ] && [ "$rc" != "2" ] && [ "${E2E_STEP_SILENT_OK:-0}" = "1" ] && [ "${E2E_REPLY_NO_SPEECH:-0}" = "1" ]; then
                log "STEP ${label}: ход завершён без речи (📊 [turn] stage=done, SpeechEvent нет) -- шаг помечен silent_ok"
                rc=0
                # Речи не было: rc=0 здесь -- не ответ робота, счётчик подтверждённых
                # циклов его не считает (иначе GATE-1 перекрасит молчание в feature).
                _silent_ok=1
            fi
        fi
        log "STEP ${label}: reply_after=${E2E_REPLY_AFTER:-?}s, silence_after=${E2E_STEP_SILENCE_SEC:-0}s (wait=${E2E_WAIT_MODE})"
        if [ "$rc" = "0" ]; then
            log "STEP ${label}: ✅ ПОЛНЫЙ ЦИКЛ (акцепт + LLM + TTS)"
            reaction=1
            # rc=0 -- шаг, где робот реально ответил: полный цикл (оба судьи сходятся
            # здесь) либо якорь barge_in (он невозможен без ПРИНЯТО, реакция была).
            # silent_ok сюда тоже приходит с rc=0, но речи там не было -- такие шаги
            # не считаем, иначе ноль настоящих ответов GATE-1 перекрасит в feature
            # (run 44963710006). `${...:-0}` -- чтобы set -u не рвался, когда run_step
            # зовут отдельно от главного скрипта (юнит-тесты харнесса).
            if [ "${_silent_ok:-0}" != "1" ]; then
                E2E_CONFIRMED_CYCLES=$((${E2E_CONFIRMED_CYCLES:-0} + 1))
            fi
            break
        elif [ "$rc" = "2" ]; then
            log "STEP ${label}: ❌ LLM/TTS ERROR — тест красный, не чиним"
            emit_step "${label} FAIL llm_error (см. $OUT_DIR/llm_error.txt)"
            mark_fail_kind llm_error
            return 2
        elif [ "$rc" = "3" ]; then
            accepted_before="$BEFORE"
            log "STEP ${label}: ПРИНЯТО есть, цикл ещё не подтверждён (логи недоступны или ретрай гарда не уложился в окно) — жду (attempt ${attempt}), НЕ переигрываю"
        else
            log "STEP ${label}: нет акцепта (attempt ${attempt}) — повтор"
        fi
        sleep "$E2E_RETRY_PAUSE"
    done

    if [ "$reaction" != "1" ]; then
        if [ -n "$accepted_before" ]; then
            # issue #2933: ПРИНЯТО было — это НЕ no_accept. Честный FAIL
            # называет настоящую причину: цикл LLM/TTS не подтверждён в
            # логах за отведённое число попыток, а не «робот не услышал».
            log "STEP ${label}: ❌ ПРИНЯТО было, но цикл LLM/TTS не подтверждён в логах после ${E2E_MAX_ATTEMPTS} попыток (issue #2933)"
            emit_step "${label} FAIL cycle_unconfirmed_after_accept"
            mark_fail_kind no_reaction
            return 1
        fi
        # #4951 (решение Шифу 19.11): команду не приняли ни в одной попытке -- последняя попытка не звуком,
        # а топиком: оригинальная фраза шага в /voice/stt/utterance. Инъекция состоялась и ход после неё есть --
        # шаг проходит как обычный, но с маркером recovered_stt_inject (не чистый PASS: команду вёз харнесс).
        # step_stt_inject вернул 0 -- вердикт после инъекции уже поставлен (FAIL с E2E_STT_MISS_FAIL или ход OK).
        step_stt_inject "$label" "${text:-}"
        if [ "$?" = "0" ]; then
            [ "${E2E_STT_MISS_FAIL:-0}" = "1" ] && return 1
            log "STEP ${label}: ход после инъекции состоялся -- шаг судится по обычным правилам, итог recovered_stt_inject, не чистый PASS"
            return 0
        fi
        # Та же развилка, что и в backlog-ветке: «робот не ответил» и «робот
        # не услышал, потому что audio_node отбросил звук до STT» — разные
        # диагнозы, и второй не имеет права выглядеть как первый.
        log "STEP ${label}: ❌ NO_ACCEPT после ${E2E_MAX_ATTEMPTS} попыток"
        emit_step_fail_or_vad "$label" "$BEFORE" "FAIL no_accept" no_reaction
        return 1
    fi

    # 3. Проверка паттернов (если заданы для шага) — считываются из scenario
    return 0
}

# --- артефакты e2e (issue #1396) -------------------------------------------
# В дополнение к verdict.txt харнесс теперь пишет:
#   transcript.json   — что РЕАЛЬНО распознал STT (text + duration_ms + lang)
#   audio_metrics.json — RMS/peak/silence_ratio по recording.wav
#   baseline_diff.json — diff с golden (если задан) или synthetic baseline
#   acceptance.json   — результат проверки acceptance-блока сценария
# Все файлы кладутся в OUT_DIR (рядом с verdict.txt); workflow upload'ит их
# отдельными actions/upload-artifact шагами.
parse_transcript() {  # $1=label $2=before_rfc3339
    local label="$1" before="$2"
    local logs
    logs="$(${ROBOT_SSH} "docker logs voice-assistant --since '${before}' 2>&1" 2>/dev/null || echo '')"
    local text duration_s expected
    expected="$3"
    # «✅ ПРИНЯТО (<source>): <текст>» — основной маркер распознанной фразы.
    # stt_node.py:923: self.get_logger().info(f"✅ ПРИНЯТО ({source}): {text}")
    #
    # bug(run 35658231116, 22.09.2026): паттерн был '✅ ПРИНЯТО:' — без тега
    # источника, который появился в 6e016325f (#2011). Совпадений ноль, поэтому
    # "recognized" в transcript.json всегда пустой, а в лог каждого шага шло
    # «TRANSCRIPT[...]: STT не вернул фразу (нет '✅ ПРИНЯТО')» — даже там, где
    # сам харнесс строкой выше отчитался «✅ ПОЛНЫЙ ЦИКЛ (акцепт + LLM + TTS)».
    # Два взаимно противоречащих утверждения в одном логе; check_cycle грепает
    # просто "ПРИНЯТО" (без двоеточия) и потому работал.
    # Тег делаем опциональным — старые логи роботов до #2011 тоже читаются.
    text="$(printf '%s' "$logs" | grep -oE '✅ ПРИНЯТО( \([^)]*\))?:[[:space:]]*[^[:space:]].*' | head -1 | sed -E 's/^✅ ПРИНЯТО( \([^)]*\))?:[[:space:]]*//' | tr -d '\r')"
    # Длительность STT-сегмента: «Получена фраза: X.XXс» (stt_node.py:456)
    local phrase_line
    phrase_line="$(printf '%s' "$logs" | grep 'Получена фраза' | tail -1 || true)"
    duration_s="$(printf '%s' "$phrase_line" | grep -oE '[0-9]+\.[0-9]+с' | head -1 | tr -d 'с' || true)"
    # Latency STT: «Получена фраза» (wake) → «✅ ПРИНЯТО» (accept)
    local stt_latency_ms
    if [ -n "$duration_s" ] && [ -n "$expected" ]; then
        stt_latency_ms="null"
    else
        stt_latency_ms="null"
    fi
    # lang: ищем строку с явным указанием языка; если не нашли — ru-RU default
    local lang
    lang="$(printf '%s' "$logs" | grep -oE 'language=ru-RU|язык: [a-zA-Z-]+|lang=ru-RU' | head -1 | tr -d '\n' || true)"
    if [ -z "$lang" ]; then lang="ru-RU"; fi
    # JSON собирает python, а не heredoc. В heredoc `"expected": ${expected}`
    # подставлялся БЕЗ кавычек, и живой артефакт выглядел так:
    #     "expected": Робот, стоп музыку,
    # то есть transcript.json был невалидным JSON на каждом прогоне с текстом.
    # Его читает e2e_baseline_diff.py:203 под `except: pass` — поэтому
    # keyword_match_pct молча не считался никогда. Распознанная фраза приходит
    # из логов робота и тоже может содержать кавычки, так что эскейпить надо и
    # её: единственный надёжный способ — отдать сериализацию json.dumps.
    python3 - "$OUT_DIR/transcript.json" "${label:-single}" "${expected:-}" \
             "${text:-}" "${lang:-ru-RU}" "${duration_s:-}" "$phrase_line" <<'PY'
import sys, json
out, label, expected, text, lang, duration_s, phrase_line = sys.argv[1:8]

def num_or_none(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None

payload = {
    "label": label,
    "expected": expected or None,
    "recognized": text,
    "lang": lang or "ru-RU",
    "duration_s": num_or_none(duration_s),
    "stt_latency_ms": None,
    "raw_phrase_line": phrase_line[:200],
}
with open(out, "w", encoding="utf-8") as fh:
    json.dump(payload, fh, ensure_ascii=False, indent=2)
    fh.write("\n")
PY
    if [ -n "$text" ]; then
        log "TRANSCRIPT[${label}]: ожидалось «${expected:-?}», распознано «${text}»"
    else
        log "TRANSCRIPT[${label}]: STT не вернул фразу (нет '✅ ПРИНЯТО')"
    fi
}

# Пишет audio_metrics.json (RMS/peak/silence) и baseline_diff.json.
# Использует stdlib python3 (soundfile на билд-машине 249 не обязателен) +
# ffmpeg ebur128 если ffmpeg есть (для LUFS-метрик).
write_artifacts_audio() {
    local voice_text="${1:-}"
    local wav="$OUT_DIR/recording.wav"
    if [ -f "$wav" ]; then
        # bug(run 35658231116): путь был repo-relative (.github/workflows/...),
        # а харнесс на 249 живёт одиночным файлом в /tmp с CWD=$HOME ros2 —
        # python3 не находил скрипт НИ РАЗУ, и audio_metrics.json всегда был
        # 36-байтной заглушкой {"error":"audio_metrics.py failed"}. Тот же
        # класс, что и потерянные e2e_voice_lib.sh / e2e_voice_wake_gate.sh /
        # e2e_tool_match.py (см. комментарий в L-E2E Voice Test.yml): зовём
        # через $SCRIPT_DIR_E2E, а workflow обязан скопировать файл рядом.
        if [ ! -f "$SCRIPT_DIR_E2E/e2e_audio_metrics.py" ]; then
            echo '{"error":"e2e_audio_metrics.py not deployed","expected_at":"'"$SCRIPT_DIR_E2E/e2e_audio_metrics.py"'"}' \
                > "$OUT_DIR/audio_metrics.json"
        elif python3 "$SCRIPT_DIR_E2E/e2e_audio_metrics.py" "$wav" \
                > "$OUT_DIR/audio_metrics.json" 2>"$OUT_DIR/audio_metrics.stderr"; then
            :
        else
            # Не прячем stderr в /dev/null: до фикса причина отказа была
            # невидима и «метрика не считалась» списывалось на recorder.
            printf '{"error":"audio_metrics.py failed","stderr":%s}\n' \
                "$(python3 -c 'import json,sys;print(json.dumps(open(sys.argv[1],encoding="utf-8",errors="replace").read()[-2000:],ensure_ascii=False))' "$OUT_DIR/audio_metrics.stderr" 2>/dev/null || echo '"<unreadable>"')" \
                > "$OUT_DIR/audio_metrics.json"
        fi
        log "ARTIFACTS: audio_metrics.json written ($(stat -c%s "$OUT_DIR/audio_metrics.json") bytes)"
    else
        log "WARN: $wav не найден — audio_metrics.json не пишется (recorder не запустился?)"
        echo '{"error":"recording.wav not found","wav_path":"'"$wav"'"}' > "$OUT_DIR/audio_metrics.json"
    fi

    # baseline_diff — нужен transcript (чтобы извлечь expected_keywords если есть)
    local td="$OUT_DIR/transcript.json"
    [ ! -f "$td" ] && echo '{}' > "$td"
    if [ -f "$wav" ]; then
        if [ ! -f "$SCRIPT_DIR_E2E/e2e_baseline_diff.py" ]; then
            echo '{"error":"e2e_baseline_diff.py not deployed","expected_at":"'"$SCRIPT_DIR_E2E/e2e_baseline_diff.py"'"}' \
                > "$OUT_DIR/baseline_diff.json"
        elif python3 "$SCRIPT_DIR_E2E/e2e_baseline_diff.py" "$wav" "" "$voice_text" "$td" \
                > "$OUT_DIR/baseline_diff.json" 2>"$OUT_DIR/baseline_diff.stderr"; then
            :
        else
            printf '{"error":"baseline_diff.py failed","stderr":%s}\n' \
                "$(python3 -c 'import json,sys;print(json.dumps(open(sys.argv[1],encoding="utf-8",errors="replace").read()[-2000:],ensure_ascii=False))' "$OUT_DIR/baseline_diff.stderr" 2>/dev/null || echo '"<unreadable>"')" \
                > "$OUT_DIR/baseline_diff.json"
        fi
        log "ARTIFACTS: baseline_diff.json written"
    else
        echo '{"error":"recording.wav not found, baseline diff skipped"}' > "$OUT_DIR/baseline_diff.json"
    fi
}

# write_summary() — сводит прогон в ОДИН машиночитаемый файл summary.json
# и печатает человекочитаемый блок в stdout.
#
# Зачем: метрики (timing/audio/baseline/acceptance) считались и раньше, но
# лежали по разным zip-артефактам, которые надо скачать и открыть руками.
# В GitHub UI и в комментарии к issue человек видел только PASS/FAIL, поэтому
# «расчёт качества» существовал на бумаге и не существовал на практике.
# summary.json — то, что рендерится в Step Summary и попадает людям на глаза.
#
# Вердикт остаётся БИНАРНЫМ (ADR-0015): счётчик шагов здесь — доказательство,
# а не новая шкала. «9/11 OK» не превращает FAIL в PASS.
write_summary() {
    ensure_outdir
    [ -f "$OUT_DIR/steps.jsonl" ] || : > "$OUT_DIR/steps.jsonl"
    python3 - "$OUT_DIR" "${PASS:-0}" "${E2E_FAIL_KIND:-}" \
             "${E2E_TTS_PROVIDER_RESOLVED:-${E2E_TTS_PROVIDER:-}}" "${RUN_ID:-}" "${E2E_ACT_RECOVERED:-}" <<'PY'
import json, os, sys, time

out_dir, passed, fail_kind, tts_provider, run_id, act_recover = sys.argv[1:7]

def read_json(name):
    path = os.path.join(out_dir, name)
    try:
        with open(path, encoding="utf-8") as fh:
            return json.load(fh)
    except Exception:
        return None

# Итог шага = ПОСЛЕДНЯЯ запись на label: run_step печатает промежуточный FAIL,
# scenario-цикл потом печатает финальный вердикт того же шага.
steps = {}
order = []
try:
    with open(os.path.join(out_dir, "steps.jsonl"), encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                rec = json.loads(line)
            except ValueError:
                continue
            label = rec.get("label", "")
            if label not in steps:
                order.append(label)
            steps[label] = rec
except OSError:
    pass

def stand_failed(rec):
    """#4608: «FAIL stand_play_failed …» -- фраза не сыграна, сбой стенда; не FAIL робота."""
    return (rec.get("status") or "").upper() == "FAIL" and "stand_play_failed" in (rec.get("detail") or "").split()


stand_labels = [l for l in order if stand_failed(steps[l])]
counts = {"OK": 0, "FAIL": 0, "SKIP": 0}
for label in order:
    status = (steps[label].get("status") or "").upper()
    if label in stand_labels:
        continue
    if status in counts:
        counts[status] += 1
total = len(order)


def recovered_kind(rec):
    """#3989: «OK recovered_<вид> …» -- шаг прошёл после восстановления харнессом, не чистый OK."""
    if (rec.get("status") or "").upper() != "OK":
        return None
    return next((w[len("recovered_"):] for w in (rec.get("detail") or "").split() if w.startswith("recovered_")), None)


recovered = [l for l in order if recovered_kind(steps[l])]


def wake_attempt(rec):
    """06.11: «OK ... wake_attempt=N/M» -- с какой попытки фразы шага прошёл вейк; None -- шаг не считал попытки."""
    if (rec.get("status") or "").upper() != "OK":
        return None
    for w in (rec.get("detail") or "").split():
        if w.startswith("wake_attempt="):
            try:
                return int(w.split("=", 1)[1].split("/", 1)[0])
            except ValueError:
                return None
    return None


wake_by_attempt = {}
for l in order:
    n = wake_attempt(steps[l])
    if n:
        wake_by_attempt[n] = wake_by_attempt.get(n, 0) + 1

acceptance = read_json("acceptance.json") or {}
audio = read_json("audio_metrics.json") or {}
baseline = read_json("baseline_diff.json") or {}

summary = {
    "run_id": run_id,
    "verdict": "PASS" if passed == "1" else "FAIL",
    "fail_kind": fail_kind or None,
    "tts_provider": tts_provider or None,
    "generated_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
    "steps": {
        "total": total,
        "ok": counts["OK"],
        "fail": counts["FAIL"],
        "skip": counts["SKIP"],
        "stand_play_failed": len(stand_labels),
        "stand_play_failed_labels": stand_labels,
        "recovered": len(recovered),
        "recovered_labels": recovered,
        "wake_attempts": {str(k): v for k, v in sorted(wake_by_attempt.items())},
        "failed_labels": [
            l for l in order if (steps[l].get("status") or "").upper() == "FAIL" and l not in stand_labels
        ],
    },
    # #3989/#4027: что харнесс чинил на старте акта (утечка прошлого акта): music, silenced (виды recover_mark).
    "act_recover": [x for x in act_recover.split(",") if x],
    "gate1": {
        "pass": acceptance.get("pass"),
        "reason": acceptance.get("reason"),
        "missing_expected_calls": acceptance.get("missing_expected_calls"),
        "forbidden_calls": acceptance.get("forbidden_calls"),
    },
    # Метрики качества: None означает «не посчиталось», и это видно, а не
    # тонет в тексте ошибки внутри отдельного артефакта.
    # Имена ключей — ровно как в e2e_audio_metrics.py (rms_dbfs/peak_dbfs,
    # НЕ rms_db). Разъехавшись, сводка показывает null при полностью живых
    # метриках; поймано прогоном 35658231116 на билд-машине.
    "audio": {
        "error": audio.get("error"),
        "rms_dbfs": audio.get("rms_dbfs"),
        "peak_dbfs": audio.get("peak_dbfs"),
        "silence_ratio": audio.get("silence_ratio"),
        "mic_working": audio.get("mic_working"),
    },
    "baseline": {
        "error": baseline.get("error"),
        "pass": baseline.get("pass"),
        "keyword_match_pct": baseline.get("keyword_match_pct"),
    },
}

with open(os.path.join(out_dir, "summary.json"), "w", encoding="utf-8") as fh:
    json.dump(summary, fh, ensure_ascii=False, indent=2)
    fh.write("\n")

st = summary["steps"]
print(">>> E2E_SUMMARY verdict=%s steps=%d/%d ok fail=%d skip=%d stand_play_failed=%d recovered=%d provider=%s"
      % (summary["verdict"], st["ok"], st["total"], st["fail"], st["skip"], st["stand_play_failed"], st["recovered"],
         summary["tts_provider"] or "?"))
if st["failed_labels"]:
    print(">>> E2E_SUMMARY failed: %s" % ", ".join(st["failed_labels"]))
if stand_labels:
    print(">>> E2E_SUMMARY stand_play_failed (сбой стенда, не робота): %s" % ", ".join(stand_labels))
if recovered:
    print(">>> E2E_SUMMARY recovered: %s" % ", ".join("%s(%s)" % (l, recovered_kind(steps[l])) for l in recovered))
print(">>> E2E_SUMMARY wake_attempts: passed on 1st=%d, 2nd=%d, 3rd=%d"
      % (wake_by_attempt.get(1, 0), wake_by_attempt.get(2, 0), wake_by_attempt.get(3, 0)))
print(">>> E2E_SUMMARY act_recover=%s" % (",".join(summary["act_recover"]) or "-"))
if summary["audio"]["error"]:
    print(">>> E2E_SUMMARY audio metrics: %s" % summary["audio"]["error"])
else:
    print(">>> E2E_SUMMARY audio: rms=%s dBFS peak=%s dBFS silence=%s mic_working=%s"
          % (summary["audio"]["rms_dbfs"], summary["audio"]["peak_dbfs"],
             summary["audio"]["silence_ratio"], summary["audio"]["mic_working"]))
PY
    log "ARTIFACTS: summary.json written"
}

# Возвращает 0 если acceptance-чек PASS, 1 если FAIL.
# Acceptance-блок в scenario описывает ожидаемое поведение робота:
#   expected_tool_calls: list[str]  — должны быть вызваны (ищется в логах)
#   must_not_call:        list[str]  — НЕ должны быть вызваны. ⚠️ Свободный
#                                     (не-snake_case) фрагмент здесь ищется
#                                     подстрокой по ВСЕМУ логу шага
#                                     (tool_invoked() fallback) — включая
#                                     служебные строки биометрии/диагностики.
#                                     Для «робот не должен ПРОИЗНЕСТИ X» это
#                                     тавтологически красное поле (issue
#                                     #2779: «Борис» есть в
#                                     `identify candidates:` независимо от
#                                     того, что сказал робот) — используйте
#                                     must_not_say ниже.
#   must_not_say:         list[str]  — issue #2779: НЕ должно звучать в РЕЧИ
#                                     робота (та же область, что и
#                                     expected_keywords — robot_speech(),
#                                     БЕЗ строк биометрии/пользовательского
#                                     ввода). Тот же формат альтернации
#                                     "А|Б|В", что и expected_keywords.
#   expected_keywords:    list[str]  — должны быть в логах шага (признанная
#                                     фраза ИЛИ LLM OUTPUT / spoken=). Ключ
#                                     вида "Борис|Спартак|пицц" — это
#                                     АЛЬТЕРНАЦИЯ: достаточно любого варианта
#                                     (issue #2753). Регэксп НЕ поддержан:
#                                     сравнение идёт подстрокой по каждому
#                                     варианту, знаки ? . ( ) значат себя.
#   voice_changed:        bool       — set_voice сменил голос с дефолта
#   response_max_ms:      int        — T_total не должен превышать (если
#                                     найден e2e_timing.json)
#   discovery_tools:      list[str]  — issue #2406: каждый tool должен быть
#                                     вызван ДО первого голосового ответа
#                                     (verbal-only LLM answer regression guard)
# Пишет acceptance.json в OUT_DIR.
# #5002: окно шага -- [before, конец шага] в шкале docker-лога. Конец берётся
# часами робота в момент проверки (наносекунды: docker --until без дроби отсекает
# всю секунду). Сырые строки окна пишутся видимым файлом acceptance_window_<label>.txt
# рядом со steps.jsonl: .acceptance_*.txt начинается с точки, и upload-artifact
# (include-hidden-files выключен) его не увозит.
check_acceptance() {  # $1=label $2=acceptance_json_string $3=before_rfc3339 [$4=attempt_tag]
    # $4 (issue #2846) — «попытка N/M», если у шага есть retry_acceptance.
    # Без него в логе шага подряд стояли
    #   ACCEPTANCE[n201_sasha_intro_long]: ❌ discovery tool ... AFTER verbal answer
    #   ACCEPTANCE[n201_sasha_intro_long]: ✅ all checks passed
    # и это читалось как противоречивый вердикт ОДНОЙ проверки, хотя это две
    # разные попытки (ретрай, run 35875477264). Итог шага — одна строка
    # «STEP <label>: итог — …» в scenario-цикле.
    local label="$1" acc_json="$2" before="$3" attempt_tag="${4:-}"
    local rc=0
    local logs logs_file tag_str="" step_until
    [ -n "$attempt_tag" ] && tag_str=" ${attempt_tag}"
    # Тело окна инлайном (#5002): unit-тесты вырезают check_acceptance() {
    # ... } целиком и гоняют без source lib. set -u не ловит вызов
    # несуществующей функции -- окно молча пустело бы. Та же нарезка для
    # паттернов/ретрая/речи -- e2e_voice_lib.sh:fetch_step_window_logs.
    # #5002: верхняя граница окна -- момент взятия конца шага, та же шкала, что у
    # docker --since (часы робота). Наносекунды обязательны: --until без дроби
    # отсекает всю свою секунду, и ход, закрывшийся в ней, выпал бы из окна.
    step_until="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%S.%NZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%S.%NZ)"
    logs="$(${ROBOT_SSH} "docker logs voice-assistant --since '${before}' --until '${step_until}' --timestamps 2>&1" 2>/dev/null || echo '')"
    # Логи шага тоже пишем в файл (ARG_MAX защита, как в check_gate1_aggregate).
    # Видимое имя (#5002): .acceptance_*.txt upload-artifact не берёт (скрытый файл).
    logs_file="$OUT_DIR/acceptance_window_${label}.txt"
    printf '%s' "$logs" > "$logs_file"

    # Issue #2846: исход register_speaker ищется в логе speaker_id_node. Если
    # LLM вызвала тул последним действием хода, ack ноды (до 1.5с ожидания
    # эмбеддинга, speaker_id_node._REGISTER_UTTERANCE_WAIT_SEC) может лечь в
    # лог позже начала проверки — тогда дочитываем лог, а не красим шаг за
    # чужую гонку. Исхода нет и после ожидания — FAIL «не подтверждена».
    local _reg_wait_max="${E2E_REGISTRATION_ACK_WAIT_SEC:-6}" _reg_waited=0
    case "$_reg_wait_max" in ''|*[!0-9]*) _reg_wait_max=6 ;; esac
    while [ "$_reg_waited" -lt "$_reg_wait_max" ] \
        && ACC_JSON="$acc_json" LOGS_FILE="$logs_file" \
           PYTHONPATH="$SCRIPT_DIR_E2E${PYTHONPATH:+:$PYTHONPATH}" \
           python3 -c 'import json, os, sys
from e2e_tool_match import registration_pending
logs = open(os.environ["LOGS_FILE"], encoding="utf-8", errors="replace").read()
sys.exit(0 if registration_pending(json.loads(os.environ["ACC_JSON"]), logs) else 1)' 2>/dev/null; do
        sleep 1
        _reg_waited=$((_reg_waited + 1))
        # #5002: until переснимается на каждой итерации. Один until, снятый до
        # ожидания, отрезал бы ack speaker_id_node, который как раз и ждём
        # (он может лечь позже начала проверки). Чужой ход за эти <=6 с --
        # остаточный риск, не 244 с открытого окна.
        step_until="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%S.%NZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%S.%NZ)"
        logs="$(${ROBOT_SSH} "docker logs voice-assistant --since '${before}' --until '${step_until}' --timestamps 2>&1" 2>/dev/null || echo '')"
        printf '%s' "$logs" > "$logs_file"
    done
    if [ "$_reg_waited" -gt 0 ]; then
        log "ACCEPTANCE[${label}]${tag_str}: ждали исход регистрации от speaker_id_node ${_reg_waited}s (лимит ${_reg_wait_max}s)"
    fi

    # Прогон acceptance-чекера в Python (читает acc_json + logs → pass/fail + reason).
    ACC_JSON="$acc_json" LOGS_FILE="$logs_file" \
        PYTHONPATH="$SCRIPT_DIR_E2E${PYTHONPATH:+:$PYTHONPATH}" \
        python3 - <<'PY' > "$OUT_DIR/acceptance.json"
import json, os, sys
# Вердикт шага -- одна функция e2e_tool_match.step_verdict (её же зовёт сухой стенд scripts/dialog/dry_marathon.py, #3906).
from e2e_tool_match import step_verdict
acc = json.loads(os.environ["ACC_JSON"])
with open(os.environ["LOGS_FILE"], encoding="utf-8", errors="replace") as _f:
    logs = _f.read()
result = step_verdict(acc, logs, label=os.environ.get("STEP_LABEL", ""),
                      timing_path=os.environ.get("OUT_DIR", "") + "/timing.json")
print(json.dumps(result, ensure_ascii=False, indent=2))
PY
    # Итоговый rc — из acceptance.json (pass → 0)
    if grep -q '"pass": *true' "$OUT_DIR/acceptance.json"; then
        rc=0
        log "ACCEPTANCE[${label}]${tag_str}: ✅ $(python3 -c 'import json,sys; print(json.load(open(sys.argv[1], encoding="utf-8"))["reason"])' "$OUT_DIR/acceptance.json")"
    else
        rc=1
        log "ACCEPTANCE[${label}]${tag_str}: ❌ $(python3 -c 'import json,sys; print(json.load(open(sys.argv[1], encoding="utf-8"))["reason"])' "$OUT_DIR/acceptance.json")"
    fi
    # Склейка профиля (issue #2846 перенёс её в вердикт выше) — сохраняем
    # прежний артефакт speaker_merges.log и подсказку, куда смотреть.
    local _merges
    _merges="$(python3 -c 'import json,sys
for m in json.load(open(sys.argv[1], encoding="utf-8")).get("registration", {}).get("merged", []): print(m)' "$OUT_DIR/acceptance.json" 2>/dev/null)"
    if [ -n "$_merges" ] && [ "$rc" != "0" ]; then
        printf '%s\n' "$_merges" | while IFS= read -r _m; do
            printf '%s\n' "STEP ${label}: ${_m}" >> "$OUT_DIR/speaker_merges.log" 2>/dev/null || true
        done
        log "ACCEPTANCE[${label}]${tag_str}: склейка — существующий профиль дополнен, отдельного не заведено. Смотреть register_match_threshold в speaker_id_node и различимость голосов TTS-провайдера ${E2E_TTS_PROVIDER_RESOLVED:-${E2E_TTS_PROVIDER:-?}} (у yandex anton/ermil/zahar/filipp и у minimax Russian_* низкие мужские голоса неразличимы для resemblyzer, 0.9; каст minimax 26.10 разнесён, худшая пара Саша-Борис макс 0.76: docs/dialog/role_voices_biometrics_2026-10-26.md)."
    fi
    return $rc
}

# --- выбор TTS-провайдера для синтеза команд -----------------------------
# Резолвим ДО записи и ДО первого шага по двум причинам:
#   1) выбор виден в самом начале лога, а не посреди сценария;
#   2) «ни один провайдер не отвечает» — это один понятный отказ
#      на весь прогон, а не 40 одинаковых "FAIL synth" подряд (run
#      35533542706 читался именно так — 11 шагов, одна причина).
# Не фатал: падаем штатным путём через mark_fail_kind synth ниже,
# чтобы артефакты и verdict.txt всё равно были собраны.
ensure_outdir
resolve_tts_provider || mark_fail_kind synth
cat > "$OUT_DIR/tts_provider.json" <<TTSJSON
{
  "requested": "${E2E_TTS_PROVIDER}",
  "order": "${E2E_TTS_PROVIDER_ORDER}",
  "resolved": "${E2E_TTS_PROVIDER_RESOLVED:-none}",
  "resolved_at": "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
}
TTSJSON

# Issue #3875 — пред-синтез всех фраз акта ДО записи, изоляции и первого PLAY: мигнувшая
# сеть билд-машины выясняется на старте (с ретраями), а не посреди акта. Не вышло —
# E2E_INFRA_FAIL synth; робот не тронут, акт не начинается (см. ветку PASS=1 ниже).
if [ -n "$SCENARIO_FILE" ] && [ "$E2E_PRESYNTH" = "1" ]; then
    presynth_scenario "$SCENARIO_FILE" || E2E_PRESYNTH_FAILED=1
fi
# #4608 — предполётная проверка PulseAudio стенда: сервер звука недоступен -- акт не начинается (робот не тронут),
# честный E2E_STAND_FAIL вместо десятка шагов no_accept.
if [ "$E2E_PRESYNTH_FAILED" != "1" ] && ! stand_audio_preflight; then
    E2E_PRESYNTH_FAILED=1
    E2E_STAND_PREFLIGHT_FAILED=1
    mark_fail_kind stand
fi
# Issue #3989 — восстановление шагов: поле recover сценария разбирается ДО записи и изоляции (ошибка схемы —
# E2E_FATAL, робот не тронут); фразы восстановления — в кэш синтеза вместе с фразами акта.
if [ -n "$SCENARIO_FILE" ] && [ "$E2E_PRESYNTH_FAILED" != "1" ]; then
    load_recover_policy "$SCENARIO_FILE"
    # Issue #3971 R21 — предусловия шагов (поле skip_when): разбор до первого шага, кривое поле — E2E_FATAL.
    load_skip_rules "$SCENARIO_FILE"
    load_requires "$SCENARIO_FILE"
    # Issue #3710 — шаг про трек песни акта (поле track_ref): разбор до первого шага, кривое поле — E2E_FATAL.
    load_track_refs "$SCENARIO_FILE"
    [ "$E2E_PRESYNTH" = "1" ] && presynth_recovery_phrases "$OUT_DIR/scenario_presynth.txt"
fi

# --- сценарий или одиночная команда ----------------------------------------
# Issue #1353: запись микрофона охватывает ВЕСЬ retry-цикл (все шаги, все
# попытки). Стартуем до if/else, останавливаем в trap EXIT (см. ниже).
[ "$E2E_PRESYNTH_FAILED" = "1" ] || start_recording

# Advisory health probe is always collected, but never changes PASS/FAIL.
# Keep it in the run artifact so e2e reports expose infrastructure health.
observe_step "${SCENARIO_FILE:+scenario}${SCENARIO_FILE:-single}" > "$OUT_DIR/health_snapshot.json" || true

# Гарантированная остановка записи, выход из режима e2e (или передача его
# следующему наследующему акту марафона, #3904 — leave_e2e_mode) и
# восстановление node_params при любом завершении (PASS/FAIL/ошибка). Все
# хелперы идемпотентны: повторный вызов — noop (пустой REC_PID /
# E2E_MODE_HELD=0 / E2E_DIALOG_DB_ACTIVATED=0 / пустой node_params_originals).
# Issue #2890 — trap ставится ДО изоляции акта: E2E_FATAL сброса сессии
# (или памяти) после уже включённой e2e-БД дикторов обязан вернуть узел
# на боевую, а не оставить мастерскую на e2e-базе.
# Issue #3248 — restore_robot_tts_default (e2e_voice_lib.sh): акт, менявший
# голос/провайдера (mv01 → Yandex alena), возвращает голос в обход LLM; иначе
# следующий акт и живые люди слышат голос из этого акта.
# Issue #5548 — возвращается голос, стоявший ДО акта (выбор владельца), а не
# дефолт провайдера: remember_robot_tts_voice читает его до первого шага.
# Issue #4027 — скорость и тон (minimax_speed, yandex_speed, pitch_shift) запоминаются ДО акта тем же механизмом,
# что node_params (remember_node_params → E2E_NODE_PARAM_ORIGINALS_FILE), и возвращаются restore_node_params.
# Issue #3710 п.2 — collect_e2e_speaker_db: копия e2e-БД дикторов акта (только чтение, один ssh, timeout) в
# артефакты; в публичный json — только число строк и имена ролей каста (поле cast сценария).
if [ -n "$SCENARIO_FILE" ] && [ "$E2E_PRESYNTH_FAILED" != "1" ]; then
    # shellcheck disable=SC2086  # список параметров -- слова
    remember_node_params /tts_node $E2E_TTS_PROSODY_PARAMS
fi
remember_robot_tts_voice
trap 'restore_robot_tts_default; restore_node_params; leave_e2e_mode; deactivate_e2e_dialog_db; collect_e2e_dialog_db "$OUT_DIR"; collect_e2e_speaker_db "$OUT_DIR" "${SCENARIO_FILE:-}"; stop_recording' EXIT

# Issue #2890 — изоляция акта ДО первого шага: e2e-БД дикторов (#2750),
# e2e-память фактов (#2781) и окно диалога dialog_node. См. isolate_act_start.
if [ -n "$SCENARIO_FILE" ] && [ "$E2E_PRESYNTH_FAILED" != "1" ]; then
    isolate_act_start "$SCENARIO_FILE"
    E2E_ACT_STARTED=1
    # Issue #3871 — музыка/DJ-сет не переживают прогон: 22.10 замер акта 1 шёл под сет из
    # Telegram. Играет — стоп через подписанный /mcp/execute и ожидание idle; не вышло — E2E_FATAL.
    # Issue #4027 — и в акте, наследующем окно диалога прошлого: там играющая музыка — утечка прошлого
    # акта (n712 → весь акт 8), стоп и пометка E2E_RECOVER music.
    _music_inherits=no
    scenario_inherits_previous_act "$SCENARIO_FILE" && _music_inherits=yes
    ensure_music_stopped_for_act "$_music_inherits"
    # Issue #3886 — прогрев sink и пауза перед первой фразой v2-акта (потеря «Робот,» в n201).
    warm_act_audio_path "$OUT_DIR"
    # Issue #3989 п.5 — тишина («замолчи») прошлого акта не переезжает в этот: снимается и помечается.
    ensure_not_silenced_for_act
fi
# Issue #2809 — node_params override (см. apply_node_params выше). Применяем
# ДО первого шага, как и изоляцию БД: акт «переспрос личности» форсирует
# name_confidence_band_high на время всего прогона.
if [ -n "$SCENARIO_FILE" ] && [ "$E2E_PRESYNTH_FAILED" != "1" ]; then
    apply_node_params "$SCENARIO_FILE"
fi

PASS=1
if [ "$E2E_PRESYNTH_FAILED" = "1" ]; then
    # Issue #3875: пред-синтез провален (E2E_INFRA_FAIL synth уже выведен) — шаги не играем.
    PASS=0
    if [ "${E2E_STAND_PREFLIGHT_FAILED:-0}" = "1" ]; then
        log "акт не начат: PulseAudio стенда недоступен (см. PREFLIGHT выше) -- сбой стенда, робот не судится"
    else
        log "акт не начат: пред-синтез фраз не удался (см. PRESYNTH выше)"
    fi
elif [ -n "$SCENARIO_FILE" ]; then
    # scenario.json: {"steps":[{"text":"...","voice":"anton","label":"s1",
    #           "patterns":["save_speaker_profile"],
    #           "acceptance":{"expected_tool_calls":["generate_music"],
    #                         "must_not_call":["request_music"],
    #                         "expected_keywords":["песня"],
    #                         # issue #2406: тул ДО голосового ответа
    #                         "discovery_tools":["register_speaker"],
    #                         "response_max_ms":60000},
    #           # issue #2809 — условный ответ на переспрос личности:
    #           "when_robot_asked":"Саш.*это ты|это ты.*Саш",
    #           "required_question":true,
    #           "sleep_before_sec":35}]}
    #
    # when_robot_asked (issue #2809) — grep -E, регистронезависимо, ищется
    # ТОЛЬКО в robot_speech() ПРЕДЫДУЩЕГО шага (тот же канал, что и
    # expected_keywords/must_not_say — issue #2764/#2779, НЕ весь лог шага).
    # Совпало → шаг играется как обычный. Не совпало → шаг SKIP с причиной
    # robot_did_not_ask (отдельная строка в E2E_SUMMARY, не OK и не FAIL) —
    # ЕСЛИ ТОЛЬКО не задан required_question:true, тогда отсутствие вопроса
    # само по себе FAIL (нужно для детерминированного акта «переспрос
    # личности», где вопрос ОБЯЗАН прозвучать).
    # sleep_before_sec (issue #2809) — пауза ПЕРЕД шагом (имитация конца
    # сессии дольше identity_question_session_gap_sec).
    cp "$SCENARIO_FILE" "$OUT_DIR/scenario.json"
    # issue #2809 — условный ответ на переспрос ("when_robot_asked" — grep-подобный
    # паттерн против речи ПРЕДЫДУЩЕГО шага, "required_question" — FAIL, если
    # робот не спросил, "sleep_before_sec" — пауза перед шагом).
    #
    # issue #2824 (регресс, живой прогон 35851587044, develop b2f5560e5):
    # парсинг и разбор строки TSV вынесены в parse_scenario_to_tsv() и
    # E2E_SCENARIO_ROW_READ (e2e_voice_lib.sh) — ЕДИНАЯ точка истины,
    # используемая и здесь, и в scripts/testing/test_e2e_scenario_tsv_row.sh.
    # Раньше \t-разделитель ломался в самом bash `read` (см. докстринг
    # parse_scenario_to_tsv для разбора причины), а регресс-тест #2823
    # проверял python-парсер и bash-цикл ПО ОТДЕЛЬНОСТИ, из-за чего не
    # поймал взаимодействие между ними — теперь оба места читают ровно
    # тот же код, что и main flow.
    parse_scenario_to_tsv "$SCENARIO_FILE" "$OUT_DIR/scenario_parsed.txt"
    # issue #2809 — «речь предыдущего шага» для when_robot_asked. Пустой файл
    # на старте акта: у первого шага сценария просто нет предыдущего шага,
    # значит when_robot_asked на первом шаге не может совпасть НИКОГДА (это
    # осознанное поведение — акт не должен ставить when_robot_asked на шаг 0).
    LAST_STEP_SPEECH_FILE="$OUT_DIR/.last_step_speech.txt"
    : > "$LAST_STEP_SPEECH_FILE"
    while IFS=$'\x1f' eval "$E2E_SCENARIO_ROW_READ"; do
        [ -z "$idx" ] && continue
        case "$retry_acceptance" in
            ''|*[!0-9]*) retry_acceptance=0 ;;
        esac
        # issue #2809 — sleep_before_sec: пауза ПЕРЕД шагом (имитация конца
        # сессии диалога дольше identity_question_session_gap_sec). Идёт ДО
        # STEP_BEFORE (окно логов шага не должно включать саму паузу).
        case "$sleep_before_sec" in
            ''|*[!0-9.]*) sleep_before_sec=0 ;;
        esac
        if awk "BEGIN{exit !($sleep_before_sec > 0)}" 2>/dev/null; then
            log "STEP ${label}: sleep_before_sec=${sleep_before_sec}s — пауза перед шагом (issue #2809)"
            sleep "$sleep_before_sec"
        fi
        # issue #3971 R21 — предусловие внешнего мира (поле skip_when, напр. квота KIE в акте 7): нарушено — шаг
        # не играется (SKIP <причина>, не PASS и не FAIL); речь предыдущего шага для when_robot_asked не трогаем.
        # issue #4077 П4 -- шаг зависит от итога другого шага (поле requires): источник не OK -- SKIP requires:<метка>.
        if step_requires_skip "$label"; then
            continue
        fi
        if step_precondition_skip "$label" "${SCENARIO_FILE:-}"; then
            continue
        fi
        # issue #3710 — шаг про трек песни акта (поле track_ref): id из лога заказа песни ([song] … track=) не назван —
        # песни нет, шаг не играется (SKIP <причина>, не PASS); назван — после шага вызов тула обязан нести этот id.
        if step_track_ref_skip "$label" "${SCENARIO_FILE:-}"; then
            continue
        fi
        # issue #2809 — when_robot_asked: условный шаг-ответ на переспрос.
        # Проверяется ПРОТИВ РЕЧИ ПРЕДЫДУЩЕГО шага (тот же LAST_STEP_SPEECH_FILE,
        # который заполняется в конце обработки каждого шага ниже — см. issue
        # 2809 после закрытия retry-цикла). grep -qiE — регистронезависимо,
        # синтаксис ERE (то же "А|Б" что и expected_keywords/must_not_say).
        step_skip_no_question=0
        if [ -n "$when_robot_asked" ]; then
            _prev_speech="$(cat "$LAST_STEP_SPEECH_FILE" 2>/dev/null || echo '')"
            if when_robot_asked_matches "$_prev_speech" "$when_robot_asked"; then
                log "STEP ${label}: when_robot_asked='${when_robot_asked}' — совпало с речью предыдущего шага, играем как обычно"
            else
                if [ "$required_question" = "1" ]; then
                    PASS=0
                    mark_fail_kind feature
                    log "STEP ${label}: ❌ required_question — робот НЕ задал ожидаемый вопрос ('${when_robot_asked}' не найден в речи предыдущего шага: '${_prev_speech}')"
                    emit_step "${label} FAIL robot_did_not_ask"
                else
                    log "STEP ${label}: ⏭ SKIP — робот не задал вопрос ('${when_robot_asked}' не найден в речи предыдущего шага), пропускаем без FAIL"
                    emit_step "${label} SKIP robot_did_not_ask"
                fi
                step_skip_no_question=1
            fi
        fi
        if [ "$step_skip_no_question" = "1" ]; then
            # Шаг не разыгрывался — реальной речи не было, LAST_STEP_SPEECH_FILE
            # намеренно НЕ трогаем (следующий шаг увидит ту же "тишину").
            continue
        fi
        # ADR-0029 §2.3: classify step.expect (auto-detect wake-prefix →
        # wake-gated). Классифицируем в bash, чтобы Python-парсер
        # оставался pure-data.
        expect="$(classify_step_expect "$expect_raw" "$text")"
        # issue #3989 — какие восстановления разрешены шагу (load_recover_policy); одно на шаг, на все попытки.
        E2E_STEP_RECOVER_KINDS="$(step_recover_kinds "$label")"
        E2E_STEP_RECOVERED=""
        E2E_STEP_WAKE_REPLAYED=""
        E2E_STEP_WAKE_ATTEMPT=""
        E2E_STEP_STT_REPLAYED=""
        E2E_STEP_STT_ATTEMPT=""
        E2E_STEP_STT_INJECTED=""
        E2E_STEP_STT_INJECT_TRIED=""
        E2E_STT_MISS_FAIL=""
        E2E_STT_REPLAY_INJECT_FAILED=""
        STEP_FIRST_BEFORE=""
        # retry_acceptance = доп. попытки при FAIL patterns/acceptance.
        # Нужно для dj01: LLM недетерминирован — если renardo не запустился
        # (request_music не вызван), повторяем команду (e2e run 32595628905).
        # issue #2902: повтора НЕТ, если проваленная попытка изменила
        # состояние робота (регистрация принята/склеена, задан вопрос о
        # личности, речь совпала с when_robot_asked следующего шага) — итог
        # «FAIL retry_blocked_state_changed», см. retry_block_reason().
        attempt_n=0
        step_ok=0
        cycle_failed=0
        step_skipped=0
        # issue #2809 — начало окна логов ЭТОГО шага (для LAST_STEP_SPEECH_FILE
        # ниже, после закрытия retry-цикла). Фиксируется на ПЕРВОЙ попытке —
        # ретраи не должны сдвигать окно вперёд, иначе речь из первой
        # (неудачной) попытки потеряется для when_robot_asked следующего шага.
        step_window_start=""
        # Кто именно провалился на ПОСЛЕДНЕЙ попытке и кто проходил хоть раз.
        # bug(run 35658231116, 22.09.2026): step_ok пересчитывается с нуля на
        # каждой попытке, поэтому паттерны и acceptance обязаны сойтись в ОДНОЙ.
        # У n306_who_was_talking они сошлись в РАЗНЫХ:
        #   попытка 1: PATTERN_OK + ACCEPTANCE ❌ (нет ключевого слова «Борис»)
        #   попытка 2: PATTERN_MISS + ACCEPTANCE ✅ all checks passed
        # Итог — `FAIL` с текстом «см. acceptance.json», а в acceptance.json
        # лежит «✅ all checks passed»: артефакт прямо противоречит вердикту.
        # Причина в том, что паттерн шага ловит ОДНОРАЗОВЫЙ переход состояния
        # («[backlog] flushed to LLM backlog_handled=true»): на первой попытке
        # бэклог уже слит, на повторе сливать нечего, и паттерн не может
        # совпасть больше никогда. Такой шаг в принципе неретраебельный, и
        # молчать об этом нельзя — иначе разбор уходит в dialog_node.
        last_fail_what=""
        pat_ok_any=0
        acc_ok_any=0
        pat_checked=0
        acc_checked=0
        # issue #2846 — причины провала acceptance на КАЖДОЙ попытке, чтобы
        # итоговая строка шага говорила, чем закончились прежние попытки.
        acc_fail_history=""
        # issue #2902 — почему ретрай запрещён (пусто — не запрещался).
        retry_blocked=""
        while :; do
            last_fail_what=""
            STEP_BEFORE="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%SZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%SZ)"
            [ -z "$step_window_start" ] && step_window_start="$STEP_BEFORE"
            # #4981: окно первой попытки не двигается повтором. Повтор из-за эха TTS его не сдвигает
            # (step_heard эхо отбрасывает). Если повтор всё же был (искажённый ход, #4196), приёмка
            # и паттерны ищутся от первой попытки, чтобы вызов тула первой попытки не выпал из --since.
            # Инъекция (#4951) сама ставит STEP_BEFORE на свой ход и судит его; STEP_FIRST_BEFORE
            # для неё не подменяет окно -- инъекция пишет STEP_BEFORE после этого присваивания.
            [ -z "${STEP_FIRST_BEFORE:-}" ] && STEP_FIRST_BEFORE="$STEP_BEFORE"
            # issue #3857: поля шага для ожидания событий. Перебивание -- только на первой попытке
            # (ретрай после перебивания играется в тишине).
            E2E_STEP_BARGE_IN="$barge_in_json"
            [ "$attempt_n" -gt 0 ] && E2E_STEP_BARGE_IN=""
            E2E_STEP_NEXT_BARGE_IN="$next_barge_in_json"
            E2E_STEP_SILENT_OK="$silent_ok"
            run_step "$text" "$voice" "$label" "$expect"
            rc=$?
            if [ "$rc" = "4" ]; then
                # SKIP barge_in_anchor_missing (emit_step уже сделан в run_step): не PASS и не FAIL
                step_skipped=1
                break
            fi
            # Пишем transcript (даже при FAIL — для ретро-анализа, что STT услышал)
            parse_transcript "$label" "$STEP_BEFORE" "$text"
            # ADR-0029 §2.3: rc=3 = SKIP wake-gate-cold-start (не fail, не
            # pass). Шаг пропущен по systemic — backlog-аккумулятор скопит
            # фразу без wake, LLM не получит команду, и aggregate GATE-1
            # не должен фейлить на этом шаге.
            if [ "$rc" = "3" ]; then
                step_skipped=1
                # Счётчик РЕАЛЬНЫХ пропусков — только он оправдывает пропуск
                # агрегатного GATE-1 ниже (разбор прогона 35665111906: гейт
                # пропускался при НУЛЕ пропущенных шагов).
                WAKE_GATE_SKIPPED_STEPS=$((WAKE_GATE_SKIPPED_STEPS + 1))
                log "STEP ${label}: wake-gated SKIP (cold-start not cleared) — см. $WAKE_GATE_PREFLIGHT_FILE"
                break
            fi
            if [ "$rc" != "0" ]; then
                PASS=0
                cycle_failed=1
                # Проверяем паттерны даже при FAIL цикла? Нет — красный есть красный.
                break
            fi
            step_ok=1
            # #4981: после stt_replay окно STEP_BEFORE сдвинуто на повтор. Приёмка и паттерны
            # ищутся от STEP_FIRST_BEFORE, чтобы вызов тула первой попытки не выпал из --since.
            # Инъекция судит свой ход (STEP_BEFORE она поставила сама) -- первое окно ей не подменяем:
            # искажённый ход до инъекции человеком не говорился (#4196).
            STEP_JUDGE_BEFORE="$STEP_BEFORE"
            if [ -n "${STEP_FIRST_BEFORE:-}" ] && [ -z "${E2E_STEP_STT_INJECTED:-}" ]; then
                STEP_JUDGE_BEFORE="$STEP_FIRST_BEFORE"
            fi
            # Паттерны шага
            if [ -n "$patterns_json" ] && [ "$patterns_json" != "[]" ]; then
                # bug(run 34414065635, 09.09.2026): раньше здесь было
                # `pats="$(... " ".join(...))"` + `check_patterns ... $pats`
                # без кавычек — bash разбивал паттерн ПО ПРОБЕЛАМ, и
                # многословный regex превращался в несколько independent
                # паттернов. Наблюдалось живьём:
                #   pattern: \[backlog\] accumulated \(no_wake_word\).*speaker='Саш
                #   →  PATTERN_OK: \[backlog\]
                #      PATTERN_OK: accumulated
                #      PATTERN_MISS: \(no_wake_word\).*speaker='Саш
                # А в 1280_barge_in_abort_old_topic.json «Cancel: new STT input»
                # проверялся как четыре паттерна, из которых «new» и «input»
                # матчат почти любой лог — сьюта зеленела на мусоре.
                # Читаем паттерны построчно в массив: JSON-строка с переводом
                # строки внутри паттерна не поддерживается (и не нужна).
                # `tr -d '\015'` обязателен: mapfile -t срезает только \n, а
                # CR остаётся ВНУТРИ значения — паттерн «set_voice\r» не
                # матчит ничего и шаг краснеет без объяснимой причины.
                # Тот же класс, что inputs.scenario_file с CRLF
                # (test_e2e_voice_workflow_crlf_inputs.sh).
                mapfile -t _pats_arr < <(printf '%s' "$patterns_json" \
                    | python3 -c 'import json,sys
for p in json.load(sys.stdin):
    print(p.replace("\n", " "))' | tr -d '\015')
                log "STEP ${label}: проверка паттернов (${#_pats_arr[@]}): ${_pats_arr[*]}"
                pat_checked=1
                # #5002: верхняя граница окна паттернов -- момент проверки (наносекунды).
                # Env-префикс, не позиционный аргумент: гард patterns_with_spaces
                # считает каждый аргумент после shift паттерном (лишний until
                # давал COUNT=N+1 и пустой PAT[]).
                # #5030: pattern_grace_sec шага -- поздняя строка восприятия
                # (speaker_id печатает Speaker после конца STT-цикла) судится,
                # если пришла в пределах грейса. Граница фиксируется внутри
                # check_patterns один раз (момент проверки + грейс) и дальше
                # не едет: строка следующего шага за окном, как и без грейса.
                # Грейс -- не ретрай: гард #2902 ниже решает по своим уликам,
                # поздняя регистрация по-прежнему запрещает повтор шага.
                # ${var-} : spaces-тест вырезает этот блок и гоняет под set -u
                # без объявления поля. Пустое -- грейс 0, как у шага без поля.
                case "${pattern_grace_sec-}" in
                    ''|*[!0-9.]*) pattern_grace_sec=0 ;;
                esac
                _pat_until="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%S.%NZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%S.%NZ)"
                STEP_LABEL="$label" E2E_PATTERN_GRACE_SEC="$pattern_grace_sec" \
                    E2E_PATTERN_UNTIL="$_pat_until" check_patterns "${STEP_JUDGE_BEFORE}" "${_pats_arr[@]}"
                if [ $? != 0 ]; then
                    step_ok=0
                    last_fail_what="patterns"
                else
                    pat_ok_any=1
                    log "STEP ${label}: ✅ паттерны найдены"
                fi
            fi
            # issue #3971 — вид результата против музыки ДО шага (поле music_compare): провал — как у паттерна.
            if ! check_music_compare "$label" "${SCENARIO_FILE:-}" "$STEP_JUDGE_BEFORE"; then
                step_ok=0
                last_fail_what="patterns"
            fi
            # issue #3710 — вызов тула на трек песни акта (поле track_ref): другой id или вызова без id — провал.
            if ! check_track_ref "$label" "${SCENARIO_FILE:-}" "$STEP_JUDGE_BEFORE"; then
                step_ok=0
                last_fail_what="patterns"
            fi
            # Acceptance-чек (issue #1396): если в шаге задан блок acceptance,
            # пишем acceptance.json и (если ERROR) — FAIL (хотя цикл прошёл).
            if [ -n "$acceptance_json" ] && [ "$acceptance_json" != "{}" ]; then
                acc_checked=1
                # Регистрация диктора, которая СКЛЕИЛАСЬ с чужим профилем, не
                # является регистрацией (живой прогон 35667281570, акт 2,
                # n204_boris_intro_long: «🔗 Speaker 'Борис' merged into
                # existing profile (id=dc417cef)» — Саша исчез из
                # speakers.db, а шаг был OK). Раньше это проверял отдельный
                # bash-блок ЗДЕСЬ, уже ПОСЛЕ строки
                # «ACCEPTANCE[…]: ✅ all checks passed» — вердикт шага
                # печатался двумя противоречащими строками. Issue #2846
                # перенёс склейку в check_acceptance (registration_failures в
                # e2e_tool_match.py) вместе с новой проверкой ОТКАЗА
                # регистрации: одна строка ACCEPTANCE на попытку, и она уже
                # учитывает исход регистрации. speaker_merges.log и подсказка
                # про register_match_threshold печатаются оттуда же.
                _acc_tag=""
                if [ "$retry_acceptance" -gt 0 ]; then
                    _acc_tag="попытка $((attempt_n + 1))/$((retry_acceptance + 1))"
                fi
                OUT_DIR="$OUT_DIR" STEP_LABEL="$label" \
                    check_acceptance "$label" "$acceptance_json" "$STEP_JUDGE_BEFORE" "$_acc_tag"
                if [ $? != 0 ]; then
                    step_ok=0
                    last_fail_what="${last_fail_what:+$last_fail_what+}acceptance"
                    _acc_prev_fail="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1], encoding="utf-8"))["reason"])' "$OUT_DIR/acceptance.json" 2>/dev/null || echo '?')"
                    acc_fail_history="${acc_fail_history:+$acc_fail_history | }${_acc_tag:-попытка 1}: ${_acc_prev_fail}"
                else
                    acc_ok_any=1
                    log "STEP ${label}: ✅ acceptance PASS${_acc_tag:+ (${_acc_tag})}"
                fi
            fi
            # Retry при FAIL patterns/acceptance (если разрешён сценарием)
            if [ "$step_ok" = "1" ]; then
                break
            fi
            if [ "$attempt_n" -ge "$retry_acceptance" ]; then
                break
            fi
            # issue #2902 — ретрай шага, который ИЗМЕНИЛ состояние робота,
            # проверяет уже другое (акт 2c n722, run 35912751803: попытка 1
            # зарегистрировала Бориса и задала переспрос, попытка 2 та же
            # реплика ушла ОТВЕТОМ на переспрос). Откатить регистрацию/вопрос
            # харнессу нечем (speakers.db общая с живыми людьми, ожидание
            # ответа — в памяти dialog_node), поэтому такой ретрай
            # запрещается по уликам в логе ЭТОЙ попытки: см.
            # retry_block_reason() в e2e_tool_match.py. Сбой самого разбора —
            # тоже запрет: «не доказано, что безопасно» не равно «безопасно».
            # #5002: улики ретрая -- только окно попытки, не ход следующего шага.
            _attempt_until="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%S.%NZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%S.%NZ)"
            _attempt_logs="$(fetch_step_window_logs "$STEP_BEFORE" "$_attempt_until")"
            if ! retry_blocked="$(NEXT_WRA="${next_when_robot_asked:-}" \
                PYTHONPATH="$SCRIPT_DIR_E2E${PYTHONPATH:+:$PYTHONPATH}" python3 -c '
import os, sys
from e2e_tool_match import retry_block_reason
sys.stdout.write(retry_block_reason(sys.stdin.read(), os.environ.get("NEXT_WRA", "")))
' <<< "$_attempt_logs")"; then
                retry_blocked="retry_block_reason() failed — state change not ruled out"
            fi
            if [ -n "$retry_blocked" ]; then
                log "STEP ${label}: ⛔ ретрай НЕ делаю — попытка $((attempt_n + 1)) изменила состояние робота: ${retry_blocked}. Повтор той же реплики проверял бы другое (issue #2902)."
                break
            fi
            attempt_n=$((attempt_n + 1))
            log "STEP ${label}: ❌ проверка не прошла — retry ${attempt_n}/${retry_acceptance}"
            sleep "$E2E_RETRY_PAUSE"
        done
        # issue #2809 — запоминаем РЕЧЬ РОБОТА за это окно шага для
        # when_robot_asked СЛЕДУЮЩЕГО шага. Делается ВСЕГДА (даже при
        # cycle_failed/step_skipped — тогда файл честно останется пустым,
        # это валидный сигнал "робот ничего не сказал"), поэтому стоит ДО
        # ветвления по cycle_failed/step_skipped/step_ok ниже.
        if [ -n "${LAST_STEP_SPEECH_FILE:-}" ]; then
            # #5002: речь шага для when_robot_asked -- до конца шага, не речь следующего.
            _speech_until="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%S.%NZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%S.%NZ)"
            _step_logs_for_speech="$(fetch_step_window_logs "${step_window_start:-$STEP_BEFORE}" "$_speech_until")"
            if PYTHONPATH="$SCRIPT_DIR_E2E${PYTHONPATH:+:$PYTHONPATH}" python3 -c '
import sys
from e2e_tool_match import robot_speech
sys.stdout.write(robot_speech(sys.stdin.read()))
' <<< "$_step_logs_for_speech" > "$LAST_STEP_SPEECH_FILE" 2>/dev/null; then
                :
            else
                : > "$LAST_STEP_SPEECH_FILE"
            fi
        fi
        if [ "$cycle_failed" = "1" ]; then
            continue
        fi
        if [ "$step_skipped" = "1" ]; then
            # ADR-0029 §2.3: SKIP — не pass, не fail. Не помечаем fail_kind
            # и не влияем на PASS aggregate. echo уже сделал run_step
            # ('E2E_STEP <label> SKIP wake-gate-cold-start').
            :
        elif [ "$step_ok" = "1" ]; then
            # issue #2846 — ретрай (retry_acceptance, 04d4ba2f6: LLM
            # недетерминирован) остаётся штатным: ПОСЛЕДНЯЯ попытка решает.
            # Но «OK» после проваленной попытки обязан это говорить сам, а не
            # прятаться за строкой ✅ под строкой ❌: итог — одна строка, и в
            # E2E_STEP уходит after_retry=N (статус по-прежнему OK, сводка
            # считает его как OK).
            # issue #3989 — то же про восстановление харнессом (E2E_RECOVER): «OK recovered_<вид>», не чистый OK;
            # сводка считает такие шаги отдельно (recovered=N).
            _recovered="${E2E_STEP_RECOVERED:+recovered_${E2E_STEP_RECOVERED}}"
            _wake_att="${E2E_STEP_WAKE_ATTEMPT:+ wake_attempt=${E2E_STEP_WAKE_ATTEMPT}/${E2E_WAKE_MAX_ATTEMPTS}}"
            _stt_att="${E2E_STEP_STT_ATTEMPT:+ stt_attempt=${E2E_STEP_STT_ATTEMPT}/${E2E_STT_MAX_ATTEMPTS}}"
            # Инъекция после звукового stt_replay (#4196): шаг прошёл, но не чистым PASS и не как stt_replay.
            # Команду вёз топик, а звуковой повтор перед ней был -- это видно в строке шага.
            _after_replay=""
            if [ "${E2E_STEP_RECOVERED:-}" = "stt_inject" ] && [ "${E2E_STEP_STT_REPLAYED:-}" = "1" ]; then
                _after_replay=" after_recover_stt_replay"
            fi
            [ -n "$_recovered" ] && log "STEP ${label}: итог — ✅ OK после восстановления харнессом (${E2E_STEP_RECOVERED}, см. E2E_RECOVER выше) — не чистый PASS (#3989)"
            if [ "$attempt_n" -gt 0 ]; then
                log "STEP ${label}: итог — ✅ OK с попытки $((attempt_n + 1))/$((retry_acceptance + 1)); прежние попытки провалились: ${acc_fail_history:-паттерны шага}"
                emit_step "${label} OK ${_recovered:+${_recovered} }after_retry=${attempt_n}${_after_replay}${_wake_att}${_stt_att}"
            else
                emit_step "${label} OK${_recovered:+ ${_recovered}}${_after_replay}${_wake_att}${_stt_att}"
            fi
        else
            PASS=0
            mark_fail_kind feature
            # Указываем на ТО, что реально провалилось на последней попытке.
            # Раньше текст всегда отправлял в acceptance.json — даже когда
            # провалились паттерны, а acceptance в том же прогоне прошёл, и
            # файл содержал «✅ all checks passed» (n306, run 35658231116).
            case "$last_fail_what" in
                patterns)   _where="паттерны шага (acceptance тут ни при чём)" ;;
                acceptance) _where="acceptance (см. $OUT_DIR/acceptance.json)" ;;
                *acceptance) _where="паттерны И acceptance (см. $OUT_DIR/acceptance.json)" ;;
                *)          _where="проверка шага (см. $OUT_DIR/acceptance.json)" ;;
            esac
            # Улики разъехались по попыткам: каждая подпроверка проходила хотя
            # бы раз, но ни разу вместе. Как правило это значит, что паттерн
            # шага ловит ОДНОРАЗОВЫЙ переход состояния (например
            # «[backlog] flushed to LLM») — на повторе его уже не будет,
            # и шаг не может пройти ни при каком числе ретраев.
            if [ "$pat_checked" = "1" ] && [ "$acc_checked" = "1" ] \
               && [ "$pat_ok_any" = "1" ] && [ "$acc_ok_any" = "1" ]; then
                log "STEP ${label}: ❌ улики разъехались по попыткам: паттерны проходили в одной попытке, acceptance — в другой, вместе ни разу."
                log "STEP ${label}: почти наверняка паттерн шага ловит ОДНОРАЗОВОЕ событие (напр. «[backlog] flushed to LLM»), которое на повторе не повторяется. Шаг как написан НЕ проверяем ретраем — это дефект СЦЕНАРИЯ, а не робота: либо убери retry_acceptance, либо перенеси одноразовый паттерн в отдельный шаг без ретрая."
                log "STEP ${label}: итог — ❌ FAIL, провалилось на последней попытке: ${_where}"
                emit_step "${label} FAIL retry_split_evidence"
            elif [ -n "$retry_blocked" ]; then
                # issue #2902 — одна строка итога, как у #2855: провал
                # попытки 1 и причина, по которой повтора не было.
                log "STEP ${label}: итог — ❌ FAIL на попытке $((attempt_n + 1))/$((retry_acceptance + 1)) — ${_where}; ретрай запрещён: ${retry_blocked}"
                emit_step "${label} FAIL retry_blocked_state_changed"
            else
                log "STEP ${label}: итог — ❌ FAIL, проверка не прошла после retry — ${_where}"
                emit_step "${label} FAIL"
            fi
        fi
    done < "$OUT_DIR/scenario_parsed.txt"

    # --- ADR-0029 §2.3: GATE-1 SKIP-логика ------------------------------------
    # Если все wake-gated steps были SKIP (cold-start не cleared), aggregate
    # GATE-1 не должен фейлить — это by-design поведение backlog-аккумулятора
    # (см. retro t_be491fba). Фиксируем это в $OUT_DIR/gate1_skip_reason.json
    # и выводим явный маркер E2E_GATE1_SKIP_WAKE_GATE для пост-валидатора.
    # bug(живой прогон 35665111906, 22.09.2026 — регресс, внесённый этой же
    # серией правок). Условие было `WAKE_GATE_CLEARED != 1`. Пока preflight
    # был мёртвым кодом, он ВСЕГДА уходил в else-ветку и форсил
    # WAKE_GATE_CLEARED=1, поэтому агрегатный GATE-1 выполнялся всегда. Как
    # только preflight заработал, scenario-ветка честно сообщила «cold-start
    # NOT cleared» — и агрегатный GATE-1 (ADR-0022, главный гард против
    # smoke-false-PASS) стал ПРОПУСКАТЬСЯ на каждом scenario-прогоне.
    # В логе акта 1 это видно как `E2E_GATE1_SKIP_WAKE_GATE` при 9/10 OK и
    # нулевом числе SKIP-шагов: оправдание применялось там, где оправдывать
    # было нечего.
    #
    # Честное правило: пропускать GATE-1 можно только если шаги РЕАЛЬНО были
    # пропущены из-за wake-gate. Ни одного такого шага — гейт обязан считаться.
    # Сам факт «гейт не прогрелся» ничего не оправдывает, если он никому не
    # помешал отыграться.
    if [ "${WAKE_GATE_SKIPPED_STEPS:-0}" -gt 0 ] && [ -n "${SCENARIO_FILE:-}" ]; then
        printf '{\n  "skip_reason": "wake-gate cold-start not cleared",\n  "skipped_steps": %s,\n  "preflight_artifact": "wake_gate_preflight.json",\n  "scenarios_steps_classified": "wake-gated steps SKIP by design (backlog-accumulator design)",\n  "retro": "t_be491fba (cold-start wake-gate misdiagnosis)"\n}\n' \
            "${WAKE_GATE_SKIPPED_STEPS:-0}" > "$OUT_DIR/gate1_skip_reason.json"
        log "GATE-1: ⏭ SKIP — ${WAKE_GATE_SKIPPED_STEPS} шаг(ов) пропущено по wake-gate cold-start (см. wake_gate_preflight.json)"
        echo "E2E_GATE1_SKIP_WAKE_GATE"
    else
        # --- ADR-0022 GATE-1: top-level aggregate acceptance check -----------
        # Если --scenario задан и acceptance.json найден, прогоняем aggregate
        # проверку: каждый expected_tool_calls должен быть вызван хотя бы раз
        # за весь прогон (в логах docker voice-assistant); ни один из
        # must_not_call не должен быть вызван. Пишет $OUT_DIR/acceptance.json
        # с verdict. Если verdict == FAIL → PASS=0.
        if [ -n "$ACCEPTANCE_FILE" ] && [ -f "$ACCEPTANCE_FILE" ]; then
            check_gate1_aggregate "$ACCEPTANCE_FILE" "${E2E_RUN_BEFORE:-$(date -u +%Y-%m-%dT%H:%M:%SZ)}"
            if [ $? != 0 ]; then
                PASS=0
                # feature честен только если робот ХОТЬ РАЗ ответил: «ответил, но не
                # сделал нужный вызов». Ноль подтверждённых циклов -- робот молчал, и
                # ноль вызовов тулов есть следствие молчания, а не отдельная находка.
                # Иначе вид no_reaction (его уже поставили упавшие шаги) перекрашивается
                # в feature, маркер акта врёт «E2E_FEATURE_FAIL», и гард марафона
                # (run_night_marathon.sh, STOP_ON_FOUNDATION_FAIL) не останавливает акт,
                # который не ответил ни на один шаг (run 44963710006, 10/10
                # cycle_unconfirmed_after_accept).
                if [ "${E2E_CONFIRMED_CYCLES:-0}" -gt 0 ]; then
                    mark_fail_kind feature
                    log "GATE-1: ❌ aggregate acceptance FAIL (см. $OUT_DIR/acceptance.json)"
                    echo "E2E_GATE1_FAIL"
                else
                    log "GATE-1: ❌ aggregate acceptance FAIL, но подтверждённых циклов 0 -- это молчание, не фича: вид не повышаю до feature (см. $OUT_DIR/acceptance.json)"
                    echo "E2E_GATE1_FAIL_NO_CYCLE"
                fi
            else
                log "GATE-1: ✅ aggregate acceptance PASS"
                echo "E2E_GATE1_OK"
            fi
        fi
    fi
else
    STEP_BEFORE="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%SZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%SZ)"
    # single-text mode: classify expect (auto-detect wake-prefix → wake-gated)
    single_expect="$(classify_step_expect "" "$TEXT")"
    run_step "$TEXT" "${VOICE:-$YANDEX_TTS_VOICE}" "single" "$single_expect"
    rc=$?
    # Пишем transcript для single-режима
    parse_transcript "single" "$STEP_BEFORE" "$TEXT"
    # ADR-0029 §2.3: rc=3 = SKIP wake-gate-cold-start. Single mode
    # bypass'ит preflight (см. выше — WAKE_GATE_CLEARED=1 для single),
    # но классификация expect может сработать (если юзер дал wake-текст
    # через --text). Защита: rc=3 в single mode = wake-gate flake, FAIL.
    if [ "$rc" = "3" ]; then
        PASS=0
        log "single: wake-gated SKIP — это flake для single-text, помечаем как no_reaction"
        mark_fail_kind no_reaction
        emit_step "single FAIL no_reaction (wake-gated SKIP)"
    elif [ "$rc" != "0" ]; then PASS=0; emit_step "single FAIL"; else emit_step "single OK"; fi
    # Дополнительные паттерны (--patterns "a,b,c") — проверяем после цикла
    if [ "$rc" = "0" ] && [ -n "$PATTERNS" ]; then
        log "single: проверка паттернов: $PATTERNS"
        IFS=',' read -r -a pat_arr <<< "$PATTERNS"
        check_patterns "$STEP_BEFORE" "${pat_arr[@]}"
        if [ $? != 0 ]; then
            PASS=0; mark_fail_kind feature; emit_step "single FAIL patterns"
        else
            emit_step "single OK patterns"
        fi
    fi
fi

# --- финальные артефакты (audio/baseline, запускаются после ВСЕХ шагов) ---
# Берём voice_text последнего шага (или single) для baseline.
FINAL_VOICE_TEXT=""
if [ -n "$SCENARIO_FILE" ]; then
    FINAL_VOICE_TEXT="$(python3 -c 'import json; print(json.load(open(sys.argv[1]))["steps"][-1].get("text",""))' "$SCENARIO_FILE" 2>/dev/null || echo '')"
else
    FINAL_VOICE_TEXT="$TEXT"
fi
# Запись ОБЯЗАНА быть сконвертирована до замеров: audio_metrics/baseline_diff
# читают $OUT_DIR/recording.wav, а создаёт его stop_recording, который висит на
# `trap ... EXIT` — то есть отрабатывал ПОЗЖЕ. В итоге в каждом прогоне (в том
# числе зелёном 34928781542) оба артефакта содержали ровно это:
#     {"error":"recording.wav not found"}
# при том что сам recording.wav лежал рядом в архиве. Единственная в проекте
# метрика качества звука не посчиталась ни разу. stop_recording идемпотентен
# (ранний выход при пустом REC_PID), так что trap ниже остаётся как страховка.
stop_recording
write_artifacts_audio "$FINAL_VOICE_TEXT"
write_summary

if [ "$PASS" = "1" ]; then
    echo "E2E_VERDICT PASS"
    echo "E2E_REACTION_OK"    # маркер для пост-валидатора (в stdout → e2e_atomic_out.log)
    ensure_outdir
    echo "PASS" > "$OUT_DIR/verdict.txt"
    # Issue #1196 L2: после голосового e2e проверяем эхо в Telegram
    # (telegram_node получил ответ dialog_node). Полуавтомат: включается
    # флагом --check-tg-echo (RUN_NOW / ручной прогон). Не фейлит вердикт —
    # голосовой e2e не обязан слать сообщения в чат; эхо-проверка ловит
    # разрыв диалог↔бот как диагностика.
    if [ "$CHECK_TG_ECHO" = "1" ]; then
        TG_ECHO_BEFORE="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%SZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%SZ)"
        check_telegram_echo "$TG_ECHO_BEFORE"
        TG_ECHO_RC=$?
        if [ "$TG_ECHO_RC" = "0" ]; then
            echo "E2E_TG_ECHO OK"
        elif [ "$TG_ECHO_RC" = "2" ]; then
            echo "E2E_TG_ECHO SKIP"
        else
            echo "E2E_TG_ECHO NO_ECHO"
        fi
    fi
    # Issue #1135/#1138: маркер для пост-валидатора в L-E2E Voice Test.yml.
    # ВАЖНО (ретро 12.08 t_4e592534): ``docker exec bash -c 'echo ...'`` БЕЗ
    # перенаправления НЕ попадает в ``docker logs`` (json-file драйвер пишет
    # только stdout PID 1 контейнера; вывод docker exec идёт в exec-сессию,
    # не в лог). Эмпирически: 0 вхождений. Рабочий способ — писать в
    # ``/proc/1/fd/1`` (stdout PID 1): ``docker logs`` его видит (проверено).
    # Сам маркер дублируется в stdout харнесса (E2E_REACTION_OK выше) — это
    # основной канал для валидатора (e2e_atomic_out.log).
    ${ROBOT_SSH} \
        "docker exec voice-assistant bash -c 'echo E2E_REACTION_OK > /proc/1/fd/1'" \
        >/dev/null 2>&1 || true
else
    echo "E2E_VERDICT FAIL"
    # Маркер ПРИЧИНЫ отказа (для пост-валидатора и detect_fail_kind):
    #   E2E_FEATURE_FAIL — робот ответил, но фича-ассерт (patterns/
    #                      acceptance/GATE-1) не выполнен → баг кода
    #   E2E_LLM_ERROR    — LLM/TTS вернул ошибку (не квота/fallback)
    #   E2E_INFRA_FAIL   — синтез упал / реплика scenario_too_long (инфра/сценарий, не робот)
    #   E2E_STAND_FAIL   — PulseAudio стенда: фраза не сыграна / сервер звука недоступен (#4608)
    #   E2E_NO_REACTION  — робот не ответил (дефолт, самый слабый сигнал)
    fail_marker=""
    case "${E2E_FAIL_KIND:-no_reaction}" in
        feature)    fail_marker="E2E_FEATURE_FAIL" ;;
        llm_error)  fail_marker="E2E_LLM_ERROR" ;;
        infra)      fail_marker="E2E_INFRA_FAIL" ;;   # #4077: scenario_too_long / vad_rejected
        synth)      fail_marker="E2E_INFRA_FAIL" ;;
        stand)      fail_marker="E2E_STAND_FAIL" ;;   # #4608: PulseAudio стенда, робот не судился
        *)          fail_marker="E2E_NO_REACTION" ;;
    esac
    echo "$fail_marker"
    ensure_outdir
    echo "FAIL" > "$OUT_DIR/verdict.txt"
    ${ROBOT_SSH} \
        "docker exec voice-assistant bash -c 'echo ${fail_marker} > /proc/1/fd/1'" \
        >/dev/null 2>&1 || true
fi
echo "E2E_ARTIFACTS $OUT_DIR"
exit $([ "$PASS" = "1" ] && echo 0 || echo 1)