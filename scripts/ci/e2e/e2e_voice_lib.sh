#!/usr/bin/env bash
# BUG-B (t_f0612a43) — общие helper'ы для e2e voice-скриптов.
#
# Этот файл source'ится и из основного harness (scripts/ci/e2e/
# e2e_voice_test.sh), и из unit-тестов (scripts/testing/test_e2e_voice_*).
# НЕ выполняет ничего, кроме определения функций — никакого main flow,
# никакого чтения ENV.
#
# Добавляй сюда только pure-функции (без side-effects).

# safe_label() — транслитерация + ASCII slug для использования в именах файлов.
# Использование: имя wav файла строится из ${label}, и если label содержит
# кириллицу/запятые/знаки вопроса — имя становится невалидным для shell
# (pathname expansion ломает '?', heredoc-Python synth_yandex путает аргументы).
# До фикса (см. git log BUG-B t_f0612a43) synth_yandex падал с YANDEX_EMPTY
# / permission denied и шаг помечался FAIL synth без реального запуска.
#
# Примеры:
#   safe_label "ml01_generate_romantic"             → "ml01_generate_romantic"
#   safe_label "Робот, что в библиотеке?"           → "robot_chto_v_biblioteke"
#   safe_label "Робот, сохрани этот трек для Ивана." → "robot_sokhrani_etot_trek_dlya_ivana"
#   safe_label "  ml/03:search-rain?  "              → "ml_03_search_rain"
safe_label() {
    # $1=label. Печатает ASCII-slug в stdout.
    python3 - "$1" <<'PY'
import sys, re
label = sys.argv[1]
# Транслитерация (все буквы → lowercase, чтобы slug был каноническим).
# Строчные: а→a, б→b, ... Заглавные: А→a, Б→b, ... (тот же lowercase выход).
TRANS = {
    "а":"a","б":"b","в":"v","г":"g","д":"d","е":"e","ё":"yo","ж":"zh","з":"z",
    "и":"i","й":"y","к":"k","л":"l","м":"m","н":"n","о":"o","п":"p","р":"r",
    "с":"s","т":"t","у":"u","ф":"f","х":"kh","ц":"ts","ч":"ch","ш":"sh","щ":"shch",
    "ъ":"" , "ы":"y","ь":"","э":"e","ю":"yu","я":"ya",
    "А":"a","Б":"b","В":"v","Г":"g","Д":"d","Е":"e","Ё":"yo","Ж":"zh","З":"z",
    "И":"i","Й":"y","К":"k","Л":"l","М":"m","Н":"n","О":"o","П":"p","Р":"r",
    "С":"s","Т":"t","У":"u","Ф":"f","Х":"kh","Ц":"ts","Ч":"ch","Ш":"sh","Щ":"shch",
    "Ъ":"" , "Ы":"y","Ь":"","Э":"e","Ю":"yu","Я":"ya",
    " ": "_", ",": "_", ".": "", "?": "", "!": "", ";": "", ":": "",
    "«": "", "»": "", "—": "-", "–": "-", "/": "_", "\\": "_",
    "(": "", ")": "", "[": "", "]": "", "{": "", "}": "",
    '"': "", "'": "", "`": "", "&": "and", "@": "at", "#": "", "%": "", "*": "",
}
slug = "".join(TRANS.get(c, c) for c in label).lower()
slug = re.sub(r"[^a-z0-9_\-]", "_", slug)
slug = re.sub(r"_+", "_", slug).strip("_")
slug = slug[:80] or "step"
print(slug)
PY
}

# wake_voice PROVIDER -- голос одиночного вейк-слова (synth_command, e2e_events.is_bare_wake): РУССКИЙ, не каст.
# Не метка в map_tts_voice: это не человек каста, таблицу каста (и её разбор в тестах каталога) не трогаем.
# MiniMax: Russian_ReliableMan -- единственный русский голос с замером вейка на живом канале (19/22, 86 %,
# docs/dialog/role_voices_biometrics_2026-10-23.md) и голос по умолчанию в map_tts_voice. Yandex не измерен.
wake_voice() {
    case "$1" in
        yandex) printf 'anton' ;;
        silero) printf 'aidar' ;;
        minimax) printf 'Russian_ReliableMan' ;;
        *) printf 'anton' ;;
    esac
}

# eq_filter [VOICE] — фильтр ffmpeg для реплики перед колонкой: highpass, громкость, лимитер (клиппинг-фикс 514e7e87) и 1.5 с
# тишины спереди (adelay; модель окна VAD -- test_e2e_scenario_playable.sh).
#
# E2E_VOICE_DB — на сколько дБ иначе обычного марафона говорит команда, 0 или пусто — как всегда. Как всегда — это во весь голос
# в упор: в микрофонах робота на 48 дБ громче его собственного шума. Люди так не говорят, и марафон был зелёным, пока робот не
# слышал обычного голоса вовсе (#7419, docs/dialog/far_speech.md). -44 — обычный голос в двух шагах.
eq_filter() {  # $1=голос сценария (необязательный)
    local louder="volume=3.0" quieter=""
    case "${1:-}" in
        # #4693: живой A/B/C — только шёпот Валеры получает измеренные +12 dB перед limiter; другие голоса не меняются.
        filipp|kostya) louder="volume=3.0,volume=12dB" ;;
    esac
    case "${E2E_VOICE_DB:-0}" in
        0) ;;
        *) quieter=",volume=${E2E_VOICE_DB}dB" ;;
    esac
    printf 'highpass=f=100,%s,alimiter=limit=0.98%s,adelay=1500|all=1' "$louder" "$quieter"
}

# map_tts_voice() — голос сценария → голос выбранного TTS-провайдера.
#
# Сценарии (.github/e2e/scenarios/*.json) называют голоса ПО-ЯНДЕКСОВСКИ
# ("anton"/"ermil"/"zahar"/"filipp") — это исторический контракт, менять
# его в 250+ шагах нельзя. Когда команда синтезируется не Yandex'ом
# (E2E_TTS_PROVIDER=silero|minimax, см. e2e_voice_test.sh), имя голоса надо
# перевести в каталог целевого провайдера, иначе провайдер молча возьмёт
# свой дефолт и ВСЕ шаги зазвучат одним голосом.
#
# Почему это важно именно для e2e: act2/act3 night-marathon проверяют
# диаризацию (speaker_tag A vs B) — там в одном сценарии живут все четыре
# яндексовских голоса, и они ОБЯЗАНЫ остаться четырьмя разными голосами
# после перевода.
#
# ИЗМЕРЕНО 22.09.2026 (до этого таблица утверждала «гарантированно
# различимые», не имея ни одного замера, — и это было неправдой).
# Методика и сырые данные: scripts/e2e/measure_tts_voice_distinctness.py,
# evidence/tts-voice-distinctness-2026-09-22/. «Различимы» = max-cos
# resemblyzer-эмбеддингов НИЖЕ порога опознания IDENTIFY_THRESHOLD=0.72
# (порог слияния профилей REGISTER_MATCH_THRESHOLD=0.75 — см.
# src/rob_box_voice/rob_box_voice/utils/speaker_embeddings.py). Для
# ориентира: один и тот же голос на двух разных фразах даёт 0.95-0.98.
#
#   minimax, СТАРАЯ таблица: anton/ermil = 0.739, ermil/filipp = 0.810 —
#     НЕ различимы. На живом роботе та же пара anton/ermil дала 0.846
#     (микрофонный канал поднимает косинус), и акт 2 склеил Сашу с Борисом
#     в один профиль — run 35667281570.
#   minimax, таблица 22.09: худшая пара 0.684, anton/ermil = 0.527 (но ermil и zahar
#     оба женские: Гриша ≈ Борис, n210). Таблица ниже — от 23.10, см. #3931.
#   silero, СТАРАЯ таблица: zahar/filipp (baya/xenia) = 0.722 — ровно на
#     границе, baya/kseniya = 0.788. Ниже baya отдан alena, а zahar получил
#     kseniya: худшая пара 0.678 (anton/ermil = aidar/eugene).
#   yandex — НЕ ИЗМЕРЕН: ключ на роботе отвечает PERMISSION_DENIED (та же
#     архивная папка, из-за которой падает synth_yandex). Мерить, когда
#     ключ починят: measure_tts_voice_distinctness.py --provider yandex.
#
# Подкрутку питча/темпа как ЗАМЕНУ смены голоса проверили и отклонили (22.09):
# фиксированный сдвиг питча разводит эмбеддинги (anton[+6] vs ermil: 0.70 → 0.42,
# intra-voice не страдает), но ломает распознавание: vosk на тех же файлах даёт
# WER 0.79 при pitch=-6 и 0.26 при pitch=+3 против 0.05-0.16 без сдвига.
# 23.10 (#3931) питч/темп возвращали («голоса далеко друг от друга, как у реальных людей»):
# питч +5/темп 1.2 у Бориса, -5/0.85 у Гриши. Замер на ЖИВОМ канале (катана -> воздух ->
# ReSpeaker -> Yandex STT + resemblyzer, 254 проигрыша) это опроверг:
#   * вейк «Робот» терялся: RMc 6/8, BTc 3/8 (62% потерь), HCc 6/8 против 16-19 из 18-22 без просодии;
#   * разводит питч не голоса, а регистр: cos между голосами одного регистра 0.8-0.9 при любом
#     питче/темпе/сдвиге формант (ReliableMan с формантами +-20% к себе же 0.84-0.91).
# Итог 23.10: просодия снята (0 / 1.0), остался питч +2 у Бориса. Саша/Гриша/Валера на Russian_* - один
# низкий мужской регистр, между собой 0.9: РОБОТ ИХ НЕ РАЗЛИЧАЕТ (docs/dialog/role_voices_biometrics_2026-10-23.md).
#
# 26.10 (#3992, решение Шифу: «голоса разнесены по эмбеддингам далеко, чтоб он не путался»; вариант Б - Гриша и
# Валера другого регистра): подбор по ЖИВОМУ каналу (колонка katana -> воздух -> ReSpeaker -> resemblyzer) среди
# 332 системных голосов MiniMax (русских 8, но речь на русском тянет любой голос: STT понимает) и Yandex/Silero.
# Выбор - четыре голоса из НЕрусского каталога MiniMax, читающие русский текст; отчёт, матрицы, команды:
# docs/dialog/role_voices_biometrics_2026-10-26.md, evidence/role-voices-live-2026-10-26/.
#   Саша   anton          English_Jovialman                  мужской, вейк 21/21
#   Борис  ermil/madirus  English_WiseScholar                мужской, вейк 18/21
#   Гриша  zahar          Chinese (Mandarin)_Gentle_Senior   ЖЕНСКИЙ (пожилой), вейк 20/21
#   Валера filipp/kostya  English_Whispering_girl            ЖЕНСКИЙ (шёпот), вейк 17/21; реплики Валеры без «Робот,»
# К чужим по записям (макс / p95 / доля пар выше порога опознания 0.72): худшая Саша-Борис 0.76 / 0.70 / 2.7%,
# остальные 0.66-0.74 / 0.61-0.69 / 0-0.8%; свой к своей мин 0.79-0.92. Критерий «макс < 0.72» СТРОГО не достигнут
# (0.74-0.76 у трёх пар), по p95 и по решению самого speaker_id (4 профиля, 0 склеек на 28 фразах) - да.
# Yandex и Silero на этом канале дают те же 0.8-0.9 внутри мужского/женского регистра: четвёрку не собирают.
# Гендер: у Гриши и Валеры теперь женские голоса - реплики в сценариях обязаны быть в женском роде.
#
# Каталоги-источники — rob_box_dialog_host/tts_voice_registry.py пакета ядра (krikz/rob_box_dialog_core)
# (PROVIDER_VOICES). Голос, который уже native для провайдера, не трогаем:
# так можно задать --voice aidar / --voice Russian_CrazyQueen напрямую.
#
# Примеры:
#   map_tts_voice yandex  anton  → anton
#   map_tts_voice silero  anton  → aidar
#   map_tts_voice silero  zahar  → kseniya
#   map_tts_voice minimax ermil  → English_WiseScholar:0:1.0       (voice:pitch:speed)
#   map_tts_voice silero  aidar  → aidar      (уже native)
#   map_tts_voice silero  ""     → aidar      (дефолт провайдера)
map_tts_voice() {
    # $1=provider $2=voice. Печатает голос провайдера в stdout.
    local provider="$1" voice="$2"
    case "$provider" in
        yandex)
            # Yandex — исходный каталог сценариев, перевод не нужен.
            printf '%s' "${voice:-anton}"
            return 0
            ;;
        silero)
            case "$voice" in
                aidar|baya|kseniya|xenia|eugene) printf '%s' "$voice"; return 0 ;;
                anton|kostya|"")                 printf 'aidar' ;;
                ermil|madirus)                   printf 'eugene' ;;
                zahar|arina)                     printf 'kseniya' ;;
                filipp|jane)                     printf 'xenia' ;;
                alena)                           printf 'baya' ;;
                omazh|rush)                      printf 'xenia' ;;
                *)                               printf 'aidar' ;;
            esac
            return 0
            ;;
        minimax)
            case "$voice" in
                Russian_*|male-qn-qingse|female-shaonv) printf '%s' "$voice"; return 0 ;;
                # voice:pitch:speed (#3931). Роли разнесены не только голосом, но и
                # питчем/темпом, как разные люди. Ровно эту строку получают
                # synth_minimax (разбирает) и ключ кэша (хранит): смена питча/темпа
                # не вернёт старые wav. Замер: docs/dialog/role_voices_biometrics_2026-10-23.md
                # Живой канал (колонка -> ReSpeaker), 23.10, #3931: по всем MiniMax cos между
                # голосами одного регистра 0.8-0.9 (питч/темп/сдвиг формант не разводят), между
                # низким мужским и высоким 0.65-0.75. Вейк «Робот» без просодии теряется в 10-15%
                # фраз, с питчем +5/темпом 1.2 - в 38-62%. Поэтому просодия снята (питч +2 у Бориса жил до 26.10).
                # Каст 26.10 (#3992), живой канал; ПРОСОДИЯ 0/1.0 (питч/темп не разводят, а вейк ломают).
                anton|"")        printf 'English_Jovialman:0:1.0' ;;                 # Саша: мужской (вейк 21/21)
                ermil|madirus)   printf 'English_WiseScholar:0:1.0' ;;               # Борис: мужской (вейк 18/21; к Саше макс 0.76, p95 0.70)
                zahar)           printf 'Chinese (Mandarin)_Gentle_Senior:0:1.0' ;;  # Гриша: ЖЕНСКИЙ пожилой (вейк 20/21)
                filipp|kostya)   printf 'English_Whispering_girl:0:1.0' ;;           # Валера: ЖЕНСКИЙ шёпот (вейк 17/21; его реплики без «Робот,»)
                # Запасной: Portuguese_StrictBoss (женский; к ролям макс 0.69-0.73, n=6, ВЕЙК НЕ МЕРИЛИ). Второго запасного нет:
                # presenter_female и Russian_PessimisticGirl (старые запасные: arina/rita) к Грише 0.82-0.84, а ko_ConsiderateSenior
                # к Борису 0.83. Имя rita поэтому уходит в голос по умолчанию (ниже), а не в голос, который склеится с Гришей.
                arina)           printf 'Portuguese_StrictBoss:0:1.0' ;;
                alena)           printf 'Russian_BrightHeroine' ;;
                jane)            printf 'Russian_AmbitiousWoman' ;;
                omazh|rush)      printf 'Russian_CrazyQueen' ;;
                *)               printf 'Russian_ReliableMan' ;;
            esac
            return 0
            ;;
        *)
            printf '%s' "$voice"
            return 0
            ;;
    esac
}

# observe_step() — advisory health snapshot робота (issue #2313).
#
# Утеряна при разрешении конфликта в мёрже ace46a372 ("Merge branch
# 'restore/develop' into develop"): та же правка оставила ДВЕ копии
# map_tts_voice и не оставила ни одной observe_step. Харнесс звал её на
# e2e_voice_test.sh:1788 и каждый прогон падал на
# `line 1788: observe_step: command not found` (run 35658231116) —
# health_snapshot.json оставался пустым. Регресс закрыт тестом
# scripts/testing/test_e2e_lib_contract.sh (все функции, которые харнесс
# зовёт из либы, обязаны быть определены после source).
#
# Контракт (scripts/testing/test_e2e_health_probe.sh): всегда печатает
# валидный JSON с полями step/probe_rc/hz/raw и ВСЕГДА возвращает 0 —
# проба advisory и не имеет права влиять на PASS/FAIL прогона.
#
# Частоту /scan и /odom меряет команда В КОНТЕЙНЕРЕ voice-assistant: на хосте
# платы команды ros2 нет (см. robot_ros в e2e_voice_test.sh, #2763). До
# 12.12.2026 проба звала `timeout 8 ros2 topic hz` на хосте: rc=127 и ни одной
# частоты за всё время (запуск 48901399348, health_snapshot.json: «timeout:
# failed to run command 'ros2'»). Срок считает /ros_scripts/ros_tool.sh -t
# (SIGINT, #5242): `timeout N ros2 topic hz` в контейнере узел CLI не
# останавливает — он остаётся жить после выхода docker exec. Обе темы меряются
# разом, строки помечены «hz <тема>:» — старт прогона ждёт один срок
# (E2E_HEALTH_HZ_SEC, по умолчанию 8 с), а не два.
# Поле hz — последняя «average rate» по теме. Темы без замера в нём нет
# (ADR-0018: нет данных — нет ключа); смотреть тогда raw. Поле hz_from — откуда
# мерили: контейнер платы харнесса видит /scan и /odom через роутеры zenoh двух
# плат, и при занятом линке частота у него ниже, чем на Main Pi.
observe_step() {
    local step="${1:-functional}" output rc=0 hz_sec="${E2E_HEALTH_HZ_SEC:-8}" hz_probe
    # Скрипт для оболочки КОНТЕЙНЕРА. Одинарных кавычек в нём быть не должно: ими он обёрнут для оболочки платы.
    hz_probe="for topic in /scan /odom; do PYTHONUNBUFFERED=1 /ros_scripts/ros_tool.sh -t ${hz_sec} ros2 topic hz \$topic --window 3 2>&1 | sed \"s|^|hz \$topic: |\" & done; wait"
    output="$(${ROBOT_SSH:-true} "docker ps --format '{{.Names}}|{{.Status}}'" 2>&1; \
        ${ROBOT_SSH:-true} "docker exec voice-assistant bash -c '${hz_probe}'" 2>&1)" || rc=$?
    python3 - "$step" "$rc" "$output" <<'PY2'
import json, re, sys
step, rc, raw = sys.argv[1], int(sys.argv[2]), sys.argv[3]
hz = {topic: float(rate) for topic, rate in re.findall(r"^hz (\S+): average rate: ([0-9.]+)", raw, flags=re.M)}
snapshot = {"step": step, "probe_rc": rc, "hz": hz, "hz_from": "voice-assistant", "raw": raw[-12000:]}
print(json.dumps(snapshot, ensure_ascii=False, indent=2))
PY2
    return 0
}

# --- issue #2809/#2824 — единая точка разбора scenario.json в TSV ---------
#
# ОБЕ стороны — главный scenario-цикл (e2e_voice_test.sh) И регресс-тест
# (scripts/testing/test_e2e_scenario_tsv_row.sh) — обязаны читать РОВНО
# ЭТОТ код, не копии. Issue #2824: регресс-тест #2823 проверял python-
# парсер и bash `while read` по отдельности (каждый своей копией), и не
# поймал баг, который жил ИМЕННО НА ГРАНИЦЕ между ними: python печатал
# корректный TSV, bash `read` его коверкал. Общий источник истины делает
# такой класс регрессов невозможным — тест ФИЗИЧЕСКИ не может разойтись
# с тем, что реально исполняется в прогоне.
#
# E2E_SCENARIO_ROW_READ — команда `read`, разбирающая одну строку TSV на
# именованные переменные. Вызывается через
# `IFS=$'\x1f' eval "$E2E_SCENARIO_ROW_READ"` (не напрямую `read ...` —
# eval нужен, чтобы этот файл оставался единственным местом, где
# перечислены имена полей; изменить список — значит поменять одну строку
# здесь, а не грепать все места, где он продублирован).
# issue #2902 — next_when_robot_asked: when_robot_asked СЛЕДУЮЩЕГО шага. Если
# речь проваленной попытки уже совпала с ним, робот задал вопрос, на который
# отвечает следующий шаг, и повтор этой реплики проверял бы другое — ретрай
# запрещается (retry_block_reason в e2e_tool_match.py).
# issue #5030 — pattern_grace_sec: секунды ожидания поздней строки паттерна
# после конца хода шага. Поле ПОСЛЕДНЕЕ: разделитель \x1f сохраняет позиции,
# прежние поля не сдвигаются. Старый TSV без поля читается как грейс 0.
E2E_SCENARIO_ROW_READ='read -r idx label text voice patterns_json acceptance_json expect_raw retry_acceptance when_robot_asked required_question sleep_before_sec next_when_robot_asked barge_in_json next_barge_in_json silent_ok pattern_grace_sec'

# parse_scenario_to_tsv() — читает scenario.json, пишет TSV-подобный файл
# (на самом деле \x1f-separated, не таб — см. ниже) с одной строкой на шаг,
# в порядке полей E2E_SCENARIO_ROW_READ. $1=scenario_file $2=out_file.
#
# issue #2824 (регресс от #2809, живой прогон 35851587044, develop
# b2f5560e5): разделитель \t НЕЛЬЗЯ использовать с bash `read` — \t
# относится к "IFS whitespace" НЕЗАВИСИМО от того, что реально записано в
# IFS. Даже `IFS=$'\t' read` схлопывает подряд идущие табы и стрижёт
# пустые поля по краям — так же, как обычный $IFS по умолчанию (пробел/
# таб/перевод строки). У шага БЕЗ when_robot_asked это поле пустое ('') —
# на выходе python оно просто исчезает из строки, все поля ПОСЛЕ него
# сдвигаются на одну позицию: в required_question приезжает то, что
# должно быть в sleep_before_sec, а сам when_robot_asked получает "0"
# (сдвинутое required_question). Непустой ("0") when_robot_asked не
# матчит речь предыдущего шага — ВСЕ обычные шаги без этого поля уходили
# в SKIP robot_did_not_ask (прогон 35851587044: steps=0/19, ни одна
# реплика не проиграна — сломан был КАЖДЫЙ сценарий, не только новый акт).
#
# \x1f (ASCII Unit Separator) — не whitespace для bash ни при каких
# обстоятельствах, пустые поля (в том числе подряд/по краям) сохраняются
# позиционно (проверено вручную: `printf 'a\x1f\x1f\x1fb\x1fc\n' |
# { IFS=$'\x1f' read -r a b c d e; ...}` даёт a=a b='' c='' d=b e=c —
# именно то поведение, которого ждали от \t и не получили). Значения
# JSON-полей (patterns_json/acceptance_json) экранированы json.dumps
# (control-байты <0x20 всегда \uXXXX), поэтому литеральный 0x1f туда
# никогда не просочится — разделитель не может столкнуться с данными.
parse_scenario_to_tsv() {  # $1=scenario_file $2=out_file
    local scenario_file="$1" out_file="$2"
    python3 - "$scenario_file" <<'PY' > "$out_file"
import json, sys
# Windows dev-машины: sys.stdout по умолчанию транслирует \n -> \r\n в
# текстовом режиме (Linux CI-раннер этого не делает). \r в последнем поле
# ломает сравнение строк в bash ("0.0" != "0.0\r") -- держим вывод
# бинарно-предсказуемым на обеих платформах.
try:
    sys.stdout.reconfigure(newline="\n")
except Exception:
    pass
FS = "\x1f"


def norm_barge(raw):
    """barge_in шага -> компактный JSON {after,n,delay_sec} или '' (поля нет). Неизвестный after
    остаётся как есть: run_step назовёт его ошибкой сценария, а не подменит молча."""
    if not isinstance(raw, dict):
        return ''
    try:
        n = max(1, int(raw.get('n', 1) or 1))
    except (TypeError, ValueError):
        n = 1
    try:
        delay = max(0.0, float(raw.get('delay_sec', 0) or 0))
    except (TypeError, ValueError):
        delay = 0.0
    after = str(raw.get('after') or 'speech_started')
    return json.dumps({'after': after, 'n': n, 'delay_sec': delay}, ensure_ascii=False, separators=(',', ':'))


sc = json.load(open(sys.argv[1], encoding="utf-8"))
steps = sc.get("steps", [])
for i, s in enumerate(steps):
    pats = s.get('patterns', [])
    acc = s.get('acceptance', {})
    exp = s.get('expect', 'cycle')
    retry = s.get('retry_acceptance', 0)
    try:
        retry = int(retry or 0)
    except (TypeError, ValueError):
        retry = 0
    # issue #2824 -- sanitize against the field separator itself (defense
    # in depth: json.dumps already escapes it, but when_robot_asked is a
    # raw scenario-author string, not JSON-encoded on this line).
    when_asked = str(s.get('when_robot_asked') or '').replace(FS, ' ').replace('\n', ' ')
    required_q = 1 if s.get('required_question') else 0
    try:
        sleep_before = float(s.get('sleep_before_sec', 0) or 0)
    except (TypeError, ValueError):
        sleep_before = 0.0
    nxt = steps[i + 1] if i + 1 < len(steps) and isinstance(steps[i + 1], dict) else {}
    next_asked = str(nxt.get('when_robot_asked') or '').replace(FS, ' ').replace('\n', ' ')
    # issue #3857 -- barge_in: намеренное перебивание (JSON after/n/delay_sec). next_barge_in_json --
    # то же у СЛЕДУЮЩЕГО шага: предыдущий шаг ждёт не конца ответа, а якоря перебивания.
    # silent_ok -- ход без речи допустим (Tier-1 new_session: llm_calls=0, речи нет).
    barge = norm_barge(s.get('barge_in'))
    next_barge = norm_barge(nxt.get('barge_in'))
    silent_ok = 1 if (s.get('silent_ok') or exp == 'silent_ok') else 0
    # #5030: pattern_grace_sec -- сколько секунд ПОСЛЕ конца хода шага паттерн
    # ещё может прийти (поздняя строка восприятия, n751: speaker_id печатает
    # Speaker на 16 с позже, чем STT-цикл закрылся). 0 -- прежнее поведение:
    # окно паттернов закрывается в момент проверки. Кривое значение -- 0,
    # не тихий грейс: ждать не то, что написал автор, хуже, чем не ждать.
    try:
        grace = float(s.get('pattern_grace_sec', 0) or 0)
    except (TypeError, ValueError):
        grace = 0.0
    if grace < 0:
        grace = 0.0
    fields = [str(i), s.get('label', f's{i+1}'), s.get('text', ''), s.get('voice', 'anton'),
              json.dumps(pats), json.dumps(acc, ensure_ascii=False), exp, str(retry),
              when_asked, str(required_q), str(sleep_before), next_asked,
              barge, next_barge, str(silent_ok), str(grace)]
    print(FS.join(fields))
PY
}

# --- issue #2809 — переспрос личности: pure-функции условного шага/node_params
#
# Обе группы функций ниже переиспользуют harness-контракт e2e_mode
# (ros2 param set, читаем ОБРАТНО, не верим exit-коду) и уже существующий
# канал robot_speech()/keyword_hit() (e2e_tool_match.py, issue #2764/#2779).
# Вынесены сюда (а не в главный e2e_voice_test.sh), потому что этот файл —
# единственный, который безопасно source'ить из unit-тестов (см. шапку файла:
# "никакого main flow, никакого чтения ENV").

# when_robot_asked_matches() — issue #2809: "спросил ли робот вопрос-гипотезу
# на ПРЕДЫДУЩЕМ шаге". $1=речь робота за окно предыдущего шага (уже
# ПРОФИЛЬТРОВАННАЯ через robot_speech() — вызывающий отвечает за канал, эта
# функция сама логов не читает), $2=grep -E паттерн из scenario.json
# (when_robot_asked). Контракт идентичен must_not_say/expected_keywords по
# регистронезависимости, но БЕЗ поддержки "|"-альтернации как отдельного
# разбора — сам паттерн ЯВЛЯЕТСЯ ERE (grep -E), значит "Саш.*это ты|это
# ты.*Саш" уже валидный regex сам по себе, доп. парсинг не нужен.
# Пустой паттерн намеренно считается "не совпало" (return 1) — пустая строка
# в grep -E совпадает с ЧЕМ УГОДНО (включая тишину), это был бы тихий баг,
# из-за которого шаг без when_robot_asked ошибочно попал бы в эту ветку.
when_robot_asked_matches() {  # $1=prev_robot_speech $2=pattern (ERE-подобный)
    local prev_speech="$1" pattern="$2"
    [ -z "$pattern" ] && return 1
    # НЕ `grep -qiE` — регистронезависимость bash-grep для кириллицы зависит
    # от LC_CTYPE хоста, и под C/C.UTF-8 (частый дефолт минимального образа,
    # напр. билд-машина katana) она НЕ РАБОТАЕТ: glibc C.UTF-8 декодирует
    # UTF-8 байты, но НЕ содержит таблиц регистра для не-ASCII — "САША" не
    # сворачивается к "саша". Живой замер на этой задаче (issue #2809):
    # `grep -qiE` пропустил "САША, ЭТО ТЫ?" против паттерна в нижнем
    # регистре под LC_CTYPE=C.UTF-8. Python re.IGNORECASE Unicode-корректен
    # независимо от локали ОС — тот же принцип, что уже используют
    # keyword_hit()/tool_invoked() в e2e_tool_match.py (issue #2764/#2779),
    # не полагаясь на локаль байтового текстового процессора.
    PREV_SPEECH="$prev_speech" WRA_PATTERN="$pattern" python3 -c '
import os, re, sys
pattern = os.environ.get("WRA_PATTERN", "")
text = os.environ.get("PREV_SPEECH", "")
try:
    hit = bool(re.search(pattern, text, re.IGNORECASE))
except re.error:
    hit = False
sys.exit(0 if hit else 1)
'
}

# _ros2_param_get_raw() — сырой вывод ``ros2 param get <node> <param>``.
# Требует функцию robot_ros() в вызывающем окружении (главный скрипт её
# определяет; unit-тест подменяет своим стабом ДО вызова).
_ros2_param_get_raw() {  # $1=node $2=param
    robot_ros "ros2 param get '$1' '$2' --no-daemon" 2>/dev/null
}

# _ros2_param_value() — вытащить значение из вывода ``ros2 param get``,
# независимо от типа (Boolean/Integer/Double/String value is: ...).
_ros2_param_value() {  # $1=raw ros2-param-get output
    printf '%s' "$1" | grep -aoE '(Boolean|Integer|Double|String) value is: .*' | tail -1 \
        | sed -E 's/^(Boolean|Integer|Double|String) value is: //'
}

# _node_param_values_match() — сравнение значения ПОСЛЕ set с запрошенным.
# Строковое равенство ловит bool/str; числовое — доп. попытка через awk,
# потому что ``ros2 param get`` может вернуть "0.99" на запрос "0.990000"
# (или наоборот) — не разные значения, разное форматирование.
_node_param_values_match() {  # $1=actual $2=requested
    local a="$1" b="$2"
    [ "$a" = "$b" ] && return 0
    awk -v a="$a" -v b="$b" 'BEGIN{ exit !(a+0 == b+0) }' 2>/dev/null
}

# _remember_node_param() — прочитать значение параметра ДО изменения и дописать
# его в $E2E_NODE_PARAM_ORIGINALS_FILE: restore_node_params() вернёт к нему из
# trap EXIT. Печатает значение; не прочитано — rc 1, в файл ничего.
_remember_node_param() {  # $1=node $2=param
    local value
    value="$(_ros2_param_value "$(_ros2_param_get_raw "$1" "$2")")"
    [ -n "$value" ] || return 1
    printf '%s\x1f%s\x1f%s\n' "$1" "$2" "$value" >> "$E2E_NODE_PARAM_ORIGINALS_FILE"
    printf '%s' "$value"
}

# _node_params_read() — текущие значения ОДНИМ вызовом robot_ros (один ssh +
# docker exec на все параметры, а не на каждый). stdin: строки «узел<US>параметр[<US>…]»
# (формат E2E_NODE_PARAM_ORIGINALS_FILE); stdout: «узел<US>параметр<US>значение» по
# каждому прочитанному; не прочитанный параметр в выводе отсутствует.
_node_params_read() {
    local cmd="" node param rest
    while IFS=$'\x1f' read -r node param rest; do
        [ -n "$node" ] || continue
        cmd="${cmd}echo '@${node} ${param}'; ros2 param get '${node}' '${param}' --no-daemon; "
    done
    [ -n "$cmd" ] || return 0
    robot_ros "$cmd" 2>/dev/null | awk '
        /^@/ { split(substr($0, 2), np, " "); node = np[1]; param = np[2]; sub(/\r$/, "", param); next }
        node != "" && /(Boolean|Integer|Double|String) value is: / {
            v = $0; sub(/.*(Boolean|Integer|Double|String) value is: /, "", v); sub(/\r$/, "", v)
            printf "%s\037%s\037%s\n", node, param, v; node = "" }'
}

_node_param_lookup() {  # $1 = вывод _node_params_read, $2 = узел, $3 = параметр -> значение
    printf '%s\n' "$1" | awk -F'\037' -v n="$2" -v p="$3" '$1 == n && $2 == p { print $3; exit }'
}

# remember_node_params() — issue #4027: параметры, которые акт может сдвинуть
# сам (не сценарий через node_params, а робот по просьбе: n409-n411 «помедленнее»,
# «тараторь», «басом» двигают minimax_speed/yandex_speed/pitch_shift /tts_node),
# запоминаются на старте акта (одно чтение на все) в тот же файл, что и node_params;
# возвращает их тот же restore_node_params(). Не прочитан — громко, не фатал.
remember_node_params() {  # $1=node, дальше параметры
    local node="$1" param value got="" now
    shift
    now="$(for param in "$@"; do printf '%s\x1f%s\n' "$node" "$param"; done | _node_params_read)"
    for param in "$@"; do
        value="$(_node_param_lookup "$now" "$node" "$param")"
        if [ -n "$value" ]; then
            printf '%s\x1f%s\x1f%s\n' "$node" "$param" "$value" >> "$E2E_NODE_PARAM_ORIGINALS_FILE"
            got="${got:+${got}, }${param}=${value}"
        else
            log "⚠️ ${node} ${param}: до акта не прочитан — после акта вернуть его будет не к чему (#4027)"
        fi
    done
    [ -n "$got" ] && log "🧪 ${node} до акта: ${got} — вернёт restore_node_params"
    return 0
}

# apply_node_params() — читает top-level ``node_params`` сценария, применяет
# КАЖДЫЙ параметр, проверяет ЧТЕНИЕМ (не exit-кодом), копит исходные значения
# в $E2E_NODE_PARAM_ORIGINALS_FILE для restore_node_params(). Пустой/
# отсутствующий ``node_params`` — no-op. Требует в окружении: robot_ros(),
# log(), E2E_NODE_PARAM_ORIGINALS_FILE (путь к файлу для restore).
apply_node_params() {  # $1=scenario_file
    local scenario_file="$1"
    local node_params_tsv
    # issue #2824 -- \x1f (ASCII Unit Separator), не \t: та же категория бага,
    # что в главном scenario-цикле (\t -- IFS-whitespace для bash `read`
    # независимо от значения IFS, схлопывает пустые/подряд идущие поля).
    # node/param/value здесь пустыми не бывают на практике, но разделитель
    # держим единообразным во ВСЕХ местах, где харнесс генерирует TSV и
    # читает его обратно через `read` -- именно так по этому классу багов
    # просят исправлять и остальные вызовы (issue #2824).
    node_params_tsv="$(python3 - "$scenario_file" <<'NPPY'
import json, sys
FS = "\x1f"
sc = json.load(open(sys.argv[1], encoding="utf-8"))
for node, params in (sc.get("node_params", {}) or {}).items():
    for k, v in (params or {}).items():
        print(FS.join([str(node), str(k), str(v)]))
NPPY
)"
    [ -z "$node_params_tsv" ] && return 0

    local node param value
    while IFS=$'\x1f' read -r node param value; do
        [ -z "$node" ] && continue
        local before_value after_raw after_value
        # Оригинал запоминается ДО записи: и провал проверки ниже (exit 2) вернёт узел через trap EXIT.
        if ! before_value="$(_remember_node_param "$node" "$param")"; then
            echo "E2E_FATAL: node_params — не удалось прочитать исходное значение ${node} ${param} (без него нечего восстанавливать после акта)" >&2
            echo "           проверь вручную: ssh <robot> \"docker exec voice-assistant /ros_scripts/ros_tool.sh ros2 param get ${node} ${param} --no-daemon\"" >&2
            exit 2
        fi
        robot_ros "ros2 param set '${node}' '${param}' '${value}' --no-daemon" >/dev/null 2>&1
        after_raw="$(_ros2_param_get_raw "$node" "$param")"
        after_value="$(_ros2_param_value "$after_raw")"
        if ! _node_param_values_match "$after_value" "$value"; then
            echo "E2E_FATAL: node_params — ${node} ${param} не применился: сценарий просил '${value}', узел вернул '${after_value}' (parameters_callback отклонил значение либо не перехватывает этот параметр — см. issue #2809)" >&2
            exit 2
        fi
        log "🧪 node_params: ${node} ${param} = ${value} (было ${before_value}) — применено и подтверждено чтением"
    done <<< "$node_params_tsv"
}

# restore_node_params() — вызывается ТОЛЬКО из trap EXIT, всегда, независимо
# от PASS/FAIL/обрыва. Восстанавливает КАЖДЫЙ запомненный параметр (node_params
# сценария и remember_node_params акта) к значению, прочитанному ДО изменения (не
# к хардкоду в этом файле); параметр, который за акт не менялся, не пишется.
# Чтение до и после записи — по одному robot_ros на все параметры (_node_params_read),
# запись изменённых — тоже одним. Провал восстановления — НЕ фатал (акт уже
# закончился), но обязан быть громким в логе прогона (ADR-0018 — молчать о сбое нельзя).
restore_node_params() {
    [ -s "$E2E_NODE_PARAM_ORIGINALS_FILE" ] || return 0
    local node param value now after after_value cmd="" changed=""
    now="$(_node_params_read < "$E2E_NODE_PARAM_ORIGINALS_FILE")"
    while IFS=$'\x1f' read -r node param value; do
        [ -z "$node" ] && continue
        if _node_param_values_match "$(_node_param_lookup "$now" "$node" "$param")" "$value"; then
            log "🧪 ${node} ${param} за акт не менялся (${value})"
            continue
        fi
        cmd="${cmd}ros2 param set '${node}' '${param}' '${value}' --no-daemon >/dev/null; "
        changed="${changed}${node}"$'\x1f'"${param}"$'\x1f'"${value}"$'\n'
    done < "$E2E_NODE_PARAM_ORIGINALS_FILE"
    [ -n "$cmd" ] || return 0
    robot_ros "$cmd" >/dev/null 2>&1
    after="$(printf '%s' "$changed" | _node_params_read)"
    while IFS=$'\x1f' read -r node param value; do
        [ -z "$node" ] && continue
        after_value="$(_node_param_lookup "$after" "$node" "$param")"
        if _node_param_values_match "$after_value" "$value"; then
            log "🧪 node_params: ${node} ${param} восстановлен к исходному ${value}"
        else
            log "❌ ВНИМАНИЕ: node_params — ${node} ${param} НЕ восстановлен (просили ${value}, узел вернул ${after_value:-<пусто>}) — робот остался на форсированном значении!"
            log "   почини вручную: ssh <robot> \"docker exec voice-assistant /ros_scripts/ros_tool.sh ros2 param set ${node} ${param} ${value} --no-daemon\""
        fi
    done <<< "$changed"
}

# --- issue #3248 — голос/провайдер TTS не должны переживать акт ----------------
# voice_core_suite_v1 mv01 «говори голосом Алены» → set_voice(alena, yandex):
# tts_node ставит Yandex первым в цепочку и ПЕРСИСТИТ это в
# /data/tts_provider_state.json, а VoiceStateStore в mcp_server помнит голос.
# После run 36775544782 робот так и остался на Yandex (ermil/anton) — следующий
# акт и живые люди слышали чужой голос; марафон 29-30.09 упал 11/12 на той же
# утечке. Вернуть голос фразой («верни голос») — снова LLM, тот же недетерминизм.
#
# Поэтому в trap EXIT: если за прогон РЕАЛЬНО звали set_voice / переключали
# провайдера (строки mcp_server «[set_voice] voice=» / tts_node
# «[issue 1765] set_provider: '»), харнесс сам, в обход LLM, вызывает тул
# set_voice(voice=<голос до акта>, provider=<его провайдер>) — тем же путём,
# что LLM (/mcp/execute, подпись sender=harness, как
# scripts/music/live_check_mcp_call.py). Провал — не фатал (акт уже
# закончился), но громко (ADR-0018).
#
# Issue #5548 — цель возврата: голос, стоявший ДО акта. До #5548 возвращался
# конфигурационный дефолт провайдера: выбранный голос жил в памяти mcp_server
# и снаружи не читался. С ADR-0150 PR-4 ч.3 выбор хранит tts_node (VoiceOwner) в файле
# voice_state_file и из него же поднимает голос на старте — файл читается.
# 12.12.2026 владелец дважды за час остался без своего голоса
# (Russian_ReliableMan → male-qn-qingse после run 48959991751 и марафона).
# remember_robot_tts_voice читает файл до первого шага акта,
# restore_robot_tts_default возвращает прочитанное тем же set_voice. Файла нет
# (голос не выбирали) или он не прочитан — прежний путь: дефолт провайдера
# (param /tts_node provider + default_voice_for).
# Голос меняет не только акт. Изоляция акта сбрасывает сессию диалога, а сброс
# по ADR-0150 A10 возвращает роботу голос по умолчанию — просьбой dialog_node
# владельцу голоса, без тула set_voice и без его строки в журнале (run
# 48974601581, 12.12: «🎭 [scene] голос возвращается: minimax:male-qn-qingse»,
# а в конце акта «голос/провайдер не меняли — робот не трогаем»). Поэтому после
# акта сверяется сам выбор: не тот, что до акта, — возвращаем; строки журнала
# остаются для смены провайдера, которая файл выбора не трогает.
# В серии актов каждый акт возвращает голос, стоявший перед НИМ; прошлый акт
# свой уже вернул, поэтому после серии звучит голос, стоявший до первого акта.
# Прогон, оборванный до trap EXIT, голос не возвращает (как и до #5548).
#
# Требует в окружении: robot_ros(), log(), ROBOT_SSH, E2E_RUN_BEFORE.

# Файл выбора голоса tts_node: параметр voice_state_file
# (docker/sound/config/voice_assistant/tts_node.yaml), пишет VoiceOwner на
# каждый set_voice: {"provider", "requested", "applied"}.
E2E_TTS_VOICE_STATE_FILE="${E2E_TTS_VOICE_STATE_FILE:-/data/tts_voice_state.json}"
E2E_TTS_VOICE_BEFORE=""   # «провайдер<US>голос» до акта; пусто — выбора не было или файл не прочитан

# _robot_tts_voice_state() — выбор голоса tts_node сейчас, один ssh: «провайдер<US>голос»;
# файла нет, он пуст или не разобран — пустая строка.
_robot_tts_voice_state() {
    local raw
    raw="$(${ROBOT_SSH} "docker exec voice-assistant cat '${E2E_TTS_VOICE_STATE_FILE}'" 2>/dev/null || true)"
    printf '%s' "$raw" | python3 -c 'import json, sys
try:
    state = json.load(sys.stdin)
except Exception:
    sys.exit(0)
if not isinstance(state, dict):
    sys.exit(0)
provider = str(state.get("provider") or "").strip()
voice = str(state.get("applied") or "").strip()
if provider and voice and not any(c in provider + voice for c in "\x1f\r\n"):
    print(provider + "\x1f" + voice)
' 2>/dev/null
}

# remember_robot_tts_voice() — снимок до изоляции акта (сброс сессии сам меняет голос, см. выше).
# Не прочитан — не фатал: restore_robot_tts_default вернёт дефолт провайдера и скажет почему.
remember_robot_tts_voice() {
    E2E_TTS_VOICE_BEFORE="$(_robot_tts_voice_state)"
    if [ -n "$E2E_TTS_VOICE_BEFORE" ]; then
        log "🧪 голос до акта: ${E2E_TTS_VOICE_BEFORE%%$'\x1f'*}/${E2E_TTS_VOICE_BEFORE#*$'\x1f'} (${E2E_TTS_VOICE_STATE_FILE}) — вернёт restore_robot_tts_default"
    else
        log "🧪 голос до акта: ${E2E_TTS_VOICE_STATE_FILE} пуст или не прочитан — если акт сменит голос, вернётся дефолт провайдера (#5548)"
    fi
    return 0
}

# Код, исполняемый ВНУТРИ контейнера voice-assistant. Передаётся base64-строкой
# (python3 -c "exec(b64decode(...))"), чтобы в командной строке ssh не было
# переводов строк и $'…'-квотинга. Печатает одну строку JSON.
#
# ОДНА реализация подписанного вызова /mcp/execute (sender=harness, как
# scripts/music/live_check_mcp_call.py): общая «шапка» _e2e_mcp_client_py + тело
# под задачу (_e2e_tts_restore_py: set_voice после акта; _e2e_music_stop_py:
# стоп музыки ПЕРЕД актом, issue #3871). Вторую подпись не писать.
_e2e_mcp_client_py() {
    cat <<'MCPPY'
import json, sys, time, uuid
from rob_box_mcp_tools.mcp_auth import RequestAuthenticator
import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class McpClient:
    """Подписанные вызовы тулов через /mcp/execute -> /mcp/result (как у LLM)."""

    def __init__(self, node_name, rid_prefix):
        self.rid_prefix = rid_prefix
        self.auth = RequestAuthenticator.from_env(sender="harness")
        self.can_sign = bool(self.auth.can_sign)
        self.results = {}
        self.node = None
        if not self.can_sign:
            return
        rclpy.init()
        self.node = rclpy.create_node(node_name)
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.node.create_subscription(String, "/mcp/result", self._on_result, qos)
        self.pub = self.node.create_publisher(String, "/mcp/execute", qos)
        self.spin_until(lambda: self.pub.get_subscription_count() > 0, 10.0)

    def _on_result(self, msg):
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(payload, dict) and payload.get("request_id"):
            self.results[payload["request_id"]] = payload

    def spin_until(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not predicate():
            rclpy.spin_once(self.node, timeout_sec=0.2)
        return bool(predicate())

    def call(self, tool_name, parameters, timeout):
        """Ответ /mcp/result целиком либо None (таймаут)."""
        rid = self.rid_prefix + uuid.uuid4().hex[:12]
        request = {"tool_name": tool_name, "parameters": parameters, "request_id": rid}
        self.auth.sign(request)  # подпись прямо перед публикацией (окно clock_skew)
        msg = String()
        msg.data = json.dumps(request, ensure_ascii=False)
        self.pub.publish(msg)
        self.spin_until(lambda: rid in self.results, timeout)
        return self.results.get(rid)

    def close(self):
        if self.node is not None:
            self.node.destroy_node()
            rclpy.shutdown()
MCPPY
}

# argv[1] = провайдер, argv[2] = голос в base64 (id бывает с пробелами и скобками:
# «Chinese (Mandarin)_Gentle_Senior») либо «-» — дефолт провайдера. Провайдер «default» —
# голос робота по умолчанию: провайдера и голос подставит сам тул (как на «верни обычный
# голос»). Ответ /mcp/result на set_voice либо {"error": ...}.
_e2e_tts_restore_py() {
    _e2e_mcp_client_py
    cat <<'TTSPY'
import base64
provider = sys.argv[1]
voice_b64 = sys.argv[2] if len(sys.argv) > 2 else "-"
from rob_box_dialog_host.tts_voice_registry import default_voice_for
if provider == "default":
    parameters = {"voice": "default"}
else:
    voice = default_voice_for(provider) if voice_b64 == "-" else base64.b64decode(voice_b64).decode("utf-8")
    if not voice:
        print(json.dumps({"error": "no default voice for provider %r" % provider}))
        sys.exit(3)
    parameters = {"voice": voice, "provider": provider}
mcp = McpClient("e2e_tts_restore", "e2e-tts-restore-")
if not mcp.can_sign:
    print(json.dumps({"error": "no /mcp/execute secret to sign with"}))
    sys.exit(3)
payload = mcp.call("set_voice", parameters, 20.0)
mcp.close()
print(json.dumps(payload if payload is not None else {"error": "timeout: no /mcp/result for set_voice"}, ensure_ascii=False))
sys.exit(0 if payload is not None else 2)
TTSPY
}

# _robot_set_voice() — подписанный set_voice в обход LLM. $1 = провайдер (слово из строчных
# букв, цифр и «_»; «default» — голос робота по умолчанию), $2 = голос в base64 либо «-».
# Печатает «OK<TAB>провайдер<TAB>применённый голос» либо «FAIL<TAB>причина».
_robot_set_voice() {
    local code_b64 out result_line
    code_b64="$(_e2e_tts_restore_py | base64 | tr -d '\n\r')"
    # robot_ros принимает ОДНУ строку команды (её разбирает eval на роботе,
    # как у «ros2 param get '…'» выше) — кавычки ставим сами. В строке только
    # base64-алфавит («-» вместо голоса — дефолт провайдера) и проверенное имя провайдера.
    out="$(robot_ros "python3 -c \"import base64;exec(base64.b64decode('${code_b64}').decode())\" '$1' '$2'" 2>/dev/null)"
    result_line="$(printf '%s\n' "$out" | grep -a '^{' | tail -1 | sed 's/^[^{]*//; s/}[^}]*$/}/')"
    # Ответ set_voice: data.voice_applied (VoiceOutcome, ADR-0150 PR-4 ч.3); voice_set — формат до него.
    printf '%s' "$result_line" | python3 -c 'import json, sys
try:
    p = json.load(sys.stdin)
except Exception:
    print("FAIL\tнет JSON-ответа"); sys.exit(0)
r = p.get("result") if isinstance(p.get("result"), dict) else {}
d = r.get("data") if isinstance(r.get("data"), dict) else {}
if r.get("success") is True:
    print("OK\t%s\t%s" % (d.get("provider", ""), d.get("voice_applied") or d.get("voice_set") or ""))
else:
    print("FAIL\t%s" % (p.get("error") or r.get("error") or d.get("reason") or r.get("message") or "success!=true"))
' 2>/dev/null
}

# use_robot_default_voice_for_act() — issue #5548, акт с inherits_previous_act=true. Сессию он не
# сбрасывает, значит и голос по умолчанию к нему сам не возвращается (ADR-0150 A10), а прошлый акт
# серии только что вернул роботу голос владельца. Акты судятся на голосе робота по умолчанию
# (n402 «каким голосом ты говоришь», длительности реплик под перебивание): ставим его тем же
# подписанным set_voice; после акта restore_robot_tts_default вернёт голос владельца. Голос не
# выбирали (снимка нет) — робот и так на своём голосе, вызова нет. Провал — громко, не фатал.
use_robot_default_voice_for_act() {
    [ -n "${E2E_TTS_VOICE_BEFORE:-}" ] || return 0
    local verdict before="${E2E_TTS_VOICE_BEFORE%%$'\x1f'*}/${E2E_TTS_VOICE_BEFORE#*$'\x1f'}"
    verdict="$(_robot_set_voice default -)"
    case "$verdict" in
        OK*)
            log "🎙️ TTS: акт наследует сессию — на время акта голос робота по умолчанию: provider=$(printf '%s' "$verdict" | cut -f2) voice=$(printf '%s' "$verdict" | cut -f3); после акта вернётся ${before}"
            ;;
        *)
            log "⚠️ TTS: акт наследует сессию, а голос робота по умолчанию НЕ поставлен ($(printf '%s' "$verdict" | cut -f2-)) — акт идёт голосом ${before}"
            ;;
    esac
    return 0
}

# --- issue #3871 — музыка не должна переживать прогон ---------------------------
# Утечка состояния между актами/прогонами: замер акта 1 (run 39849541397, 22.10) шёл
# под DJ-сет, запущенный из Telegram за час до того (во всех ходах
# <music_state>{"playing":"yes",...,"dj":"on"}); харнесс перед актом делал только
# сброс сессии диалога. Снимок берём у владельца плеера — latched /voice/music/state
# (парсер и «играет» — rob_box_dialog_host.music_player_state, не своя копия), стоп —
# теми же подписанными тулами, что у голосового «хватит» (dj_set stop + stop_music).
# Состояние читается маленьким рабочим процессом внутри voice-assistant (rclpy,
# TRANSIENT_LOCAL), а не `ros2 topic echo` в сервисном контейнере (OOM).
# argv[1] = сколько секунд ждать idle после стопа. Печатает одну строку JSON:
# {"verdict": "was_idle"|"stopped"|"stuck", "before": {...}, "after": {...}, "stop_calls": {...}}.
_e2e_music_stop_py() {
    _e2e_mcp_client_py
    cat <<'MUSICPY'
idle_timeout = float(sys.argv[1])
from rob_box_dialog_host.music_player_state import MUSIC_STATE_TOPIC, parse_music_state
mcp = McpClient("e2e_music_precondition", "e2e-music-stop-")
if not mcp.can_sign:
    print(json.dumps({"error": "no /mcp/execute secret to sign with"}))
    sys.exit(3)
box = {}
def on_state(msg):
    snap = parse_music_state(msg.data)
    if snap is not None:
        box["snap"] = snap
state_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST, depth=1)
mcp.node.create_subscription(String, MUSIC_STATE_TOPIC, on_state, state_qos)
def busy():
    snap = box.get("snap")
    return snap is not None and (snap.is_playing() or bool(snap.dj))
def describe():
    snap = box.get("snap")
    if snap is None:
        return {"snapshot": False}
    return {"snapshot": True, "state": snap.state, "playing": snap.is_playing(), "dj": bool(snap.dj), "track_id": snap.track_id}
mcp.spin_until(lambda: "snap" in box, 5.0)  # latched: у живого плеера снимок приходит сразу
report = {"before": describe()}
if not busy():
    report["verdict"] = "was_idle"
else:
    calls = {}
    for tool, params in (("dj_set", {"action": "stop"}), ("stop_music", {})):
        answer = mcp.call(tool, params, 8.0)
        result = answer.get("result") if isinstance(answer, dict) and isinstance(answer.get("result"), dict) else {}
        calls[tool] = "timeout" if answer is None else ("ok" if result.get("success") is True else "fail:%s" % (result.get("error") or result.get("message") or "success!=true"))
    t0 = time.monotonic()
    mcp.spin_until(lambda: not busy(), idle_timeout)
    report["stop_calls"] = calls
    report["after"] = describe()
    report["idle_after_s"] = round(time.monotonic() - t0, 1)
    report["verdict"] = "stuck" if busy() else "stopped"
mcp.close()
print(json.dumps(report, ensure_ascii=False))
sys.exit(0)
MUSICPY
}

# ensure_music_stopped_for_act INHERITS -- предусловие акта (issue #3871).
# INHERITS=yes -- акт наследует окно диалога прошлого (inherits_previous_act=true). Раньше плеер такого акта не
# трогали, и утечка доезжала: n712 «всё, глуши» не остановил трек, и он играл весь акт 8 марафона 23.10 (#4027).
# Каждый акт марафона кончается стопом музыки, значит играющая на старте наследующего акта музыка -- утечка: стоп
# тем же путём и честная пометка акта ``E2E_RECOVER music at_act_start`` (recover_mark: E2E_ACT_RECOVERED, сводка).
# Лог ``E2E_PRECONDITION music=stopped|was_idle``; играет и не гаснет за
# E2E_MUSIC_IDLE_WAIT (10 с) -- ``E2E_FATAL: перед актом играет музыка``, exit 2 (trap EXIT
# вернёт узлы на боевые БД). Не удалось даже прочитать -- тоже FATAL: тишину не доказали.
# Требует: robot_ros(), log().
ensure_music_stopped_for_act() {
    local inherits="${1:-no}" wait_s="${E2E_MUSIC_IDLE_WAIT:-10}" code_b64 out result_line parsed verdict detail
    code_b64="$(_e2e_music_stop_py | base64 | tr -d '\n\r')"
    out="$(robot_ros "python3 -c \"import base64;exec(base64.b64decode('${code_b64}').decode())\" '${wait_s}'" 2>/dev/null)"
    result_line="$(printf '%s\n' "$out" | grep -a '^{' | tail -1 | sed 's/^[^{]*//; s/}[^}]*$/}/')"
    parsed="$(printf '%s' "$result_line" | python3 -c 'import json, sys
try:
    p = json.load(sys.stdin)
except Exception:
    print("error\tнет JSON-ответа"); sys.exit(0)
if not isinstance(p, dict) or "verdict" not in p:
    print("error\t%s" % ((p.get("error") if isinstance(p, dict) else None) or "ответ без verdict")); sys.exit(0)
b, a = p.get("before") or {}, p.get("after") or {}
def fmt(d):
    return "snapshot=нет" if not d.get("snapshot", True) else "playing=%s dj=%s track_id=%s" % (d.get("playing"), d.get("dj"), d.get("track_id"))
print("%s\tбыло: %s; стоп: %s; после (%s с): %s" % (p["verdict"], fmt(b), p.get("stop_calls", {}), p.get("idle_after_s", "-"), fmt(a) if a else "-"))
' 2>/dev/null)"
    verdict="$(printf '%s' "$parsed" | cut -f1)"
    detail="$(printf '%s' "$parsed" | cut -f2-)"
    case "$verdict" in
        was_idle)
            echo "E2E_PRECONDITION music=was_idle"
            log "🎵 музыка: перед актом тихо (${detail})"
            return 0
            ;;
        stopped)
            if [ "$inherits" = "yes" ]; then
                recover_mark music at_act_start "(${detail})"
                log "🎵 музыка: прошлый акт оставил её играть — утечка состояния (#4027), остановлена через /mcp/execute dj_set stop + stop_music (${detail})"
                return 0
            fi
            echo "E2E_PRECONDITION music=stopped"
            log "🎵 музыка: перед актом играла — остановлена через /mcp/execute dj_set stop + stop_music (${detail})"
            return 0
            ;;
        stuck)
            echo "E2E_FATAL: перед актом играет музыка — стоп отправлен, но плеер не стал idle за ${wait_s} с (${detail}) — замер под музыкой нечитаем (issue #3871)" >&2
            exit 2
            ;;
        *)
            echo "E2E_FATAL: перед актом не удалось проверить /voice/music/state (${detail:-<пусто>}) — тишину не доказали, замер мог пойти под музыку (issue #3871)" >&2
            printf '%s\n' "$out" | tail -3 >&2
            exit 2
            ;;
    esac
}

# Issue #3270: убирает из лога voice-assistant дамп LLM-запроса
# (deepseek.py::_dump_llm_request): строки START/END, «  [i] role: '...'» (текст
# промпта, история и tool_calls прошлых ходов) и «  tools(N): имя, имя, ...».
# Паттерн сценария должен находить СЛЕДЫ ВЫПОЛНЕНИЯ, а не имя тула в каталоге,
# который печатается на каждом ходе (ml06: PATTERN_OK music_library при
# невызванном туле). Читает stdin, пишет stdout. Режем по форме строки, а не
# блоком START..END: при обрезке --since END может отсутствовать, и блочный
# фильтр съел бы весь остальной лог.
strip_llm_request_dump() {
    # Issue #3860: в выводе launch у строки дампа есть префикс ``[dialog_node-3]`` --
    # якорь ``^`` без необязательного префикса не видел ``[17] user: '...<recent_actions>
    # [{"tool":"register_speaker"...`` и давал ложные ``forbidden tool calls``.
    # Тот же шаблон держит e2e_tool_match.strip_llm_request_dump (acceptance).
    grep -vE '(LLM REQUEST (START|END))|^(\[[A-Za-z0-9_]+-[0-9]+\])?[[:space:]]*\[[0-9]+\] [A-Za-z_]+: |^(\[[A-Za-z0-9_]+-[0-9]+\])?[[:space:]]*tools\([0-9]+\): ' || true
}

# --- issue #3857 (эпик #3683) -- ждём СОБЫТИЙ робота, а не таймеров -----------
#
# Раньше: после play -- ``sleep E2E_REACTION_WINDOW`` (40 с) при любом ответе; перед шагом --
# 20 с окно лога + 15 с «тишины» по grep строк синтеза. Теперь харнесс каждые 2 с читает лог
# робота и спрашивает e2e_events.py (решает код по маркерам, не оператор по таймеру):
#   * ответ готов -- v2: ``📊 [turn] ... stage=done`` хода + все ``SpeechEvent`` реплик закрыты
#     (finished/cancelled/rejected по speech_id);
#   * робот ещё говорит -- ``started`` без парного закрытия; после конца речи +2 с (хвост ReSpeaker);
#   * потолок ожидания -- прежний E2E_REACTION_WINDOW / E2E_SILENCE_WAIT_MAX: в худшем случае
#     поведение то же, что было. E2E_EVENT_WAITS=0 возвращает фиксированный sleep.
#   * #3989: фраза ушла в бэклог без вейка (``[backlog] accumulated reason=no_wake``) или ход проглотила тишина
#     (``stage=silenced``) -- ждать нечего, run_step решает о восстановлении шага (step_recover).
#   * #3971 R4: ответ -- выступление (сказка n412 шла 94-162 с): ``📊 [turn] stage=done`` приходит раньше, между
#     куплетами открытых реплик нет. Ждём конца выступления (``[perform] …: конец`` / ``PlanEvent block_end``), потолок --
#     E2E_PERFORM_WAIT_MAX (по умолчанию e2e_events.PERFORM_CEILING_S, 240 с) от старта выступления, а не 40 с на
#     попытку; не кончилось -- FAIL turn_perform_ceiling сразу, без повтора фразы (он заказал бы второе выступление).
_E2E_EVENT_GREP='ПРИНЯТО|SpeechEvent|\[turn\]|LLM REQUEST START|\[backlog\] accumulated|tier1 kind=|выступление старт kind=|\[perform\] [^ ]*: конец|PlanEvent block_end block=perform-'
_E2E_SPEECH_GREP='SpeechEvent'

_events_py() { printf '%s' "${E2E_EVENTS_PY:-${SCRIPT_DIR_E2E:-.}/e2e_events.py}"; }

# #5002: окно шага -- [since, until] в одной шкале с timestamp'ами docker-лога.
# $1=since (RFC3339), $2=until (RFC3339 с наносекундами; пусто -- только --since, как раньше).
# Сырые строки с docker-префиксами (--timestamps). Верхняя граница обязана быть с дробью:
# docker --until без дроби отсекает всю свою секунду, и ход, закрывшийся в ней, выпадает.
# rc docker на --until != 0 (старый демон без флага) -- клиентский фильтр по префиксу
# --timestamps: строковое сравнение (формат нуль-паддинг), until включительно;
# строки без timestamp-префикса не выбрасываются (продолжение многострочного лога).
fetch_step_window_logs() {  # $1=since $2=until
    local since="$1" until="${2:-}" raw rc=0
    if [ -n "$until" ]; then
        # Редирект снаружи подстановки, не внутри: ``$(cmd 2>/dev/null)``
        # затирает rc cmd (последняя команда подстановки -- сам редирект).
        raw="$(${ROBOT_SSH} "docker logs voice-assistant --since '${since}' --until '${until}' --timestamps 2>&1")"
        rc=$?
        if [ "$rc" = "0" ]; then
            printf '%s' "$raw"
            return 0
        fi
    fi
    raw="$(${ROBOT_SSH} "docker logs voice-assistant --since '${since}' --timestamps 2>&1" 2>/dev/null || echo '')"
    if [ -z "$until" ]; then
        printf '%s' "$raw"
        return 0
    fi
    # Клиентский фильтр только если в выводе есть timestamp-префиксы. Заглушки
    # тестов и старый docker без --timestamps отдают голые строки: резать их
    # нечем, окно остаётся как --since (прежнее поведение, не ложный пустой лог).
    if ! printf '%s\n' "$raw" | grep -qE '^[0-9]{4}-[0-9]{2}-[0-9]{2}T'; then
        printf '%s' "$raw"
        return 0
    fi
    # mawk (awk на раннерах) не понимает {n} в regex без --re-interval: условие
    # /^[0-9]{4}-/ никогда не истинно, next не срабатывает, фильтр печатает все
    # строки. Класс [0-9] четырежды -- переносимо. Нижняя граница тоже режется:
    # фолбэк docker --since без --until отдаёт сырой лог целиком, и ход ДО шага
    # иначе снова попадает в окно.
    printf '%s\n' "$raw" | awk -v since="$since" -v until="$until" '
        {
            ts = $1
            if (ts ~ /^[0-9][0-9][0-9][0-9]-[0-9][0-9]-[0-9][0-9]T/ && (ts < since || ts > until)) next
            print
        }
    '
}

# Первая строка вывода -- часы робота (date +%s.%N), дальше отфильтрованный docker logs.
# ``; true``: пустой grep не должен выглядеть как сбой SSH -- сбой виден по отсутствию числа в 1-й строке.
_events_fetch() {  # $1=since (RFC3339 или 600s) $2=egrep [$3=until, #5002]
    local until_flag=""
    [ -n "${3:-}" ] && until_flag=" --until '$3'"
    ${ROBOT_SSH} "date +%s.%N; docker logs voice-assistant --since '$1'${until_flag} --timestamps 2>&1 | grep -aE '$2'; true" 2>/dev/null
}

_ev_kv() {  # stdin = key=value строки; $1=key
    sed -n "s/^$1=//p" | head -1 | tr -d '\r'
}

# wait_reply_done BEFORE [BARGE] -- ждёт «ответ состоялся и робот замолчал». v2 (#3954): единственный судья
# шага -- сам e2e_events.py; check_cycle для v2 не зовётся. rc=0 -- дождались (ответ или silent_ok),
# rc=1 -- потолок при принятой фразе (ход не кончился), rc=2 -- ход кончился сбоем/отменой/без речи (FAIL сразу,
# E2E_REPLY_REASON), rc=3 -- ПРИНЯТО нет за E2E_ACCEPT_WINDOW (переигрывать сразу, не ждать потолок),
# rc=4 -- до хода не дошло: no_wake (вейк потерян, фраза в бэклоге) / silenced (тишина), #3989.
# Выступление (#3971 R4): пока оно идёт, потолок -- perform_ceiling судьи, а не E2E_REACTION_WINDOW; не кончилось --
# rc=2, вердикт perform_ceiling (повтора фразы нет).
# Пишет E2E_REPLY_AFTER (с), E2E_REPLY_VERDICT и E2E_REPLY_NO_SPEECH=1, если ход закончился без речи
# (silent_ok шага либо льгота E2E_NO_SPEECH_GRACE).
wait_reply_done() {
    local since="$1" barge_flag="" poll="${E2E_EVENT_POLL:-2}" ceiling="${E2E_REACTION_WINDOW:-40}"
    local accept_win reason performing limit
    [ "${2:-0}" = "1" ] && barge_flag="--barge"
    accept_win="${E2E_ACCEPT_WINDOW:-15}"
    E2E_REPLY_VERDICT="wait"; E2E_REPLY_REASON="-"
    local grace="${E2E_NO_SPEECH_GRACE:-8}" tail_s="${E2E_SPEECH_TAIL:-2}"
    local t0 now out verdict sig quiet prev_sig="" stable=0 nospeech_at=0 silent_flag=""
    [ "${E2E_STEP_SILENT_OK:-0}" = "1" ] && silent_flag="--silent-ok"
    E2E_REPLY_NO_SPEECH=0
    t0="$(date +%s)"
    while :; do
        now="$(date +%s)"
        out="$(_events_fetch "$since" "$_E2E_EVENT_GREP" | python3 "$(_events_py)" state $silent_flag $barge_flag --waited "$((now - t0))" --accept-window "$accept_win" --perform-ceiling "${E2E_PERFORM_WAIT_MAX:-0}")"
        verdict="$(printf '%s\n' "$out" | _ev_kv verdict)"
        sig="$(printf '%s\n' "$out" | _ev_kv sig)"
        quiet="$(printf '%s\n' "$out" | _ev_kv quiet_for)"
        reason="$(printf '%s\n' "$out" | _ev_kv reason)"
        performing="$(printf '%s\n' "$out" | _ev_kv performing)"
        limit="$ceiling"
        [ "$performing" = "1" ] && limit="$(printf '%s\n' "$out" | _ev_kv perform_ceiling)"
        now="$(date +%s)"
        case "$verdict" in
            failed|cancelled|perform_ceiling)
                E2E_REPLY_VERDICT="$verdict"; E2E_REPLY_REASON="$reason"
                E2E_REPLY_AFTER=$((now - t0)); return 2 ;;
            no_accept)
                E2E_REPLY_VERDICT="no_accept"; E2E_REPLY_AFTER=$((now - t0)); return 3 ;;
            no_wake|silenced)
                E2E_REPLY_VERDICT="$verdict"; E2E_REPLY_REASON="$reason"
                E2E_REPLY_AFTER=$((now - t0)); return 4 ;;
            done|silent)
                if [ "$sig" = "$prev_sig" ]; then stable=$((stable + 1)); else stable=1; fi
                prev_sig="$sig"
                if awk "BEGIN{exit !(${quiet:--1} >= $tail_s)}" 2>/dev/null || [ "$stable" -ge 2 ]; then
                    [ "$verdict" = "silent" ] && E2E_REPLY_NO_SPEECH=1
                    E2E_REPLY_VERDICT="$verdict"; E2E_REPLY_AFTER=$((now - t0)); return 0
                fi ;;
            nospeech)
                [ "$nospeech_at" = "0" ] && nospeech_at="$now"
                if [ $((now - nospeech_at)) -ge "$grace" ]; then
                    E2E_REPLY_NO_SPEECH=1; E2E_REPLY_VERDICT="nospeech"; E2E_REPLY_AFTER=$((now - t0))
                    # v2: ход кончился, речи не было и шаг тишину не разрешал -- FAIL сразу, без повторов.
                    E2E_REPLY_REASON="no_speech"; return 2
                fi ;;
            *) stable=0; prev_sig=""; nospeech_at=0 ;;
        esac
        if [ $((now - t0)) -ge "${limit:-$ceiling}" ]; then
            E2E_REPLY_AFTER=$((now - t0))
            if [ "$performing" = "1" ]; then  # часы робота не дали судье решить сам: тот же итог, без повтора фразы
                E2E_REPLY_VERDICT="perform_ceiling"; E2E_REPLY_REASON="perform_unfinished:waited=${E2E_REPLY_AFTER}s"
                return 2
            fi
            E2E_REPLY_VERDICT="ceiling"; return 1
        fi
        sleep "$poll"
    done
}

# warm_act_audio_path -- issue #3886: прогрев звукового тракта перед ПЕРВОЙ фразой акта.
# Акт 2 марафона (22-23.10) два прогона подряд терял «Робот,» в первой фразе n201: после
# пред-синтеза (#3875) PLAY идёт через ~2 с после сброса сессии/e2e-БД, а раньше между ними
# лежали ~20 с живого синтеза. В файле «Робот,» есть (1.1 с речи после 1.5 с adelay), VAD
# робота его видит; значит режется на пути звук/STT-канал после простоя. Прогрев: 2 с ЧИСТОЙ
# тишины через тот же sink (будит sink, VAD не триггерит) + пауза E2E_ACT_WARMUP_SEC (по
# умолчанию 15; 0 = выключено), которую раньше неявно давал синтез. Только v2-акт.
# Возвращает 0 всегда (прогрев -- не повод ронять акт), в лог пишет что реально сделано.
warm_act_audio_path() {  # $1=каталог для временного wav
    local dir="${1:-/tmp}" wait_s="${E2E_ACT_WARMUP_SEC:-15}" wav
    case "$wait_s" in ''|*[!0-9]*) wait_s=15 ;; esac
    if [ "$wait_s" = "0" ]; then
        echo ">>> прогрев звукового тракта: выключен (E2E_ACT_WARMUP_SEC=0)"
        return 0
    fi
    wav="$dir/.warmup_silence.wav"
    if ffmpeg -nostdin -y -f lavfi -i "anullsrc=r=16000:cl=mono" -t 2 -ac 1 -ar 16000 "$wav" >/dev/null 2>&1         && paplay "$wav" >/dev/null 2>&1; then
        echo ">>> прогрев звукового тракта: 2 с тишины через sink сыграны, пауза ${wait_s}s"
    else
        echo ">>> прогрев звукового тракта: тишину через sink сыграть не вышло (ffmpeg/paplay) -- только пауза ${wait_s}s"
    fi
    sleep "$wait_s"
    return 0
}

# stand_audio_preflight -- #4608: PulseAudio-сервер стенда отвечает (`pactl info`) ДО акта. Не отвечает (пустой вывод,
# rc!=0 или `pa_context_connect() failed`) -- до E2E_PREFLIGHT_TRIES проб с паузой, затем rc=1: акт не стартует. Нет самого
# pactl -- проба неприменима (rc=0, предупреждение): провал воспроизведения поймает play_eq_wav.
stand_audio_preflight() {
    local tries="${E2E_PREFLIGHT_TRIES:-3}" try=1 out rc
    if ! command -v pactl >/dev/null 2>&1; then
        echo ">>> PREFLIGHT pulse: pactl не найден -- проба пропущена"
        return 0
    fi
    while :; do
        out="$(pactl info 2>&1)"; rc=$?
        if [ "$rc" = "0" ] && [ -n "$out" ] && ! printf '%s' "$out" | grep -q 'pa_context_connect() failed'; then
            echo ">>> PREFLIGHT pulse: OK"
            return 0
        fi
        echo ">>> PREFLIGHT pulse: сервер не отвечает (проба ${try}/${tries}, rc=${rc}): $(printf '%s' "$out" | head -n 1)"
        [ "$try" -ge "$tries" ] && break
        try=$(( try + 1 ))
        sleep "${E2E_PREFLIGHT_PAUSE:-3}"
    done
    echo ">>> PREFLIGHT pulse: FAIL -- PulseAudio стенда недоступен, акт не стартует"
    return 1
}

# wait_robot_quiet -- v2: «робот ещё говорит» = SpeechEvent started/queued без пары finished/
# cancelled/rejected (по speech_id; «протухшие» без событий > 60 с не считаются). Тихо --
# +2 с после последнего события речи. Пишет E2E_STEP_SILENCE_SEC. rc=0 тихо, rc=1 потолок.
wait_robot_quiet() {
    local poll="${E2E_EVENT_POLL:-2}" max="${E2E_SILENCE_WAIT_MAX:-90}" tail_s="${E2E_SPEECH_TAIL:-2}"
    local t0 now out nopen sig quiet fetch prev_sig="" stable=0
    t0="$(date +%s)"
    while :; do
        out="$(_events_fetch "${E2E_QUIET_LOOKBACK:-600s}" "$_E2E_SPEECH_GREP" | python3 "$(_events_py)" quiet)"
        fetch="$(printf '%s\n' "$out" | _ev_kv fetch)"
        nopen="$(printf '%s\n' "$out" | _ev_kv open)"
        sig="$(printf '%s\n' "$out" | _ev_kv sig)"
        quiet="$(printf '%s\n' "$out" | _ev_kv quiet_for)"
        now="$(date +%s)"
        if [ "$sig" = "$prev_sig" ]; then stable=$((stable + 1)); else stable=1; fi
        prev_sig="$sig"
        if [ "$fetch" = "1" ] && [ "${nopen:-1}" = "0" ] \
           && { [ "$sig" = "0" ] || awk "BEGIN{exit !(${quiet:--1} >= $tail_s)}" 2>/dev/null || [ "$stable" -ge 2 ]; }; then
            E2E_STEP_SILENCE_SEC=$((now - t0)); return 0
        fi
        if [ $((now - t0)) -ge "$max" ]; then
            E2E_STEP_SILENCE_SEC=$((now - t0)); return 1
        fi
        sleep "$poll"
    done
}

# barge_in шага: JSON {"after":"speech_started|llm_request|segment_started|perform_started","n":N,"delay_sec":X}.
_barge_field() {  # $1=json $2=поле
    BARGE_JSON="$1" python3 -c 'import json, os, sys
try:
    print(json.loads(os.environ["BARGE_JSON"]).get(sys.argv[1], ""))
except Exception:
    print("")' "$2"
}

# wait_barge_anchor SINCE JSON -- ждёт якорь перебивания в логе с SINCE (BEFORE фразы, которую
# перебиваем). rc=0 -- якорь наступил: E2E_ANCHOR_TS (метка лога робота, с), E2E_ANCHOR_ID,
# E2E_ANCHOR_NOW (часы робота в момент наблюдения). rc=1 -- за потолок не наступил.
wait_barge_anchor() {
    local since="$1" spec="$2" after n t0 now out
    after="$(_barge_field "$spec" after)"; n="$(_barge_field "$spec" n)"
    case "$after" in
        speech_started|llm_request|segment_started|perform_started) ;;
        *) E2E_ANCHOR_ERROR="неизвестный barge_in.after='${after}'"; return 2 ;;
    esac
    t0="$(date +%s)"
    while :; do
        out="$(_events_fetch "$since" "$_E2E_EVENT_GREP" | python3 "$(_events_py)" anchor --after "$after" --n "${n:-1}")"
        if [ "$(printf '%s\n' "$out" | _ev_kv found)" = "1" ]; then
            E2E_ANCHOR_TS="$(printf '%s\n' "$out" | _ev_kv ts)"
            E2E_ANCHOR_ID="$(printf '%s\n' "$out" | _ev_kv speech_id)"
            E2E_ANCHOR_NOW="$(printf '%s\n' "$out" | _ev_kv now)"
            awk "BEGIN{exit !($E2E_ANCHOR_TS > 0)}" 2>/dev/null || E2E_ANCHOR_TS="$E2E_ANCHOR_NOW"
            return 0
        fi
        now="$(date +%s)"
        [ $((now - t0)) -ge "${E2E_REACTION_WINDOW:-40}" ] && return 1
        sleep "${E2E_BARGE_POLL:-1}"
    done
}

# step_wait_after_play SINCE -- что делать после play команды. E2E_WAIT_MODE:
#   fixed  -- E2E_EVENT_WAITS=0 (слепой sleep, как раньше) либо якорь не наступил за потолок;
#   anchor -- СЛЕДУЮЩИЙ шаг перебивает (barge_in): ждали его якорь, конца ответа не ждём;
#   event  -- ждали событий (wait_reply_done).
# E2E_REPLY_AFTER -- сколько секунд ждали (идёт в лог шага ``reply_after=``).
step_wait_after_play() {  # $1=since $2=1, если шаг сам перебивает (barge_in)
    E2E_WAIT_MODE="fixed"; E2E_REPLY_AFTER="${E2E_REACTION_WINDOW:-40}"; E2E_REPLY_NO_SPEECH=0
    E2E_REPLY_VERDICT="fixed"; E2E_REPLY_REASON="-"; E2E_WAIT_RC=0
    if [ "${E2E_EVENT_WAITS:-1}" = "0" ]; then
        sleep "${E2E_REACTION_WINDOW:-40}"
        return 0
    fi
    if [ -n "${E2E_STEP_NEXT_BARGE_IN:-}" ]; then
        local _t0
        _t0="$(date +%s)"
        if wait_barge_anchor "$1" "$E2E_STEP_NEXT_BARGE_IN"; then
            E2E_WAIT_MODE="anchor"; E2E_REPLY_AFTER=$(( $(date +%s) - _t0 ))
            E2E_PENDING_ANCHOR_SINCE="$1"; E2E_PENDING_ANCHOR_SPEC="$E2E_STEP_NEXT_BARGE_IN"
        fi
        return 0   # якорь не наступил: потолок уже выжат; шаг-перебиватель получит SKIP
    fi
    wait_reply_done "$1" "${2:-0}"
    E2E_WAIT_RC=$?
    E2E_WAIT_MODE="event"
    return 0
}

# barge_hold SPEC -- выдержать delay_sec от якоря по часам робота (якорь наблюдали раньше, чем
# дошли до play). Печатает фактическую задержку якорь -> начало play (с).
barge_hold() {
    local spec="$1" delay robot_now remaining
    delay="$(_barge_field "$spec" delay_sec)"
    robot_now="$(${ROBOT_SSH} "date +%s.%N" 2>/dev/null | tr -d '\r')"
    case "$robot_now" in ''|*[!0-9.]*) robot_now="$E2E_ANCHOR_NOW" ;; esac
    # LC_ALL=C: ru_RU печатает «1,00», и sleep такую строку не принимает -- задержка якоря
    # молча схлопывалась в ноль (тест #3857: took=0.08 вместо ~1 с по часам робота).
    # Целые секунды: дробный sleep на CI (GNU sleep без локали, busybox) дробь не
    # принимает и молча выходит 0 -- задержка якоря схлопывается (тест #3857: 0.16 с в CI).
    # python, не awk: LC_ALL=C внутри $(awk) не перебивает LC_ALL=ru_RU вызывающего,
    # awk печатает «1,00», [ -gt ] падает, sleep не зовётся (тест #3857 comma-locale).
    export D="${delay:-0}" N="$robot_now" A="$E2E_ANCHOR_TS"
    remaining="$(LC_ALL=C python3 -c 'import os,math; r=float(os.environ["D"])-(float(os.environ["N"])-float(os.environ["A"])); print(math.ceil(r) if r>0 else 0)')"
    if [ "${remaining:-0}" -gt 0 ] 2>/dev/null; then sleep "$remaining"; fi
    LC_ALL=C awk -v n="$robot_now" -v a="$E2E_ANCHOR_TS" -v r="$remaining" 'BEGIN{printf "%.1f", (n-a)+r}'
}

# --- issue #3989 — восстановление шага: политика сценария и фразы -------------------------------------------
# Шаг ждёт ответа, а судья e2e_events.py сказал no_wake (вейк потерян в STT, фраза ушла в бэклог) или silenced
# (ход проглотила тишина). Что сказать роботу и повторять ли фразу шага -- RECOVERY, кому можно -- recover_kinds:
# поле ``recover`` сценария/шага (true|false|список видов), шаг-перебиватель и шаг, чья фраза и есть восстановление,
# не восстанавливаются. Здесь -- только чтение решений e2e_events.py; сам шаг -- step_recover в e2e_voice_test.sh.
E2E_RECOVER_POLICY_FILE="${E2E_RECOVER_POLICY_FILE:-}"
load_recover_policy() {  # $1 = файл сценария; поле recover не разобрано -- E2E_FATAL до первого шага
    local err total allowed
    E2E_RECOVER_POLICY_FILE="${OUT_DIR:-/tmp}/recover_policy.tsv"
    if ! err="$(python3 "$(_events_py)" policy --scenario "$1" 2>&1 >"$E2E_RECOVER_POLICY_FILE")"; then
        echo "E2E_FATAL: поле recover сценария не разобрано: ${err:-нет ответа} (issue #3989)" >&2
        exit 2
    fi
    total="$(grep -c . "$E2E_RECOVER_POLICY_FILE" 2>/dev/null)"
    allowed="$(awk -F'\t' '$2 != "-" && $2 != "-\r"' "$E2E_RECOVER_POLICY_FILE" | grep -c .)"
    log "🩹 восстановление шагов (#3989): разрешено ${allowed:-0} из ${total:-0} шагов (поле recover, barge_in) — $E2E_RECOVER_POLICY_FILE"
}
step_recover_kinds() {  # $1 = label шага -> «no_wake,silenced» или пусто
    [ -n "${E2E_RECOVER_POLICY_FILE:-}" ] && [ -f "$E2E_RECOVER_POLICY_FILE" ] || return 0
    awk -F'\t' -v l="$1" '$1 == l { sub(/\r$/, "", $2); if ($2 != "-") print $2; exit }' "$E2E_RECOVER_POLICY_FILE"
}
recover_allowed() {  # $1 = вид; разрешён ли он текущему шагу (E2E_STEP_RECOVER_KINDS ставит scenario-цикл)
    case ",${E2E_STEP_RECOVER_KINDS:-}," in
        *",$1,"*) return 0 ;;
    esac
    return 1
}
recovery_field() {  # $1 = вид, $2 = phrase|replay -> значение из RECOVERY (e2e_events.py)
    python3 "$(_events_py)" recovery --kind "$1" | _ev_kv "$2"
}
# recover_mark ВИД ГДЕ [ПОДРОБНОСТИ] -- ОДИН вид маркера восстановления в логе акта: «E2E_RECOVER <вид> <где> …».
# Где -- метка шага (step_recover) или at_act_start (утечка прошлого акта: вид копится в E2E_ACT_RECOVERED, сводка
# act_recover=). Строку строит e2e_events.recover_marker: вид -- из RECOVERY у шага, из ACT_RECOVERY на старте акта
# (тишина -- «silenced» в обоих местах); чужой вид -- громко в лог, маркера нет.
recover_mark() {
    local line
    if ! line="$(python3 "$(_events_py)" mark --kind "$1" --where "$2" --detail "${3:-}" 2>&1)"; then
        log "❌ маркер восстановления не записан: ${line}"
        return 0
    fi
    echo "$line"
    [ "$2" = "at_act_start" ] && E2E_ACT_RECOVERED="${E2E_ACT_RECOVERED:+${E2E_ACT_RECOVERED},}$1"
    return 0
}

# --- issue #3971 R21 — предусловие внешнего мира шага (поле skip_when) ---------------------------------------
# Акт 7: при «🎼 [cover] баланс KIE: 0» песни прогона нет -- n706-n710 краснели каскадом, а n710 (delete) удалил
# чужой трек и остался зелёным. Шаг с полем ``skip_when: {"reason": R, "log": regex}`` перед игрой сверяется с логом
# робота за акт (с E2E_RUN_BEFORE): строка есть -- шаг не играется, итог «SKIP <R>» (не PASS и не FAIL). Решает
# e2e_events.py (skip_rule / skip_verdict); поле не разобрано -- E2E_FATAL до первого шага. Лог не прочитан --
# предусловие не доказано, шаг играется как обычно (громко в лог).
E2E_SKIP_RULES_FILE="${E2E_SKIP_RULES_FILE:-}"
load_skip_rules() {  # $1 = файл сценария
    local err n
    E2E_SKIP_RULES_FILE="${OUT_DIR:-/tmp}/skip_rules.tsv"
    if ! err="$(python3 "$(_events_py)" skips --scenario "$1" 2>&1 >"$E2E_SKIP_RULES_FILE")"; then
        echo "E2E_FATAL: поле skip_when сценария не разобрано: ${err:-нет ответа} (issue #3971)" >&2
        exit 2
    fi
    n="$(grep -c . "$E2E_SKIP_RULES_FILE" 2>/dev/null)"
    [ "${n:-0}" -gt 0 ] && log "⏭ предусловия шагов (#3971): ${n} шагов с skip_when — ${E2E_SKIP_RULES_FILE}"
    return 0
}
# step_precondition_skip LABEL SCENARIO -- rc 0: предусловие нарушено, шаг пропущен (E2E_STEP <label> SKIP <причина>
# уже выведен); rc 1 -- играть шаг.
step_precondition_skip() {
    local label="$1" scenario="$2" reason out
    [ -n "${E2E_SKIP_RULES_FILE:-}" ] && [ -s "$E2E_SKIP_RULES_FILE" ] || return 1
    reason="$(awk -F'\t' -v l="$label" '$1 == l { sub(/\r$/, "", $2); print $2; exit }' "$E2E_SKIP_RULES_FILE")"
    [ -n "$reason" ] || return 1
    out="$(${ROBOT_SSH} "date +%s.%N; docker logs voice-assistant --since '${E2E_RUN_BEFORE:-600s}' 2>&1; true" 2>/dev/null \
        | python3 "$(_events_py)" skip --scenario "$scenario" --label "$label")"
    if [ "$(printf '%s\n' "$out" | _ev_kv fetch)" != "1" ]; then
        log "STEP ${label}: ⚠️ предусловие ${reason} не проверено (лог робота не прочитан) — шаг играется"
        return 1
    fi
    if [ "$(printf '%s\n' "$out" | _ev_kv skip)" != "$reason" ]; then
        log "STEP ${label}: предусловие ${reason} не нарушено — шаг играется"
        return 1
    fi
    log "STEP ${label}: ⏭ SKIP ${reason} — в логе акта: $(printf '%s\n' "$out" | _ev_kv evidence). Шаг НЕ играется (не PASS и не FAIL)"
    emit_step "${label} SKIP ${reason}"
    return 0
}

# --- issue #4077 П4 — шаг зависит от итога другого шага (поле requires) ----------------------------------------------
# ``requires: [n602_dj_on]``: итог источника -- последняя запись на метку в $OUT_DIR/steps.jsonl (emit_step), для связей
# между актами -- E2E_PRIOR_STEPS (``label=СТАТУС,…`` прошлых актов; собирает run_night_marathon.sh из логов актов).
# Источник не OK (FAIL/SKIP) -- шаг не играется: ``E2E_STEP <шаг> SKIP requires:<метка>`` (не PASS, не FAIL, в знаменатель
# не входит). Итога источника нет нигде (одиночный запуск акта) -- зависимость не доказана, шаг играется, громко в лог.
E2E_REQUIRES_FILE="${E2E_REQUIRES_FILE:-}"
E2E_PRIOR_STEPS="${E2E_PRIOR_STEPS:-}"
load_requires() {  # $1 = файл сценария
    local err n
    E2E_REQUIRES_FILE="${OUT_DIR:-/tmp}/requires.tsv"
    if ! err="$(python3 "$(_events_py)" requires --scenario "$1" 2>&1 >"$E2E_REQUIRES_FILE")"; then
        echo "E2E_FATAL: поле requires сценария не разобрано: ${err:-нет ответа} (issue #4077)" >&2
        exit 2
    fi
    n="$(grep -c . "$E2E_REQUIRES_FILE" 2>/dev/null)"
    [ "${n:-0}" -gt 0 ] && log "🔗 зависимости шагов (#4077): ${n} шагов с requires — ${E2E_REQUIRES_FILE}"
    return 0
}
# step_requires_skip LABEL -- rc 0: источник не OK, шаг пропущен (E2E_STEP уже выведен); rc 1 -- играть шаг.
step_requires_skip() {
    local label="$1" labels out skip unknown
    [ -n "${E2E_REQUIRES_FILE:-}" ] && [ -s "$E2E_REQUIRES_FILE" ] || return 1
    labels="$(awk -F'\t' -v l="$label" '$1 == l { sub(/\r$/, "", $2); print $2; exit }' "$E2E_REQUIRES_FILE")"
    [ -n "$labels" ] || return 1
    out="$(python3 "$(_events_py)" require --label "$label" --labels "$labels" --steps "${OUT_DIR:-/tmp}/steps.jsonl" \
        --prior "${E2E_PRIOR_STEPS:-}")"
    skip="$(printf '%s\n' "$out" | _ev_kv skip)"
    unknown="$(printf '%s\n' "$out" | _ev_kv unknown)"
    if [ -n "$unknown" ] && [ "$unknown" != "-" ]; then
        log "STEP ${label}: ⚠️ итог ${unknown} неизвестен (нет ни в этом акте, ни в прошлых) — зависимость не доказана, шаг играется"
    fi
    if [ -z "$skip" ] || [ "$skip" = "-" ]; then
        return 1
    fi
    log "STEP ${label}: ⏭ SKIP ${skip} — $(printf '%s\n' "$out" | _ev_kv evidence). Шаг НЕ играется (не PASS и не FAIL)"
    emit_step "${label} SKIP ${skip}"
    return 0
}

# --- issue #3710 / #4077 — шаг про трек песни этого акта (поле track_ref) ---------------------------------------
# n707 «расскажи про песню» и n708 «включи её» были зелёными на ЛЮБОЙ вызов music_library (27.10). Поле шага
# ``track_ref`` (e2e_events.py track_ref*) привязывает шаг к id, который назвал сам заказ песни в логе акта
# (``🎤 [song] … track=<id>``): id нет за wait_sec -- песни n702 нет, шаг не играется (SKIP <причина>, не PASS);
# id есть -- после шага вызов тула в окне шага (``📥 Запрос выполнения: music_library с параметрами {…}``) обязан
# нести ЭТОТ track_id при нужном action, иначе паттерн-провал. Судит e2e_events.py; здесь только чтение лога и вывод.
E2E_TRACK_REFS_FILE="${E2E_TRACK_REFS_FILE:-}"
E2E_STEP_TRACK_ID=""
load_track_refs() {  # $1 = файл сценария
    local err n
    E2E_TRACK_REFS_FILE="${OUT_DIR:-/tmp}/track_refs.tsv"
    if ! err="$(python3 "$(_events_py)" trackrefs --scenario "$1" 2>&1 >"$E2E_TRACK_REFS_FILE")"; then
        echo "E2E_FATAL: поле track_ref сценария не разобрано: ${err:-нет ответа} (issue #3710)" >&2
        exit 2
    fi
    n="$(grep -c . "$E2E_TRACK_REFS_FILE" 2>/dev/null)"
    [ "${n:-0}" -gt 0 ] && log "🎵 ссылки шагов на трек песни акта (#3710): ${n} шагов с track_ref — ${E2E_TRACK_REFS_FILE}"
    return 0
}
# step_track_ref_skip LABEL SCENARIO -- rc 1: у шага нет track_ref или id песни найден (E2E_STEP_TRACK_ID),
# играть шаг; rc 0: id песни за wait_sec не появился (или лог не читается), шаг пропущен (E2E_STEP <label> SKIP <причина>
# уже выведен). Нет id -- шаг НЕ играется: «любой трек» вместо «этой песни» и есть ложный PASS.
step_track_ref_skip() {
    local label="$1" scenario="$2" row reason wait deadline out
    E2E_STEP_TRACK_ID=""
    [ -n "${E2E_TRACK_REFS_FILE:-}" ] && [ -s "$E2E_TRACK_REFS_FILE" ] || return 1
    row="$(awk -F'\t' -v l="$label" '$1 == l { sub(/\r$/, "", $3); print $2 "\t" $3; exit }' "$E2E_TRACK_REFS_FILE")"
    [ -n "$row" ] || return 1
    reason="${row%%$'\t'*}"
    wait="${row#*$'\t'}"
    case "$wait" in ''|*[!0-9]*) wait=0 ;; esac
    deadline=$(( $(date +%s) + wait ))
    while :; do
        out="$(${ROBOT_SSH} "date +%s.%N; docker logs voice-assistant --since '${E2E_RUN_BEFORE:-600s}' 2>&1; true" 2>/dev/null \
            | python3 "$(_events_py)" trackbind --scenario "$scenario" --label "$label")"
        if [ "$(printf '%s\n' "$out" | _ev_kv fetch)" != "1" ]; then
            log "STEP ${label}: ⚠️ id песни акта не проверен (лог робота не прочитан) — шаг не играется, SKIP track_ref_log_unreadable"
            emit_step "${label} SKIP track_ref_log_unreadable"
            return 0
        fi
        E2E_STEP_TRACK_ID="$(printf '%s\n' "$out" | _ev_kv track)"
        if [ -n "$E2E_STEP_TRACK_ID" ] && [ "$E2E_STEP_TRACK_ID" != "-" ]; then
            log "STEP ${label}: песня акта track=${E2E_STEP_TRACK_ID} — $(printf '%s\n' "$out" | _ev_kv evidence)"
            return 1
        fi
        E2E_STEP_TRACK_ID=""
        [ "$(date +%s)" -ge "$deadline" ] && break
        log "STEP ${label}: id песни акта ещё не назван ([song] … track=), жду до ${wait} с"
        sleep 15
    done
    log "STEP ${label}: ⏭ SKIP ${reason} — заказ песни акта не назвал track= за ${wait} с. Шаг НЕ играется (не PASS и не FAIL)"
    emit_step "${label} SKIP ${reason}"
    return 0
}
# check_track_ref LABEL SCENARIO SINCE -- после шага: вызов тула в окне шага несёт id песни акта. rc 0 -- у шага нет
# track_ref или вызов с этим id есть; rc 1 -- нет (строка PATTERN_MISS в выводе, как у check_music_compare).
check_track_ref() {
    local label="$1" scenario="$2" since="$3" out
    [ -n "${E2E_TRACK_REFS_FILE:-}" ] && [ -s "$E2E_TRACK_REFS_FILE" ] || return 0
    awk -F'\t' -v l="$label" '$1 == l { found = 1 } END { exit !found }' "$E2E_TRACK_REFS_FILE" || return 0
    if [ -z "${E2E_STEP_TRACK_ID:-}" ]; then
        echo "  PATTERN_MISS: track_ref: id песни акта не определён, а шаг сыгран"
        return 1
    fi
    # #5002: верхняя граница -- момент проверки. Без неё вызов тула следующего шага
    # красился бы как вызов этого (то же окно, что у acceptance).
    local until
    until="$(${ROBOT_SSH} "date -u +%Y-%m-%dT%H:%M:%S.%NZ" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%S.%NZ)"
    out="$(_events_fetch "$since" 'Запрос выполнения: ' "$until" \
        | python3 "$(_events_py)" trackcheck --scenario "$scenario" --label "$label" --track "$E2E_STEP_TRACK_ID" 2>&1)"
    if [ "$(printf '%s\n' "$out" | _ev_kv ok)" = "1" ]; then
        echo "  PATTERN_OK: track_ref: $(printf '%s\n' "$out" | _ev_kv detail)"
        return 0
    fi
    echo "  PATTERN_MISS: track_ref: $(printf '%s\n' "$out" | _ev_kv detail | grep . || printf '%s' "$out")"
    return 1
}

# --- issue #3989 п.5 — тишина не переживает акт ---------------------------------------------------------
# «Замолчи» ставит сцену Silence на 10 минут, снимает её только «Робот, говори» (решение Шифу 23.10). Акт, оборванный
# между ними, оставлял следующему молчащего робота, и все шаги, ждущие ответа, краснели «робот молчит». В начале
# КАЖДОГО v2-акта (и наследующего) харнесс читает latched /dialog/session (пишет dialog_node), решает
# e2e_events.session_report; тишина -- реплика снятия (фраза -- RECOVERY в e2e_events.py) в /voice/stt/utterance, как
# от STT, и новый снимок. Маркер «E2E_RECOVER silenced at_act_start» (recover_mark), пометка акта в сводке. Не
# снялась -- E2E_FATAL: акт молчащего робота нечитаем. Не прочитать -- громко, но не фатал: шагам поможет step_recover.
# Рабочий процесс внутри voice-assistant (rclpy), как у музыки ниже. argv: read|unsilence|inject, фраза (base64),
# сек ждать снимков после реплики. Печатает одну строку JSON: snapshot, scenes, [after], [subscribers, injected], now.
# inject (решение Шифу 19.11, #4951) -- та же публикация в /voice/stt/utterance, но с честным счётом подписчиков:
# реплика уходит только при subscribers > 0, иначе публикация в пустоту -- не инъекция (injected=0).
_e2e_session_py() {
    cat <<'SESSIONPY'
import base64, json, sys, time
import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rob_box_dialog_msgs.msg import SessionState, Utterance
mode, wait_s = sys.argv[1], float(sys.argv[3])
rclpy.init()
node = rclpy.create_node("e2e_act_session")
got = []
latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
node.create_subscription(SessionState, "/dialog/session", got.append, latched)
def spin_until(predicate, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not predicate():
        rclpy.spin_once(node, timeout_sec=0.2)
def scenes():
    if not got:
        return None
    return [{"kind": s.kind, "set_by": s.set_by, "ttl_until": s.ttl_until.sec + s.ttl_until.nanosec / 1e9}
            for s in got[-1].scenes]
spin_until(lambda: got, 5.0)  # latched: у живой ноды снимок приходит сразу
report = {"snapshot": bool(got), "scenes": scenes()}
if mode in ("unsilence", "inject"):
    pub = node.create_publisher(Utterance, "/voice/stt/utterance", 10)
    spin_until(lambda: pub.get_subscription_count() > 0, 5.0)
    matched = int(pub.get_subscription_count())
    if mode == "inject":
        report["subscribers"] = matched
        report["injected"] = int(matched > 0)
    if matched > 0 or mode == "unsilence":
        msg = Utterance()
        msg.text = base64.b64decode(sys.argv[2]).decode("utf-8").strip()
        msg.source, msg.provider = Utterance.SOURCE_RESPEAKER, "e2e_harness"
        pub.publish(msg)
    if mode == "unsilence":
        spin_until(lambda: False, wait_s)  # снимков может быть несколько (собеседник, сцена): берём последний
        report["after"] = scenes()
report["now"] = time.time()
node.destroy_node()
rclpy.shutdown()
print(json.dumps(report, ensure_ascii=False))
SESSIONPY
}

_session_report() {  # $1 = вывод рабочего процесса -> key=value e2e_events.session_report
    printf '%s\n' "$1" | grep -a '^{' | tail -1 | python3 "$(_events_py)" session
}

ensure_not_silenced_for_act() {
    local code_b64 phrase phrase_b64 out rep detail wait_s="${E2E_UNSILENCE_WAIT:-8}"
    code_b64="$(_e2e_session_py | base64 | tr -d '\n\r')"
    out="$(robot_ros "python3 -c \"import base64;exec(base64.b64decode('${code_b64}').decode())\" read - 0" 2>/dev/null)"
    rep="$(_session_report "$out")"
    detail="$(printf '%s\n' "$rep" | _ev_kv detail)"
    if [ "$(printf '%s\n' "$rep" | _ev_kv fetch)" != "1" ]; then
        echo "E2E_PRECONDITION silence=unknown"
        log "⚠️ тишина: /dialog/session не прочитан ($(printf '%s\n' "$out" | tail -1)) — старт акта не проверен, шагам поможет восстановление (#3989)"
        return 0
    fi
    if [ "$(printf '%s\n' "$rep" | _ev_kv silenced)" != "1" ]; then
        echo "E2E_PRECONDITION silence=off"
        log "🤫 тишина: перед актом робот не в тишине (${detail})"
        return 0
    fi
    phrase="$(recovery_field silenced phrase)"
    phrase_b64="$(printf '%s' "$phrase" | base64 | tr -d '\n\r')"
    out="$(robot_ros "python3 -c \"import base64;exec(base64.b64decode('${code_b64}').decode())\" unsilence '${phrase_b64}' '${wait_s}'" 2>/dev/null)"
    rep="$(_session_report "$out")"
    if [ "$(printf '%s\n' "$rep" | _ev_kv after)" = "0" ]; then
        recover_mark silenced at_act_start "(было: ${detail})"
        log "🤫 тишина: прошлый акт оставил робота в тишине (${detail}) — снята репликой «${phrase}» в /voice/stt/utterance (#3989 п.5)"
        return 0
    fi
    echo "E2E_FATAL: перед актом робот в тишине (${detail}), реплика «${phrase}» не сняла её за ${wait_s} с — шаги акта проглотила бы тишина (issue #3989)" >&2
    printf '%s\n' "$out" | tail -3 >&2
    exit 2
}

# --- issue #4951 (решение Шифу 19.11) — STT не донёс команду: оригинал в /voice/stt/utterance ----------------
# Шаг не приняли ни в одной попытке (no_accept, мусор до потолка, тишина после повтора): харнесс публикует в топик
# ОРИГИНАЛЬНУЮ фразу шага (source=respeaker, provider=e2e_harness) -- ОДИН раз за шаг. Публикация в пустоту -- не
# инъекция: у топика обязан быть подписчик (injected=1, e2e_events.inject_report). Судья окна шага ищет в логе
# «✅ ПРИНЯТО», а его пишет только stt_node: харнесс пишет честную строку сам, с пометкой (e2e_harness) -- без неё
# ход после инъекции выглядел бы как ход без приёма. Шаг с инъекцией -- «OK recovered_stt_inject», не чистый PASS.
_emit_container_log() {  # $1 = строка в stdout PID 1 voice-assistant (только он попадает в docker logs)
    local line cmd
    line="$1"
    # Команда уходит ОДНИМ аргументом robot_ros (как python3 -c в stt_inject_command): robot_ros
    # сериализует аргументы через %q и eval'ит их на роботе, а eval склеивает аргументы пробелами
    # без экранирования -- разбитая по словам команда теряет группировку. Не одним аргументом:
    # bash -c получал только «printf», а пустой файл создавал редирект внешней оболочки
    # (поймано тестом #4951: pid1_stdout = 0 байт).
    cmd="$(printf 'printf "%%s\\n" %q > /proc/1/fd/1' "$line")"
    robot_ros "$cmd" >/dev/null 2>&1
}
stt_inject_command() {  # $1 = текст шага
    # rc 0 -- реплика ушла в топик при живом подписчике И строка приёма записана в лог контейнера;
    # rc 1 -- инъекции не было (пустой текст, нет подписчика, публикация не ответила) -- шаг остаётся честным FAIL;
    # rc 2 -- реплика ушла, но приём в лог не записан: ход мог быть, судья его не увидит -- отдельный вердикт.
    local text="$1" code_b64 text_b64 out rep
    [ -n "$text" ] || return 1
    code_b64="$(_e2e_session_py | base64 | tr -d '\n\r')"
    text_b64="$(printf '%s' "$text" | base64 | tr -d '\n\r')"
    out="$(robot_ros "python3 -c \"import base64;exec(base64.b64decode('${code_b64}').decode())\" inject '${text_b64}' 0" 2>/dev/null)"
    rep="$(printf '%s\n' "$out" | grep -a '^{' | tail -1 | python3 "$(_events_py)" inject 2>/dev/null)"
    if [ "$(printf '%s\n' "$rep" | _ev_kv injected)" != "1" ]; then
        log "⚠️ инъекция не удалась: /voice/stt/utterance без подписчика или рабочий процесс не ответил (${rep:-нет ответа})"
        return 1
    fi
    if ! _emit_container_log "✅ ПРИНЯТО (e2e_harness): ${text}"; then
        log "⚠️ инъекция: реплика ушла, но строка «ПРИНЯТО» не записана в лог контейнера -- судья хода без приёма"
        return 2
    fi
    return 0
}

# --- issue #4027 — скорость и тон TTS не переживают акт ---------------------------------------------------
# Акт 4 (n409-n411 «помедленнее», «тараторь», «басом») двигает minimax_speed/yandex_speed/pitch_shift, а возврат
# set_voice ниже их не трогает: 23.10 yandex_speed=1.2 и pitch_shift=0.8 доехали до акта 10. Механизм один -- тот же,
# что у node_params: на старте акта remember_node_params /tts_node $E2E_TTS_PROSODY_PARAMS кладёт значения до акта в
# E2E_NODE_PARAM_ORIGINALS_FILE, restore_node_params в trap EXIT возвращает их и проверяет чтением.
E2E_TTS_PROSODY_PARAMS="minimax_speed yandex_speed pitch_shift"

# --- issue #3710 п.2 — e2e-БД дикторов акта в артефакты ------------------------------------------------
# Разбор каста (клоны, отравленная галерея, «неопознанный») шёл по логам: сама e2e-БД оставалась в контейнере и
# стиралась следующим марафоном. В конце акта харнесс забирает её копию ОДНИМ ssh -- tar файла БД и его -wal/-shm
# (/data видна только из контейнера), только чтение. Боевую /data/speakers.db не трогает: путь обязан кончаться на
# .e2e.db. Артефакты: speakers_e2e_db.tar (на билд-машине, в OUT_DIR акта; в архив workflow не уходит) и
# speakers_e2e_db.json -- он уходит в архив артефактов ПУБЛИЧНОГО репо (*.json), поэтому в нём только число строк по
# таблицам и имена ролей каста (поле сценария ``cast``, пишет генератор марафона). Прочие имена (в e2e-БД пишет
# speaker_id_node всех, кого слышит, -- и людей мастерской) не выносятся: только их число (masked), безымянные
# профили -- числом (unnamed). Нет поля cast -- скрыты все имена. trap EXIT: ssh и разбор -- под timeout
# (E2E_SPEAKER_DB_TIMEOUT, 60 с), зависший ssh не держит выход акта.
E2E_SPEAKER_DB="${E2E_SPEAKER_DB:-/data/speakers.e2e.db}"
collect_e2e_speaker_db() {  # $1 = каталог артефактов акта, $2 = файл сценария (поле cast)
    local dir="$1" scenario="${2:-}" db="${E2E_SPEAKER_DB}" wait_s="${E2E_SPEAKER_DB_TIMEOUT:-60}" base tarf remote
    local summary rc
    [ "${E2E_ACT_STARTED:-0}" = "1" ] || return 0
    case "$db" in
        /*.e2e.db) ;;
        *) log "❌ e2e-БД дикторов: путь '${db}' — не e2e-БД (*.e2e.db), боевую не копирую"; return 0 ;;
    esac
    base="${db##*/}"
    tarf="${dir}/speakers_e2e_db.tar"
    remote="cd '${db%/*}' && f=\$(ls -- '${base}' '${base}-wal' '${base}-shm' 2>/dev/null); [ -n \"\$f\" ] && tar -cf - \$f"
    timeout "$wait_s" ${ROBOT_SSH} "docker exec voice-assistant sh -c $(printf '%q' "$remote")" > "$tarf" 2>/dev/null
    rc=$?
    if [ "$rc" = "124" ] || [ ! -s "$tarf" ]; then
        rm -f "$tarf"
        if [ "$rc" = "124" ]; then
            log "🗄️ e2e-БД дикторов: ssh не ответил за ${wait_s} с — копии нет"
        else
            log "🗄️ e2e-БД дикторов: копии нет (в контейнере нет ${db} либо ssh/tar не ответили)"
        fi
        echo "E2E_SPEAKER_DB none"
        return 0
    fi
    summary="$(timeout "$wait_s" python3 - "$tarf" "$base" "${dir}/speakers_e2e_db.json" "$scenario" <<'DBPY'
import json, os, sqlite3, sys, tarfile, tempfile
tar_path, base, out_path, scenario = sys.argv[1:5]


def cast_names(path):
    """Роли каста из сценария (поле ``cast``): имя без регистра -> имя роли; нет поля -- пусто, скрыты все имена."""
    try:
        with open(path, encoding="utf-8") as fh:
            cast = json.load(fh).get("cast") or []
    except (OSError, ValueError, AttributeError):
        return {}
    return {str(n).strip().casefold(): str(n).strip() for n in cast if str(n).strip()}


def speaker_names(con, cast):
    """Профили дикторов без имён посторонних: роли каста -- поимённо (клон роли виден числом 2), прочие -- числом."""
    out = {"cast": {}, "unnamed": 0, "masked": 0}
    for (name,) in con.execute("SELECT name FROM speakers"):
        role = cast.get(str(name or "").strip().casefold())
        if not str(name or "").strip():
            out["unnamed"] += 1
        elif role:
            out["cast"][role] = out["cast"].get(role, 0) + 1
        else:
            out["masked"] += 1
    return out


report = {"db": base, "files": [], "tables": {}}
try:
    with tempfile.TemporaryDirectory() as tmp:
        with tarfile.open(tar_path) as tf:
            members = [m for m in tf.getmembers() if m.isfile() and m.name in (base, base + "-wal", base + "-shm")]
            report["files"] = [{"name": m.name, "bytes": m.size} for m in members]
            tf.extractall(tmp, members=members)
        con = sqlite3.connect(os.path.join(tmp, base))
        tables = [n for (n,) in con.execute("SELECT name FROM sqlite_master WHERE type='table' ORDER BY name")]
        for name in tables:
            quoted = '"%s"' % name.replace('"', '""')
            report["tables"][name] = {"count": con.execute("SELECT COUNT(*) FROM %s" % quoted).fetchone()[0]}
        if "speakers" in tables:
            report["speakers"] = speaker_names(con, cast_names(scenario) if scenario else {})
        con.close()
except Exception as exc:  # копия есть и без сводки: разбор -- руками по tar
    report["error"] = "%s: %s" % (type(exc).__name__, exc)
with open(out_path, "w", encoding="utf-8") as fh:
    json.dump(report, fh, ensure_ascii=False, indent=1, default=str)
counts = ", ".join("%s=%d" % (k, v["count"]) for k, v in report["tables"].items())
sp = report.get("speakers")
if sp:
    counts += "; каст %s, безымянных %d, скрыто %d" % (sp["cast"] or "{}", sp["unnamed"], sp["masked"])
print(counts or report.get("error", "таблиц нет"))
DBPY
)"
    [ -n "$summary" ] || summary="сводки нет (разбор не уложился в ${wait_s} с либо упал)"
    log "🗄️ e2e-БД дикторов скопирована (только чтение): ${tarf} ($(wc -c < "$tarf" | tr -d ' ') байт), строки: ${summary}"
    echo "E2E_SPEAKER_DB copied ${tarf}"
}

# --- issue #4512 -- e2e-БД ходов (dialog_events_<run>.db) в OUT_DIR акта ----------------------------------------
# БД лежит в /tmp контейнера voice-assistant (e2e_voice_test.sh: E2E_DIALOG_DB_PATH), деплой пересоздаёт контейнер --
# ни одна не сохранилась. Копия -- тем же способом, что e2e-БД дикторов: ОДИН ssh, tar файла БД и его -wal/-shm
# (согласованное состояние без sqlite3 CLI, которого в образе нет), только чтение.
# Репо ПУБЛИЧНОЕ, а в БД тексты реплик людей, поэтому tar остаётся на билд-машине (в OUT_DIR, upload-паттерны
# workflow его не берут), а в артефакт уходит только dialog_events_e2e_db.json без текстов (dialog_db_summary.py).
collect_e2e_dialog_db() {  # $1 = каталог артефактов акта; из trap EXIT, всегда rc=0
    local dir="$1" db="${E2E_DIALOG_DB_PATH:-}" wait_s="${E2E_DIALOG_DB_TIMEOUT:-60}" base tarf remote summary rc
    [ "${E2E_ACT_STARTED:-0}" = "1" ] || return 0
    case "$db" in
        /data | /data/* | "") log "❌ e2e-БД ходов: путь '${db}' пуст или в боевой /data — не копирую"; return 0 ;;
    esac
    base="${db##*/}"
    tarf="${dir}/dialog_events_e2e_db.tar"
    remote="cd '${db%/*}' && f=\$(ls -- '${base}' '${base}-wal' '${base}-shm' 2>/dev/null); [ -n \"\$f\" ] && tar -cf - \$f"
    timeout "$wait_s" ${ROBOT_SSH} "docker exec voice-assistant sh -c $(printf '%q' "$remote")" > "$tarf" 2>/dev/null
    rc=$?
    if [ "$rc" = "124" ] || [ ! -s "$tarf" ]; then
        rm -f "$tarf"
        log "🗄️ e2e-БД ходов: копии нет (rc=${rc}: ssh не ответил за ${wait_s} с либо в контейнере нет ${db})"
        echo "E2E_DIALOG_DB none"
        return 0
    fi
    summary="$(timeout "$wait_s" python3 "$(dirname "${BASH_SOURCE[0]}")/dialog_db_summary.py" "$tarf" "$base" "${dir}/dialog_events_e2e_db.json" 2>/dev/null)"
    [ -n "$summary" ] || summary="сводки нет (разбор не уложился в ${wait_s} с либо упал)"
    log "🗄️ e2e-БД ходов скопирована (только чтение): ${tarf} ($(wc -c < "$tarf" | tr -d ' ') байт), ${summary}"
    echo "E2E_DIALOG_DB copied ${tarf}"
}

restore_robot_tts_default() {
    # #4027: скорость и тон возвращает restore_node_params (идёт в trap EXIT следом), здесь -- только голос.
    # #5548: голос возвращается тот, что стоял до акта (E2E_TTS_VOICE_BEFORE); не прочитан -- дефолт провайдера.
    [ -n "${E2E_RUN_BEFORE:-}" ] || return 0
    local logs provider voice="" voice_b64="-" what why now="" marked=0 verdict
    # Строки, доказывающие, что за прогон голос/провайдер МЕНЯЛИ (а не что
    # тул есть в каталоге tools(N) — тот лежит в логе на каждом ходе).
    local markers_re="\[set_voice\] voice=|\[issue 1765\] set_provider: '"
    logs="$(${ROBOT_SSH} "docker logs voice-assistant --since '${E2E_RUN_BEFORE}' 2>&1" 2>/dev/null || echo '')"
    printf '%s' "$logs" | grep -qE "$markers_re" && marked=1
    why="акт менял голос"
    if [ -n "${E2E_TTS_VOICE_BEFORE:-}" ]; then
        # #5548: голос до акта известен — сверяем сам выбор (сброс сессии меняет его без строки тула в журнале).
        now="$(_robot_tts_voice_state)"
        if [ "$now" != "$E2E_TTS_VOICE_BEFORE" ]; then
            marked=1
            if [ -n "$now" ]; then
                why="после акта голос ${now%%$'\x1f'*}/${now#*$'\x1f'}"
            else
                why="после акта голос не прочитан"
            fi
        fi
    fi
    if [ "$marked" = 0 ]; then
        log "🎙️ TTS: за прогон голос/провайдер не меняли — робот не трогаем"
        return 0
    fi
    if [ -n "${E2E_TTS_VOICE_BEFORE:-}" ]; then
        # Голос, прочитанный до акта (remember_robot_tts_voice), — id уходит base64-строкой.
        provider="${E2E_TTS_VOICE_BEFORE%%$'\x1f'*}"
        voice="${E2E_TTS_VOICE_BEFORE#*$'\x1f'}"
        voice_b64="$(printf '%s' "$voice" | base64 | tr -d '\n\r')"
        what="голос до акта"
    else
        provider="$(_ros2_param_value "$(_ros2_param_get_raw /tts_node provider)")"
        what="дефолт"
    fi
    # Имя провайдера уходит в командную строку как есть — только слово из строчных букв, цифр и «_».
    # Есть ли такой провайдер, решает каталог голосов на роботе (set_voice ответит provider_unknown).
    case "$provider" in
        "" | *[!a-z0-9_]*)
            log "❌ ВНИМАНИЕ: TTS — ${why}, но провайдер для возврата не прочитан ('${provider:-<пусто>}', ${what}) — голос НЕ возвращён, робот говорит голосом из акта!"
            return 0
            ;;
    esac
    verdict="$(_robot_set_voice "$provider" "$voice_b64")"
    case "$verdict" in
        OK*)
            if [ -n "$voice" ]; then
                log "🎙️ TTS: ${why} — возвращён голос до акта (set_voice в обход LLM): provider=$(printf '%s' "$verdict" | cut -f2) voice=$(printf '%s' "$verdict" | cut -f3)"
            else
                log "🎙️ TTS: ${why} — возвращён дефолт set_voice в обход LLM: provider=$(printf '%s' "$verdict" | cut -f2) voice=$(printf '%s' "$verdict" | cut -f3) (голос до акта не прочитан: ${E2E_TTS_VOICE_STATE_FILE})"
            fi
            ;;
        *)
            log "❌ ВНИМАНИЕ: TTS — ${what} (${provider}/${voice:-по умолчанию}) НЕ возвращён ($(printf '%s' "$verdict" | cut -f2-)), робот говорит голосом из акта!"
            log "   почини вручную: set_voice(voice=${voice:-default}, provider=${provider}) через scripts/music/live_check_mcp_call.py или фразой «Робот, говори голосом …»"
            ;;
    esac
}
