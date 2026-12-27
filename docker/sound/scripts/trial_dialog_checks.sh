#!/usr/bin/env bash
# Проверки хода диалога на Sound Pi в первом испытании Lyrical — раздел 4.3 «Ход диалога»
# docs/runbooks/lyrical-first-trial.md (#6302).
#
#   bash ~/rob_box_project/docker/sound/scripts/trial_dialog_checks.sh [--since 2m] [--nodes 10]
#   ssh ros2@10.1.1.22 'bash -s' < docker/sound/scripts/trial_dialog_checks.sh                # с ПК
#   ssh ros2@10.1.1.22 'bash -s -- --since 2m' < docker/sound/scripts/trial_dialog_checks.sh  # после действия
#
# Только чтение контейнера voice-assistant: docker inspect, docker logs, docker stats. Ничего не перезапускает и не
# пишет, в ROS не ходит, звука и движения нет. Текст не печатается — ни распознанный, ни из чата, ни ответы робота,
# ни аргументы тулов и тексты ошибок: только числа, имена узлов и тулов, статусы и классы исключений.
# Без --since — готовность, строки 1–4 и 8 таблицы, по журналу с последнего старта контейнера (после `docker
# restart` в журнале лежат и прошлые запуски с их остановкой). С --since — ещё строки 5–7 и 9 по окну после
# условленного действия: «Роббокс, привет», «который час в Токио?», сообщение боту или scripts/robot_dev/inject.sh (на
# просто «который час?» отвечает код, модель и её второй вызов так не проверить). Значение
# — как у `docker logs --since`: длительность (2m, 90s) или время RFC 3339. --nodes — сколько узлов стартует launch.
# Строка на проверку: «[N] что: PASS|WARN|FAIL|INFO — подробности». Код выхода 1, если есть FAIL, иначе 0.
set -uo pipefail

CONTAINER="${VOICE_CONTAINER:-voice-assistant}"
NODES=10
SINCE=""
while [ $# -gt 0 ]; do
    case "$1" in
        --since) SINCE="$2"; shift 2 ;;
        --nodes) NODES="$2"; shift 2 ;;
        *) sed -n '2,17p' "${BASH_SOURCE[0]:-/dev/null}" >&2; exit 2 ;;
    esac
done

# Скрипт идёт из stdin (`bash -s`): ни одна команда docker не должна читать его продолжение.
docker() {
    command docker "$@" </dev/null
}

FAILS=0
verdict() {
    printf '[%s] %s: %s — %s\n' "$1" "$2" "$3" "$4"
    if [ "$3" = "FAIL" ]; then
        FAILS=$((FAILS + 1))
    fi
}

finish() {
    printf 'итог: FAIL %s\n' "$FAILS"
    [ "$FAILS" -eq 0 ]
    exit
}

strip_ansi() {
    sed 's/\x1b\[[0-9;]*m//g'
}

count() {
    # count <текст> <шаблон grep -E>: сколько строк подходит.
    grep -c -E -- "$2" <<<"$1"
}

# Строки журнала для готовности. Журнал за несколько часов — десятки мегабайт: он читается один раз и сразу
# сужается фильтром (не `docker logs | grep -q`: под pipefail ранний выход grep даёт SIGPIPE писателю).
STARTUP_TTS="TTS provider_state → '[a-z_]+' \(.*reason: startup\)"
ASSEMBLY='\[assembly\] .*provider .* unavailable'
READY_MARKS='\]: process (started with pid|has died|has finished cleanly)|Traceback \(most recent call last\)'
READY_MARKS="$READY_MARKS|▶ Захват аудио запущен|dialog_node v2: personality|speaker_id_node ready"
READY_MARKS="$READY_MARKS|$STARTUP_TTS|/mcp/execute: аутентификация включена|$ASSEMBLY"

read_state() {
    local line
    line=$(docker inspect -f \
        '{{.State.Status}}|{{if .State.Health}}{{.State.Health.Status}}{{else}}none{{end}}|{{.State.StartedAt}}|{{.RestartCount}}|{{.Config.Image}}' \
        "$CONTAINER" 2>/dev/null) || line="absent|none|||"
    IFS='|' read -r STATUS HEALTH STARTED RESTARTS IMAGE <<<"$line"
    AGE_S=-1
    if [ -n "$STARTED" ]; then
        AGE_S=$(($(date -u +%s) - $(date -u -d "$STARTED" +%s)))
    fi
}

age_text() {
    if [ "$AGE_S" -lt 120 ]; then
        echo "работает ${AGE_S} с"
    else
        echo "работает $((AGE_S / 60)) мин"
    fi
}

last_probe() {
    # Последняя проба здоровья: код и вывод healthcheck_audio.sh (в нём нет текста людей).
    docker inspect -f '{{with .State.Health}}{{range .Log}}{{.ExitCode}} {{.Output}}{{"\n"}}{{end}}{{end}}' \
        "$CONTAINER" 2>/dev/null | grep . | tail -n 1 | tr -s ' \n' ' ' | cut -c1-160
}

check_health() {
    local detail
    detail="$(age_text), перезапусков $RESTARTS, образ ${IMAGE##*:}"
    case "$HEALTH" in
        healthy)
            verdict 1 "здоровье voice-assistant" PASS "healthy, $detail"
            ;;
        starting)
            if [ "$AGE_S" -lt 120 ]; then
                verdict 1 "здоровье voice-assistant" WARN "starting, моложе 2 мин — повторить; $detail"
            else
                verdict 1 "здоровье voice-assistant" FAIL "starting дольше 2 мин; $detail; проба: $(last_probe)"
            fi
            ;;
        unhealthy)
            verdict 1 "здоровье voice-assistant" FAIL "unhealthy, $detail; проба: $(last_probe)"
            ;;
        *)
            verdict 1 "здоровье voice-assistant" FAIL "у контейнера нет проверки здоровья; $detail"
            ;;
    esac
}

node_names() {
    # node_names <что сделал процесс>: имена узлов launch из «[INFO] [tts_node-4]: process …».
    grep -E -- "\]: process $1" <<<"$MARKS" | sed -E 's/.*\[([A-Za-z0-9_.]+)-[0-9]+\]: process .*/\1/'
}

check_nodes() {
    local started repeated died clean
    started=$(count "$MARKS" '\]: process started with pid')
    repeated=$(node_names 'started with pid' | sort | uniq -d | tr '\n' ' ')
    died=$(grep -E -- '\]: process has died \[pid [0-9]+, exit code' <<<"$MARKS" \
        | sed -E 's/.*\[([A-Za-z0-9_.]+)-[0-9]+\]: process has died \[pid [0-9]+, exit code (-?[0-9]+).*/\1(\2)/' \
        | sort | uniq -c | awk '{ printf "%s%s ", $2, ($1 > 1 ? "×" $1 : "") }')
    clean=$(node_names 'has finished cleanly' | sort -u | tr '\n' ' ')
    if [ -n "$died" ] || [ -n "$clean" ]; then
        verdict 2 "узлы голоса" FAIL "умерли (код): ${died:-нет}; вышли сами: ${clean:-нет}; стартов $started"
    elif [ "$started" -eq 0 ] && [ "$AGE_S" -ge 3600 ]; then
        verdict 2 "узлы голоса" WARN "строк старта нет — журнал мог уйти в ротацию (50 МБ × 4); смертей 0"
    elif [ "$started" -ne "$NODES" ] || [ -n "$repeated" ]; then
        verdict 2 "узлы голоса" FAIL "стартов $started, ждём $NODES; повторно: ${repeated:-нет}"
    else
        verdict 2 "узлы голоса" PASS "$started стартов по одному разу, смертей 0"
    fi
}

traceback_places() {
    # «узел файл:строка Класс» каждой трассы — без текста исключения: в нём бывают слова людей.
    docker logs --since "$STARTED" "$CONTAINER" 2>&1 | strip_ansi \
        | grep -A 80 -E 'Traceback \(most recent call last\)' | awk '
        {
            if (!match($0, /^\[[A-Za-z0-9_.]+-[0-9]+\] /)) {
                next
            }
            node = substr($0, 2, RLENGTH - 3)
            sub(/-[0-9]+$/, "", node)
            rest = substr($0, RLENGTH + 1)
            if (rest ~ /Traceback \(most recent call last\)/) {
                open[node] = 1
                where[node] = "?"
                next
            }
            if (!open[node]) {
                next
            }
            if (match(rest, /File "[^"]+", line [0-9]+/)) {
                place = substr(rest, RSTART + 6, RLENGTH - 6)
                sub(/", line /, ":", place)
                parts = split(place, piece, "/")
                where[node] = piece[parts]
                next
            }
            if (rest ~ /^(During handling|The above exception)/) {
                next
            }
            if (rest ~ /^[A-Za-z_][A-Za-z0-9_.]*(:|$)/) {
                kind = rest
                sub(/:.*/, "", kind)
                seen[node " " where[node] " " kind]++
                open[node] = 0
            }
        }
        END {
            for (key in seen) {
                printf "%s%s; ", key, (seen[key] > 1 ? " ×" seen[key] : "")
            }
        }'
}

check_tracebacks() {
    local tracebacks
    tracebacks=$(count "$MARKS" 'Traceback \(most recent call last\)')
    if [ "$tracebacks" -eq 0 ]; then
        verdict 3 "трассы Python" PASS "0 с последнего старта"
    else
        verdict 3 "трассы Python" FAIL "$tracebacks: $(traceback_places)"
    fi
}

check_startup() {
    local missing="" item pattern label provider assembly
    local -a lines=(
        '▶ Захват аудио запущен|audio_node: захват'
        'dialog_node v2: personality|dialog_node v2: personality'
        'speaker_id_node ready|speaker_id_node ready'
        "$STARTUP_TTS|tts_node: provider_state startup"
        '/mcp/execute: аутентификация включена|/mcp/execute: аутентификация'
    )
    for item in "${lines[@]}"; do
        pattern="${item%%|*}"
        label="${item#*|}"
        [ "$(count "$MARKS" "$pattern")" -gt 0 ] || missing="$missing «$label»"
    done
    provider=$(grep -E -- "$STARTUP_TTS" <<<"$MARKS" | tail -n 1 | sed -E "s/.*provider_state → '([a-z_]+)'.*/\1/")
    assembly=$(grep -E -- "$ASSEMBLY" <<<"$MARKS" \
        | sed -E "s/.*\[assembly\] ([^:]+): provider '?([^' ]+)'? unavailable.*/\1:\2/" | sort -u | tr '\n' ' ')
    if [ -n "$assembly" ]; then
        verdict 4 "строки старта" FAIL "[assembly] провайдер недоступен: ${assembly% } — ключи не дошли до контейнера?"
    elif [ -n "$missing" ] && [ "$AGE_S" -lt 120 ]; then
        verdict 4 "строки старта" WARN "пока нет:$missing — моложе 2 мин, повторить"
    elif [ -n "$missing" ]; then
        verdict 4 "строки старта" FAIL "нет:$missing"
    elif [ "$provider" != minimax ]; then
        verdict 4 "строки старта" WARN "пять есть, но озвучка на старте «$provider», а не minimax"
    else
        verdict 4 "строки старта" PASS "пять есть; озвучка на старте minimax; [assembly] без отказов"
    fi
}

to_mib() {
    # «1.77GiB» → 1812: целые МиБ из размера docker stats.
    awk -v size="$1" 'BEGIN {
        value = size + 0
        unit = size
        sub(/^[0-9.]+/, "", unit)
        if (unit == "GiB" || unit == "GB") value *= 1024
        else if (unit == "KiB" || unit == "kB") value /= 1024
        else if (unit == "B") value /= 1048576
        printf "%d", value
    }'
}

check_stats() {
    local line cpu usage mem_mib killed state
    line=$(docker stats --no-stream --format '{{.CPUPerc}}|{{.MemUsage}}' "$CONTAINER" 2>/dev/null)
    if [ -z "$line" ]; then
        verdict 8 "память и ЦП" FAIL "docker stats не ответил"
        return
    fi
    cpu=${line%%|*}
    cpu=${cpu%\%}
    usage=${line#*|}
    mem_mib=$(to_mib "${usage%% / *}")
    killed=$(count "$MARKS" 'exit code -9')
    state="ЦП ${cpu} % одного ядра, память ${usage}"
    if [ "$killed" -gt 0 ] || [ "$mem_mib" -gt 4096 ]; then
        verdict 8 "память и ЦП" FAIL "$state; exit code -9: $killed (норма: память до 2,5 ГиБ, отказ выше 4)"
    elif [ "$AGE_S" -lt 300 ]; then
        verdict 8 "память и ЦП" INFO "$state — моложе 5 мин, повторить в покое"
    elif [ "$mem_mib" -gt 2560 ] || awk -v cpu="$cpu" 'BEGIN { exit !(cpu + 0 > 80) }'; then
        verdict 8 "память и ЦП" WARN "$state — выше нормы (память до 2,5 ГиБ, ЦП до 80 %); в покое ли робот?"
    else
        verdict 8 "память и ЦП" PASS "$state"
    fi
}

summarize_window() {
    # Окно после действия → строки «ключ=значение»: ходы, реплики, тулы, озвучка, чат. Только числа и имена.
    local now_s
    now_s=$(date -u +%H:%M:%S | awk -F: '{ print $1 * 3600 + $2 * 60 + $3 }')
    awk -v now="$now_s" '
        function day_s(stamp) {
            return substr(stamp, 12, 2) * 3600 + substr(stamp, 15, 2) * 60 + substr(stamp, 18) + 0
        }
        function since(moment,    waited) {
            waited = now - moment
            return waited < 0 ? waited + 86400 : waited
        }
        function value(line, key) {
            if (!match(line, " " key "=[^ ]*")) {
                return ""
            }
            return substr(line, RSTART + length(key) + 2, RLENGTH - length(key) - 2)
        }
        function tool_after(line, mark,    rest) {
            rest = substr(line, index(line, mark) + length(mark))
            sub(/^[ \047]+/, "", rest)
            sub(/[ \047].*/, "", rest)
            return rest
        }
        # Итог хода: done/finished — ответ; finished на другой стадии — ход без ответа (голое имя робота);
        # done/done — запасной путь (query_fallback); остальное — отказ.
        function outcome(line) {
            if (value(line, "stage") == "done" && value(line, "status") == "finished") return "ok"
            if (value(line, "status") == "finished") return "quiet"
            if (value(line, "stage") == "done" && value(line, "status") == "done") return "fallback"
            return "bad"
        }
        function label(line) {
            return " " value(line, "stage") "/" value(line, "status") "(" value(line, "reason") ")"
        }
        { at = day_s($1) }
        /🎤 STT: / {
            if ($0 ~ /🎤 STT: \[TG:/) {
                chat_stt++
            } else {
                voice_stt++
            }
        }
        /📊 \[turn\] / && / agent=personality / {
            turns++
            result = outcome($0)
            if (result == "ok") finished++
            else other[result] = other[result] label($0)
            calls = value($0, "llm_calls") + 0
            if (calls > max_calls) max_calls = calls
            # ход кодом, без модели (llm_provider=-: стоп, «не узнаю по голосу») моделью не считается
            if (value($0, "llm_provider") != "-") models[value($0, "llm_provider")]++
            latency = value($0, "latency_ms")
            # от фразы до речи — по последнему ходу: его длительность и первая реплика Личности после него
            # (пара STT↔реплика в журнале не связана; в людном окне первая STT цеплялась к приветствию старта)
            last_turn_at = at
            last_latency = latency + 0
            last_voice = ""
        }
        /SpeechEvent / && / agent=personality / {
            id = value($0, "speech_id")
            if ($0 ~ /SpeechEvent synthesized /) {
                provider = value($0, "provider")
                if (provider != "prefetch" && !(id in synth)) {
                    synth[id] = provider
                    voices[provider]++
                }
                if (!(id in synth_at)) synth_at[id] = at
            } else if ($0 ~ /SpeechEvent started /) {
                if (!(id in started)) started[id] = at
                if (last_turn_at && last_voice == "" && at >= last_turn_at) last_voice = at
            } else if ($0 ~ /SpeechEvent finished /) {
                ended[id] = 1
                finished_speech++
                if (value($0, "spoken_chars") != value($0, "text_len")) short++
            } else if ($0 ~ /SpeechEvent cancelled /) {
                ended[id] = 1
                cancelled++
            } else if ($0 ~ /SpeechEvent rejected /) {
                ended[id] = 1
                rejected++
            }
        }
        /💀 [a-z_]+ помечен мёртвым/ {
            rest = substr($0, index($0, "💀 ") + length("💀 "))
            who = rest
            sub(/ .*/, "", who)
            kind = substr(rest, index(rest, "(") + 1)
            sub(/:.*/, "", kind)
            sub(/\).*/, "", kind)
            dead[who ":" kind]++
        }
        /📥 Запрос выполнения: / {
            asked[tool_after($0, "📥 Запрос выполнения: ")]++
            requests++
        }
        /✅ Инструмент [A-Za-z0-9_]+ выполнен успешно/ {
            name = tool_after($0, "Инструмент ")
            answered[name]++
            tool_ok[name]++
        }
        /⏳ Инструмент [A-Za-z0-9_]+ принят/ {
            answered[tool_after($0, "Инструмент ")]++
        }
        /❌ Инструмент [A-Za-z0-9_]+ завершился с ошибкой/ {
            name = tool_after($0, "Инструмент ")
            answered[name]++
            tool_failed[name]++
        }
        /🚫 (Slice|FSM) blocked / {
            name = tool_after($0, " blocked ")
            answered[name]++
            blocked[name]++
        }
        /🚫 Отклонён неаутентифицированный \/mcp\/execute/ {
            auth_rejected++
        }
        /❌ Ошибка (выполнения|парсинга JSON) запроса/ {
            server_errors++
        }
        /💬 \[tg-agent\] / {
            if ($0 ~ / decision=NotAddressed /) {
                not_addressed++
            } else if ($0 ~ / ход упал: /) {
                chat_turns++
                crash = substr($0, index($0, " ход упал: ") + length(" ход упал: "))
                sub(/:.*/, "", crash)
                chat_other["bad"] = chat_other["bad"] " упал(" crash ")"
            } else if ($0 ~ / turn=[^ ]+ stage=/) {
                chat_turns++
                chat_calls = value($0, "llm_calls")
                chat_model = value($0, "provider")
                result = outcome($0)
                if (result == "ok") chat_finished++
                else chat_other[result] = chat_other[result] label($0)
            }
        }
        END {
            for (id in synth_at) {
                if (!(id in started) && !(id in ended) && since(synth_at[id]) > 5) stuck++
            }
            for (id in started) {
                speeches++
                if (!(id in ended)) {
                    if (since(started[id]) > 30) silent_end++
                    else sounding++
                }
            }
            for (name in models) llm = llm name " "
            for (name in voices) tts = tts name "×" voices[name] " "
            for (key in dead) deaths = deaths key "×" dead[key] " "
            for (name in asked) {
                tools = tools name "×" asked[name] " "
                if (answered[name] + 0 < asked[name]) unanswered = unanswered name " "
            }
            for (name in tool_ok) ok_tools = ok_tools name " "
            for (name in tool_failed) failed_tools = failed_tools name " "
            for (name in blocked) blocked_tools = blocked_tools name " "
            print "voice_stt=" voice_stt + 0
            print "chat_stt=" chat_stt + 0
            print "turns=" turns + 0
            print "finished=" finished + 0
            print "quiet=" other["quiet"]
            print "fallback=" other["fallback"]
            print "bad=" other["bad"]
            print "max_calls=" max_calls + 0
            print "llm=" llm
            print "latency=" latency
            print "to_voice=" (last_voice != "" ? sprintf("%.1f", last_latency / 1000 + last_voice - last_turn_at) : "")
            print "speeches=" speeches + 0
            print "finished_speech=" finished_speech + 0
            print "short=" short + 0
            print "cancelled=" cancelled + 0
            print "rejected=" rejected + 0
            print "stuck=" stuck + 0
            print "silent_end=" silent_end + 0
            print "sounding=" sounding + 0
            print "tts=" tts
            print "deaths=" deaths
            print "requests=" requests + 0
            print "tools=" tools
            print "unanswered=" unanswered
            print "ok_tools=" ok_tools
            print "failed_tools=" failed_tools
            print "blocked_tools=" blocked_tools
            print "auth_rejected=" auth_rejected + 0
            print "server_errors=" server_errors + 0
            print "chat_turns=" chat_turns + 0
            print "chat_finished=" chat_finished + 0
            print "chat_quiet=" chat_other["quiet"]
            print "chat_fallback=" chat_other["fallback"]
            print "chat_bad=" chat_other["bad"]
            print "chat_calls=" chat_calls
            print "chat_model=" chat_model
            print "not_addressed=" not_addressed + 0
        }' <<<"$WINDOW"
}

declare -A W=()
read_window() {
    local raw key val
    if ! raw=$(docker logs --timestamps --since "$SINCE" "$CONTAINER" 2>&1); then
        verdict 5 "окно действия" FAIL "docker logs --since $SINCE: $(head -c 160 <<<"$raw")"
        return 1
    fi
    WINDOW=$(strip_ansi <<<"$raw")
    while IFS='=' read -r key val; do
        W[$key]="$val"
    done < <(summarize_window)
}

check_voice_turn() {
    local name="голосовой ход" chain
    chain="STT ${W[voice_stt]} → ходов Личности ${W[turns]} (finished ${W[finished]}${W[llm]:+, ${W[llm]% }}"
    chain="$chain${W[latency]:+, ${W[latency]} мс}) → реплик ${W[speeches]}, finished ${W[finished_speech]}"
    chain="$chain${W[to_voice]:+; от фразы до речи ≈ ${W[to_voice]} с (последний ход)}"
    if [ "${W[voice_stt]}" -eq 0 ] && [ "${W[turns]}" -eq 0 ]; then
        verdict 5 "$name" INFO "в окне нет ни «🎤 STT», ни хода Личности: если человек говорил — отказ (робот не слышит)"
    elif [ -n "${W[bad]}" ]; then
        verdict 5 "$name" FAIL "ход не кончился ответом:${W[bad]}; $chain"
    elif [ "${W[rejected]}" -gt 0 ] || [ "${W[stuck]}" -gt 0 ] || [ "${W[silent_end]}" -gt 0 ]; then
        verdict 5 "$name" FAIL "rejected ${W[rejected]}; synthesized без started дольше 5 с: ${W[stuck]}; started без конца дольше 30 с: ${W[silent_end]}; $chain"
    elif [ "${W[turns]}" -eq 0 ]; then
        verdict 5 "$name" WARN "STT есть, хода нет — фраза без имени робота? $chain"
    elif [ "${W[speeches]}" -eq 0 ] && [ "${W[finished]}" -gt 0 ]; then
        verdict 5 "$name" FAIL "ход finished, а речи нет (started 0); $chain"
    elif [ "${W[short]}" -gt 0 ]; then
        verdict 5 "$name" FAIL "spoken_chars ≠ text_len у ${W[short]}; $chain"
    elif [ "${W[sounding]}" -gt 0 ]; then
        verdict 5 "$name" WARN "реплика ещё звучит — повторить через полминуты; $chain"
    elif [ -n "${W[quiet]}${W[fallback]}" ] || [ "${W[cancelled]}" -gt 0 ] || { [ -n "${W[llm]}" ] && [ "${W[llm]}" != "deepseek " ]; }; then
        verdict 5 "$name" WARN "без ответа:${W[quiet]:- нет}; запасной путь:${W[fallback]:- нет}; оборвано реплик ${W[cancelled]}; модель ${W[llm]:-нет} (норма deepseek); $chain"
    elif awk -v delay="${W[to_voice]:-0}" 'BEGIN { exit !(delay + 0 > 10) }'; then
        verdict 5 "$name" WARN "речь позже 10 с после фразы; $chain"
    else
        verdict 5 "$name" PASS "$chain; spoken_chars = text_len"
    fi
}

check_tool() {
    local name="тул (/mcp/execute → /mcp/result)"
    if [ "${W[requests]}" -eq 0 ]; then
        verdict 6 "$name" INFO "тулов в окне не звали («Роббокс, который час в Токио?» — пункт 6)"
    elif [ "${W[auth_rejected]}" -gt 0 ] || [ "${W[server_errors]}" -gt 0 ]; then
        verdict 6 "$name" FAIL "отклонено без подписи: ${W[auth_rejected]}, ошибок mcp_server: ${W[server_errors]}; запросы: ${W[tools]% }"
    elif [ -n "${W[unanswered]}" ]; then
        verdict 6 "$name" FAIL "запрос без исхода: ${W[unanswered]% }; запросы: ${W[tools]% }"
    elif [[ " ${W[tools]}" == *" get_current_time×"* && " ${W[ok_tools]}" != *" get_current_time "* ]]; then
        verdict 6 "$name" FAIL "get_current_time не выполнен; ошибкой: ${W[failed_tools]:-нет}, заблокирован: ${W[blocked_tools]:-нет}"
    elif [ -n "${W[failed_tools]}" ] || [ -n "${W[blocked_tools]}" ]; then
        verdict 6 "$name" WARN "ошибкой: ${W[failed_tools]:-нет}; заблокирован: ${W[blocked_tools]:-нет}; запросы: ${W[tools]% }"
    elif [ "${W[max_calls]}" -lt 2 ] && [ "${W[chat_turns]}" -eq 0 ]; then
        verdict 6 "$name" WARN "выполнен: ${W[ok_tools]% }, но ход Личности без второго вызова модели: llm_calls=${W[max_calls]}"
    else
        verdict 6 "$name" PASS "выполнен успешно: ${W[ok_tools]% }; ход llm_calls=${W[max_calls]}"
    fi
}

check_voice_provider() {
    local name="озвучка" voices="${W[tts]% }"
    if [[ "${W[deaths]}" =~ :(TypeError|ImportError|ModuleNotFoundError|AttributeError|NameError|SyntaxError) ]]; then
        verdict 7 "$name" FAIL "помечен мёртвым по ошибке кода: ${W[deaths]% }; synthesized: ${voices:-нет}"
    elif [ -z "$voices" ]; then
        verdict 7 "$name" INFO "синтеза реплик Личности в окне нет${W[deaths]:+; помечены мёртвыми: ${W[deaths]% }}"
    elif [[ "$voices" != minimax×* || "$voices" == *" "* || -n "${W[deaths]}" ]]; then
        verdict 7 "$name" WARN "synthesized: $voices; помечены мёртвыми: ${W[deaths]:-нет} — сеть, не отказ: робот говорит запасной озвучкой"
    else
        verdict 7 "$name" PASS "synthesized: $voices"
    fi
}

check_chat() {
    local name="ход чата"
    if [ "${W[chat_turns]}" -eq 0 ]; then
        verdict 9 "$name" INFO "в окне хода чата нет (сообщений агентам, не роботу: ${W[not_addressed]}); ответ в чате — глазами"
    elif [ -n "${W[chat_bad]}" ]; then
        verdict 9 "$name" FAIL "ход чата не кончился ответом:${W[chat_bad]}"
    elif [ -n "${W[chat_quiet]}${W[chat_fallback]}" ]; then
        verdict 9 "$name" WARN "без ответа:${W[chat_quiet]:- нет}; запасной путь:${W[chat_fallback]:- нет}"
    else
        verdict 9 "$name" PASS "finished ×${W[chat_finished]}, llm_calls=${W[chat_calls]}, ${W[chat_model]}; ответ в чате — глазами"
    fi
}

read_state
printf 'Ход диалога: Sound Pi %s, %s UTC, %s с %s%s\n' "$(hostname)" "$(date -u +%FT%TZ)" "$CONTAINER" \
    "${STARTED:-?}" "${SINCE:+, окно действия --since $SINCE}"
if [ "$STATUS" != running ]; then
    verdict 1 "здоровье voice-assistant" FAIL "контейнер $STATUS${IMAGE:+, образ ${IMAGE##*:}} — остальное без смысла"
    finish
fi
MARKS=$(docker logs --timestamps --since "$STARTED" "$CONTAINER" 2>&1 | strip_ansi | grep -E -- "$READY_MARKS")
check_health
check_nodes
check_tracebacks
check_startup
WINDOW_READ=0
if [ -n "$SINCE" ] && read_window; then
    WINDOW_READ=1
    check_voice_turn
    check_tool
    check_voice_provider
fi
check_stats
if [ "$WINDOW_READ" -eq 1 ]; then
    check_chat
fi
finish
