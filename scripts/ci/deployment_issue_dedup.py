from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from datetime import datetime
from pathlib import Path
from typing import Iterable, Mapping

TIMESTAMP_RE = re.compile(r"\b\d{4}-\d{2}-\d{2}[tT]\d{2}:\d{2}:\d{2}(?:\.\d+)?[zZ]\b")
URL_RE = re.compile(r"https?://\S+")
IP_RE = re.compile(r"\b(?:\d{1,3}\.){3}\d{1,3}\b")
NUMBER_RE = re.compile(r"\b\d+\b")
WHITESPACE_RE = re.compile(r"\s+")
SIGNATURE_MARKER_RE = re.compile(r"<!--\s*deploy-signature:\s*(.*?)\s*-->")

CRITICAL_MATCH_RE = re.compile(
    # illegal instruction / sigill — glibc печатает «Illegal instruction» на
    # SIGILL (issue #5114, run 45019034598: controller_server умер
    # `[ros2run]: Illegal instruction`, а сканер логов это не считал critical).
    r"\b(critical|fatal|error|exception|traceback|failure)\b|failed to|segmentation fault|core dumped|illegal instruction|sigill",
    re.IGNORECASE,
)
WARNING_MATCH_RE = re.compile(r"\b(warn|warning)\b", re.IGNORECASE)

# Заголовок строки klog (cadvisor и прочие Go-демоны на k8s.io/klog):
#   I1019 20:55:15.630362       1 gce.go:45] Error while reading product_name: ...
# Первая буква — уровень, который выставил сам эмиттер: I(nfo), W(arning), E(rror),
# F(atal). Слова «Error» / «failed to» в тексте I- и W-строки не делают её ошибкой
# (issue #3664 п.1: INFO-проба GCE-провайдера cadvisor давала critical на каждом
# деплое — на Raspberry Pi нет /sys/class/dmi/id/product_name и не будет).
KLOG_LINE_RE = re.compile(r"^([IWEF])\d{4} \d{2}:\d{2}:\d{2}\.\d+\s+\d+ \S+:\d+\]")
# Уровень в начале строки ROS 2 / RTAB-Map: «[INFO] …», «[node-6] [WARN] …», «[rtabmap-2] [ WARN] (…)».
# Перед уровнем — не больше одного префикса процесса ``ros2 launch`` (``[имя-N]``); сводка health_monitor
# («[health_monitor-3]   [ERROR] node (5s ago): …») тоже подходит: уровень в ней — уровень исходной строки.
ROS_LEVEL_RE = re.compile(r"^(?:\[[^\]\s]+\]\s+)?\[\s*(DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\s*\]")
ROS_LEVELS = {"DEBUG": "D", "INFO": "I", "WARN": "W", "WARNING": "W", "ERROR": "E", "FATAL": "F"}

# Строки, которые по тексту похожи на ошибку, но относятся к ИЗВЕСТНЫМ проблемам
# мониторинга, у каждой из которых есть своя issue. Они понижаются с critical до
# warning: остаются в отчёте шага «Check Container Logs» (WARNINGS), но
# critical_count не растёт, и «🚨 Deploy issues» из-за них не заводится.
# Правило узкое: любая другая ошибка того же контейнера остаётся critical.
# Когда проблема закрыта, строку отсюда нужно удалить — иначе рецидив будет молчать
# как warning.
CRITICAL_DEMOTED_TO_WARNING = [
    # #4484, staging 45414643521: исходный WARN stt_node о таймауте облачного RPC.
    r"^(?:\[stt_node-\d+\] )?\[WARN\] \[\d+\.\d+\] \[stt_node\]: ⚠️ \[issue 1477\] "
    r"stream error: StatusCode\.DEADLINE_EXCEEDED Deadline Exceeded "
    r"\[#2924 phase=\w+ responses=\d+ partials=\d+ eou=\d+ segments=\d+ stream=\[[^\[\]\r\n]*\]\]$",
    # #3659: promtail 2.9.2 (docker_sd) говорит с Docker API 1.42, а Docker 29
    # требует >= 1.44: "component=docker_discovery msg=\"Unable to refresh target
    # groups\" err=\"... client version 1.42 is too old ...\"". Логи контейнеров не
    # доезжают в Loki, но сами контейнеры здоровы. Привязано к docker_discovery
    # promtail: то же сообщение от приложения, которое ходит в Docker SDK, —
    # настоящий сбой и остаётся critical.
    r"component=docker_discovery.*client version \d+\.\d+ is too old",
    # tts_node помечает провайдера мёртвым на 30 с после ОДНОГО провала потока (issue #4540,
    # run 42475127085: "💀 minimax помечен мёртвым на 30s (Exception: MiniMax stream: нет
    # звука ...)"). Строку пишет сам tts_node уровнем WARN (tts_node.py:3046), речь в эти 30 с
    # идёт запасным провайдером, а слово «Exception» — лишь тип пойманной ошибки в скобках.
    # Узко: ровно 30s. Постоянный отказ (ключ/квота, 300 s) и растущий TTL серии сбоев
    # остаются critical — это уже не «один сорвавшийся поток».
    r"\[tts_node\]: 💀 \w+ помечен мёртвым на 30s \(",
    # #6150, выкатка №50 (run 50115600843): rmw_zenoh_cpp пишет ERROR, когда выборка темы приходит в обработчик
    # подписки, которую узел в этот миг снимает: proximity_guard снимает слушателя TF, получив позу лидара
    # («слушатель TF снят» — в ту же миллисекунду). Одна строка на событие, узел работает дальше: за сутки на
    # Main Pi таких строк две, обе в эту выкатку (proximity-guard и rtabmap). Узко: только это сообщение
    # слоя rmw; остальные ошибки rmw_zenoh_cpp остаются critical.
    r"\[rmw_zenoh_cpp\]: SubscriberCallback triggered over \S+",
    # Выкатка №79 (run 50351263623, 18.12.2026): rtabmap уровнем WARN раз в секунду отвергал замыкание на метку
    # («Rejecting localization (5430 <-> -21) … wrong loop closure … abs error=0.133272 m»). Слово «error» в тексте
    # делало строку critical: выкатка краснела и заводила карточку #6247, хотя rtabmap она не пересоздавала. Робот в
    # ложной позе — дело заслонки меток (docker/main/scripts/rtabmap/tag_gate.py) и сторожа здоровья, не гейта выкатки
    # (решение хозяина навигации, 18.12.2026). Узко: только эта строка Rtabmap.cpp::process(); ERROR и FATAL rtabmap
    # остаются critical.
    r"Rtabmap\.cpp:\d+::process\(\) Rejecting localization \(\d+ <-> -?\d+\) in this iteration because a wrong loop "
    r"closure has been detected after graph optimization",
]

# Окно «proximity_guard стартовал слепым»: нода при старте первым тиком пишет ERROR «нет свежих
# скана или одометрии» (инициализация _blind_logged=False, данные ещё не дошли), через 1-5 с
# INFO «скан и одометрия идут — зона под контролем». Так в 23 из 24 деплоев карточек #4437,
# #4484, #4521, #4540 (24-й оборвал замок HIL) — одна и та же строка тянула «🚨 Deploy issues» каждый день. Критичным
# остаётся ТОЛЬКО то, что не оправилось: решает последняя из двух строк в дампе. Если после
# ошибки зона снова не под контролем (лидар или одометрия реально пропали) — critical, как раньше.
PROXIMITY_BLIND_RE = re.compile(r"\[proximity_guard\]: .*нет свежих скана или одометрии", re.IGNORECASE)
PROXIMITY_RECOVERED_RE = re.compile(r"\[proximity_guard\]: .*скан и одометрия идут — зона под контролем", re.IGNORECASE)
PROXIMITY_BLIND_DEMOTION = r"\[proximity_guard\]: .*нет свежих скана или одометрии"
# Эхо health_monitor — не лог самой ноды. print_report режет msg до 60 символов и
# переписывает строку как `[LEVEL] <node> (Ns ago): <msg[:60]>`
# (health_monitor.py:136-137), поэтому после `]` идёт ` (42s ago)`, а не `:`.
# PROXIMITY_BLIND_RE это не матчит. Класс отдельный: эхо — дубль собственной строки
# ноды, если она в дампе есть, и самостоятельный critical, если её нет. Само эхо
# никогда не двигает окно возврата (возврат виден только из полной строки ноды).
#
# Собственная строка ищется и в дампах соседних контейнеров того же Pi
# (``sibling_logs``): защита с 04.11 живёт в контейнере ``proximity-guard``, а
# health_monitor — в ``perception``, и в один дамп они не попадают никогда. Без
# соседей правило выше работало только в тестах: деплой 08.12 (run 48077579766)
# покраснел на одном эхе, хотя в ``proximity-guard`` рядом стояли и строка
# слепоты, и возврат через 4 с. Судьбу самой слепоты эхо не решает — её решает
# дамп ``proximity-guard``: не оправилась — critical там, одним пунктом.
HEALTH_MONITOR_PROXIMITY_ECHO_RE = re.compile(
    r"\[(?:ERROR|FATAL|WARN)\] proximity_guard \(\d+s ago\): .*нет свежих скана или одометрии",
    re.IGNORECASE,
)

# Окно старта zenoh-роутера (issue #5124, run 45040975024): роутер в первые секунды
# пишет ERROR «Error propagating <kind> @<zid>/router/**: cannot get index ...» —
# gossip успел объявить лицо и потерять его, пока сеть ещё пуста. Одна такая строка
# в пределах ~10 с после строки старта того же процесса — warning. Вне окна и без
# строки старта в дампе класс остаётся critical: шторм переподключений посреди
# работы (16.11, 18.11 — сотни строк) должен по-прежнему красить деплой.
# Узко: только модуль zenoh::net::routing::hat::router и только propagation на
# /router/**. Другие контейнеры и другие сообщения zenoh правило не касается.
# zenohd красит вывод: тусклая метка времени, цвет уровня, тусклые имя модуля и
# двоеточие после него (\x1b[2mzenohd\x1b[0m\x1b[2m:\x1b[0m). docker logs без -t
# эти коды не снимает, и в дамп деплоя они доезжают как есть (run 45040975024).
_ANSI = r"(?:\x1b\[[0-9;]*m)*"
ZENOH_ROUTER_START_RE = re.compile(rf"zenohd{_ANSI} v|Zenoh can be reached at:")
# После «@» слэш НЕОБЯЗАТЕЛЕН: боевой лог пишет «@/<zid>/router/**» (run 45040975024,
# строка 3091), первый вариант шаблона ждал «@<hex>» и реальную строку не ловил.
# ZID не привязан к hex — требуется только «@/?<что-то>/router/**».
ZENOH_ROUTER_PROPAGATION_RE = re.compile(
    rf"zenoh::net::routing::hat::router::{_ANSI}\w+{_ANSI}:{_ANSI}\s+"
    rf"Error propagating \w+ @/?\S+?/router/\*\*"
)
ZENOH_ROUTER_STARTUP_WINDOW_SEC = 10.0
# Имена контейнеров zenoh-роутера в репо: compose-сервис ``zenoh-router``
# (docker/main, docker/sim), container_name ``zenoh-router-vision`` /
# ``zenoh-router-sound``, сим ``${SIM_PREFIX}-zenoh-router``, диагностика
# ``zenoh-router-local``. Образ — ``eclipse/zenoh`` (zenohd внутри).
# Правило окна применяется только к ним: та же строка propagation из
# voice-assistant / nav2 — не транзиент роутера и остаётся critical.
ZENOH_ROUTER_CONTAINER_MARKERS = ("zenoh-router", "zenohd", "eclipse/zenoh")
# Пометка в summary finding: понижение не молчит, в сводке видно, что это
# стартовый транзиент, а не глухая ошибка.
ZENOH_ROUTER_STARTUP_SUMMARY = "Стартовый транзиент zenoh-роутера (окно старта, не отказ)"

# Стартовая гонка TF у icp_odometry (#6926, выкатка №10, run 51055930153): выкатка пересоздаёт на Main Pi
# rtabmap и robot-state-publisher в одну секунду, и первый скан лидара доходит до icp_odometry раньше дерева TF
# («"base_footprint" passed to lookupTransform argument target_frame does not exist»). Узел пишет ERROR
# «TF of received laser scan topic at time <t>s is not set, aborting odometry update» — пропущен один скан, через
# секунды одометрия идёт (в run 51055930153 после 12:22:13Z ERROR в rtabmap 0). health_monitor в `perception`
# повторяет строку эхом, обрезав до 60 символов, — так она и покрасила выкатку. Окно решает дамп (ADR-0148):
# метка скана <t> не позже ICP_TF_STARTUP_WINDOW_SEC после самой ранней метки ROS ДРУГОЙ строки того же дампа —
# warning. Позже окна (TF пропал посреди работы: узел пишет строку на каждый скан, сводка health_monitor несёт
# свежую метку) и дамп без чужих меток ROS (одна строка сама по себе) — critical, как раньше.
ICP_TF_ABORT_RE = re.compile(
    r"rtabmap\.icp_odometry\]?(?: \(\d+s ago\))?: TF of received laser scan topic at time (\d+(?:\.\d+)?)s"
)
# Метка ROS 2 в строке узла: «[INFO] [1797942128.947424254] [health_monitor]: …» (после снятия ANSI).
ROS_STAMP_RE = re.compile(r"\[(?:DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\] \[(\d{9,}\.\d+)\]")
ICP_TF_STARTUP_WINDOW_SEC = 30.0
# Скан может быть снят чуть раньше первой строки лога узла (параметры печатаются до подписки) — небольшой запас назад.
ICP_TF_STARTUP_LEAD_SEC = 5.0


def is_zenoh_router_container(container: str) -> bool:
    """Контейнер — zenoh-роутер по имени, как их зовут compose и диагностика.

    Маркеры те же, что в репо: ``zenoh-router`` (main/vision/sound/sim),
    ``zenohd``, образ ``eclipse/zenoh``. Пустое имя — не роутер: без имени
    контейнера окно не открывается (issue #5124, правило узкое).
    """
    name = container.lower()
    return any(marker in name for marker in ZENOH_ROUTER_CONTAINER_MARKERS)


CRITICAL_EXCLUDE_COMMON = [
    r"without error",
    r"✓ error:",
    r"^=== .*critical errors ===$",
    r"scouting delay elapsed",
    r"could not inspect container",
    r"could not fetch logs",
    r"no such container",
    r"error sending batch.*loki.*push",
    r"post.*loki.*push",
    r"context deadline exceeded",
    r"dial tcp.*3100.*no route to host",
    r"undeclare unknown subscriber",
    r"undeclare unknown queryable",
    r"zeroconf: failed to create client: daemon not running",
    # Voice-assistant readiness line: "Missing critical SynthDefs: none"
    # means ALL critical SynthDefs are present — the word "critical" alone
    # must not trigger a deployment-critical issue (retro 15.08 t_a14ac65d).
    r"missing critical synthdefs: none",
    # Voice-assistant startup race (issue #1520, deploy round-178 /
    # run 32573594346): validate_music_stack.py is invoked 5s after
    # sclang starts, but sclang needs ~20s to (a) wait for scsynth
    # alive-thread, (b) register the OSCdef, (c) sequentially preload
    # ~38 .scd SynthDefs (Renardo's startupSynths + customSynths). At
    # the 5s mark `/tmp/sclang.log` is still empty (sclang hasn't
    # written its first "sclang started" line yet), so load_sclang_health
    # reports "Log file not found" and ALL critical SynthDefs as missing
    # — even though the music stack comes up healthy right after. Real
    # health shows up at the next deploy run once sclang's preload loop
    # has flushed. TTS/STT/voice flow is unaffected (sclang is on a
    # separate code path from tts_node / stt_node). The race is closed
    # in start_voice_assistant.sh (wait for OSCdef registration, capped
    # at 30s), this exclude is the defence-in-depth for slow runners.
    # The previous rule `missing critical synthdefs: none` covered the
    # healthy variant; the lookahead `(?!none\b)` keeps the
    # healthy-positive case caught by that earlier rule and excludes
    # every non-empty missing-list echo.
    #
    # 🔴 UPDATE (live incident 21.09.2026, Vision Pi): the underlying race
    # had a SECOND root cause beyond the 30s-cap timing above — the
    # start_voice_assistant.sh wait loop only waited for "FoxDot OSCdef
    # registered" + a blind 3s sleep, but the actual preload (63 SynthDefs,
    # ~0.3-0.8s each with a Server.sync after every one) can take far
    # longer than 3s and starts right after that marker. On top of that,
    # music_stack_validation.py's _LOADED_SYNTH_RE was still matching the
    # OLD log line "SynthDef preload ok: X" — foxdot_init.sc had switched
    # to "SynthDef in scsynth: X" back on the 30.08 live-fix — so the
    # validator reported every loaded critical SynthDef as missing even on
    # a full, successful preload. Both are fixed now: the wait loop polls
    # for the real completion marker "SynthDef preload finished:" (cap
    # raised to 60s), and the regex accepts both log formats (see
    # music_stack_validation.py::_LOADED_SYNTH_RE). This exclusion stays as
    # a harmless defence-in-depth layer for the remaining legitimate race
    # (sclang still mid-preload when validate_music_stack.py runs on an
    # exceptionally slow cold start) — it should fire far less often now
    # that the actual root causes are gone.
    r"missing critical synthdefs: (?!none\b)",
    # Same race (issue #1520): validate_music_stack.py prints
    # `Log file not found: <path>` when sclang hasn't yet written
    # /tmp/sclang.log. The bash harness's own "Music stack validation
    # found non-critical errors" line is the upstream signal — the
    # validator's "Log file not found" is the root cause echo, not a
    # new failure mode. Excluded so the deploy gate only sees the
    # post-sclang-warning content, which is what the operator
    # actually needs to triage.
    #
    # Same 21.09.2026 update as above applies here — still kept as
    # defence-in-depth, expected to fire only on genuinely slow cold starts
    # now that the wait loop waits for the real preload-finished marker.
    r"log file not found: .*sclang\.log",
    # BrokenPipeError from `ros2 topic list | head` in start_nav2_direct.sh:
    # head closes the pipe after the first line, ros2cli prints a traceback —
    # benign, the topic was found (retro 15.08 t_a14ac65d).
    r"brokenpipeerror: \[errno 32\] broken pipe",
    # The bare traceback header carries no signal by itself; the exception
    # line that follows (e.g. "BrokenPipeError:", "ModuleNotFoundError:")
    # still matches CRITICAL_MATCH_RE via "error" and is reported unless it
    # is explicitly excluded above. This lets us exclude pipe-noise without
    # hiding real Python crash tracebacks.
    r"^traceback \(most recent call last\):$",
    # Clock-skew noise: zenoh router replaces the offending timestamp and
    # forwards the message — data is not lost, so this is not an outage.
    # Root cause is NTP desync between Pis (see scripts/maintenance/sync_time.sh).
    r"error treating timestamp for received data",
    # ALSA/jackd noise: Invalid CTL on dmix_respeaker is a benign control
    # probe failure, not an audio outage (retro 12.08 t_d3e44336).
    r"alsa lib control\.c.*invalid ctl",
    r"dmix_respeaker",
    # JACK RT-thread transient error (issue #1368): jackd logs
    # "JackAudioDriver::ProcessGraphAsyncMaster: Process error" whenever a
    # single DSP cycle overruns the period (typically the scsynth client
    # under ALSA dmix without realtime scheduling, see
    # docker/sound/scripts/supercollider/start_supercollider.sh). jackd
    # drops the cycle and recovers automatically — scsynth stays up and
    # music/TTS keep flowing. Deploy gate must not flag this as critical.
    r"jackaudiodriver::processgraphasyncmaster: process error",
    # SuperCollider startup noise (issue #778, #672, #840): Renardo/FoxDot
    # sends /g_new before scsynth finished allocating group IDs. The music
    # stack comes up healthy afterwards (voice-assistant reports
    # "Music stack healthy" / "sclang готов" / "Missing critical SynthDefs:
    # none"), so this is a benign startup race, not an audio outage.
    #
    # NOTE (issue #1363): since scsynth is now started with `-l 32` (matches
    # sclang's default of 32 max logins), the negative-node-ID mismatch no
    # longer occurs. The exclusion below remains as a defensive measure for
    # legacy deployments / manual scsynth invocations where the maxLogins
    # default of 64 still leaks negative IDs into the log. Once every
    # deployment uses `-l 32` we can drop the exclusion.
    r"failure in server /g_new negative node ids are reserved",
    # External MiniMax quota/auth (issue #1193): error 2056 "Token Plan usage
    # limit reached" is a billing limit, not a code bug. TTS chain falls back
    # to Yandex/Silero, so the robot keeps speaking. e2e-process already
    # treats 2056 as infra-fail — the deploy gate must not file a critical
    # issue for it.
    r"minimax api error 2056",
    r"token plan usage limit",
    # Error 2054 — MiniMax bad-request "voice" (no detailed status_msg, but the
    # pattern matches 2042/20132 family: voice_id invalid). tts_node falls back
    # to the next provider, robot keeps speaking. Deploy gate seen at it as a
    # critical_log false-positive on the fully-green round-129 run 32115362102
    # (issue #1364, retro 18.08): one transient 4xx at startup, e2e passed
    # with the primary voice (`✅ TTS: основной голос без fallback`). Add the
    # same exclusion pattern so the deploy detector does not open noise issues
    # for this transient. Real voice-config bugs (wrong voice_id, missing
    # voice in registry) WILL still be caught by the mcp_server validation
    # chain + e2e voice check.
    r"minimax api error 2054",
    # Python shutdown noise (nav2): "_io.TextIOWrapper ... Exception ignored
    # in:" is printed when the interpreter closes stdout while a pipe reader
    # (e.g. `ros2 topic list | head`) already hung up. Benign — the follow-up
    # BrokenPipeError line is already excluded above (retro 15.08 t_a14ac65d).
    r"exception ignored in:",
    # dialog_node INFO success echo: "process_input returned: ... error=None"
    # is the normal turn-completion line — error=None means NO error. The bare
    # \berror\b matcher hits "error=None" and would file a false deploy-critical
    # issue on a fully green round (retro 15.08 t_29230e6f, issue #1335: deploy
    # run 31886490619 SUCCESS + E2E SUCCESS, yet issue created; same for
    # round-129 run 32115362102 / issue #1364).
    r"error\s*=\s*none",
    r"error\s*:\s*none",
    # SuperCollider headless scsynth (issue #1485, deploy round-165): music
    # skill / FoxDot send /s_new for SynthDefs that ship with renardo but are
    # not pre-loaded in the headless scsynth image (notably `rhpiano`). The
    # "*** ERROR: SynthDef rhpiano not found" + "FAILURE IN SERVER /s_new
    # SynthDef not found" pair is benign — the music stack stays healthy and
    # TTS/voice flow continues. Real deployment failures still surface
    # because other scsynth-side errors (JackAudioDriver, sclang crashes,
    # rt-failures) keep their CRITICAL severity. The audio music-pipeline
    # team can address the underlying preload separately.
    r"error: synthdef \S+ not found",
    r"failure in server /s_new synthdef not found",
    # SuperCollider startup noise (issue #1802, deploy run 33395279992 31.08):
    # FoxDot/Renardo cleanup path sends `/n_free Node <id>` for SynthDef
    # nodes that were already freed by sclang during the headless shutdown
    # sequence (node <id> not found is the expected reply). The scsynth
    # server logs `FAILURE IN SERVER /n_free Node <id> not found` and the
    # `failure` keyword trips CRITICAL_MATCH_RE → false deploy-critical on
    # fully-green runs (Vision Pi supercollider + voice-assistant both stay
    # healthy: 189 topics, container_status=true, music stack degraded-but-
    # usable). Real scsynth crashes still match a different wording
    # (`Exception in Server...`) which is NOT covered here, so genuine
    # outages are still surfaced. Narrowed to `/n_free` so unrelated
    # FAILURE IN SERVER lines (e.g. group/free races on /g_free) are still
    # reported — those need an operator's eye.
    r"failure in server /n_free node \S+ not found",
    # Voice-assistant bootstrap echo (issue #1802, deploy run 33395279992
    # 31.08): start_voice_assistant.sh prints `⚠ Music stack validation
    # found non-critical errors (degraded but usable)` whenever
    # validate_music_stack.py exits non-zero but did not declare a fatal
    # sclang crash — see docker/sound/scripts/voice_assistant/start_voice_
    # assistant.sh:138 and src/rob_box_voice/scripts/validate_music_stack.py
    # (returns 1 on degraded mode). The container is INTENTIONALLY
    # continuing with a degraded music stack; voice/TTS/STT stay healthy
    # (Voice Pi container_status=true + 189 ROS2 topics). The plain word
    # `errors` in the wrapper's own status line trips CRITICAL_MATCH_RE
    # and was causing a deploy-critical issue to be filed on every
    # staging run. Excluded here as the operator-facing tier of the
    # earlier `missing critical synthdefs: none` / `log file not found:
    # sclang.log` exclusions (all part of the same retro 15.08 t_a14ac65d
    # sclang-preload race). The positive `✓ Music stack validation
    # passed` line on the happy path is a normal boot log with no
    # `error`/`critical`/`failure` keyword and therefore never matched
    # CRITICAL_MATCH_RE in the first place — it needs no exclusion.
    r"music stack validation found non-critical errors",
    # vesc_hardware_interface transient startup segfault (issue #1593,
    # deploy run 32771845791 24.08 / kanban t_efc1a364). libvesc_hardware_interface.so
    # starts CanInterface::receiveLoop() in parallel with hardware activate(),
    # so VescHandler::processCanFrame() can be called on a not-yet-initialised
    # VescHandler and dereferences a null pointer. Docker compose restart
    # policy (`unless-stopped` on the ros2-control service) brings the
    # container up on the second attempt and the controller_manager runs
    # fine (verified live: /joint_states 50 Hz, /diff_drive_controller/odom
    # publishing, ros2_control_node process at ~5% CPU). The deploy detector
    # must not file a critical issue for this transient — the actual race
    # is a vesc_nexus submodule bug (krikz/vesc_nexus@release/v1.0.0) and is
    # tracked separately. The exclusion patterns are intentionally narrow
    # (one pattern per stack-frame line; extract_relevant_log_line matches
    # each line independently and `re.search` does not cross newlines by
    # default). Bare "Segmentation fault" lines without these signatures
    # still match CRITICAL_MATCH_RE and are reported.
    r"libvesc_hardware_interface\.so.*receiveloop",
    r"libvesc_hardware_interface\.so.*processcanframe",
    # The bare SIGSEGV line that pairs with the libvesc_hardware_interface.so
    # stack frames above. Glibc on aarch64 prints this exact wording
    # ("Segmentation fault (Address not mapped to object [(nil)])") for a
    # NULL-pointer dereference, which is what the vesc race produces. We
    # silence it here ONLY when a libvesc_hardware_interface.so frame has
    # already been seen in the same log dump; the multi-line scan in
    # `extract_relevant_log_line` (see _vesc_segfault_window_active())
    # gates this rule on that precondition. A non-vesc segfault on the
    # same hardware produces a different stack trace (librtabmap_core.so,
    # libc backtrace, etc.) which does NOT carry libvesc_hardware_
    # interface.so frames, so this rule is skipped for those and the
    # operator still sees the deploy-fail issue. This avoids the false
    # positive filed by deploy run 32771845791 (issue #1593, kanban
    # t_efc1a364) on every staging deploy until the underlying
    # vesc_nexus submodule race is fixed.
    r"segmentation fault \(address not mapped to object \[\(nil\)\]\)",
    # `[ros2run]: Segmentation fault` is the python-ros2run wrapper's own
    # echo after the ros2_control_node child process exits with SIGSEGV —
    # it carries no extra diagnostic and always accompanies the libvesc_
    # stack-trace frames above, so silencing it is consistent with the
    # transient segfault exclusion. The bare "Segmentation fault (...)"
    # line itself is silenced via the main-scope vesc_segfault_window
    # exclusion below (CRITICAL_EXCLUDE_BY_SCOPE['main']), which uses a
    # multi-line scan to require a libvesc_hardware_interface.so frame
    # in the preceding lines of the same log dump.
    r"\[ros2run\]: segmentation fault",
    # SuperCollider /n_free Node ... not found (deploy run 33335300188,
    # 30.08 21:07, kanban t_fe19566c, issue #1737): sibling of the
    # /s_new SynthDef not found rule above. FoxDot / Renardo sends
    # /n_free for nodes that the headless scsynth image never allocated
    # (the client/server log the missing-id echo as "FAILURE IN SERVER
    # /n_free Node <num> not found"), then immediately schedules a new
    # node and music keeps flowing. Same exclusion class as issue
    # #1485 - the audio music-pipeline team tracks the underlying
    # preload separately; the deploy gate must not file a critical
    # issue every time it repeats.
    r"failure in server /n_free node \d+ not found",
    # dialog_node user_input echo (deploy run 33308557595, 30.08
    # 11:17, kanban t_fe19566c, issue #1737): dialog_node logs the
    # entire `user_input='...'` payload it forwards to the LLM, so a
    # user who literally said the words "[CRITICAL]" / "[ERROR]" /
    # "traceback" in a sentence gets that text echoed verbatim into
    # the container log (e.g. `[Spkr:Den] [CRITICAL] ...`). The
    # bare-word CRITICAL_MATCH_RE then flags the line as a
    # deploy-critical issue even though no system error happened -
    # the robot is happily processing a turn. Excluding every
    # `user_input='` echo makes the rule tight (LLM payload is
    # structured; a real dialog_node crash shows up in a different
    # log shape, e.g. `Traceback (most recent call last):` followed by
    # a Python exception line that does NOT match `user_input='`).
    #
    # Issue #1834 (deploy run 33450019127, 31.08 23:17, kanban
    # t_65a41c8c): dialog_node formats the same payload via
    # `{user_input!r}` (Python repr, see dialogue_node.py:4557).
    # Python's repr() picks SINGLE quotes by default but switches to
    # DOUBLE quotes whenever the string contains a `'` and no `"` -
    # so a retry-cycle system-reminder like
    # `"[Speaker:unknown] [CRITICAL] ...'` (yes, an unescaped `'` from
    # the LLM-side raw text on a "НЕ вызвал ни один" line) ends up
    # logged as `user_input="[Speaker:unknown] [CRITICAL] ..."`. The
    # original rule `r"user_input='"` does not match, and the
    # deploy-gate files a critical_log issue on an otherwise green
    # run (Vision Pi all containers healthy + 210 ROS2 topics). The
    # character class `['"]` covers both quote styles uniformly and
    # keeps the rule tight (a real Python crash still shows up as a
    # `Traceback (most recent call last):` header followed by an
    # exception line that does not contain `user_input=...`).
    r"""user_input=['"]""",
    # dialog_node synthetic-retreat log line (deploy run 34908172365,
    # 14.09 23:17, issue #2462 / z-{e2e}/test-round-395): the DJ Bug B
    # synchronous retry path emits a single-shot
    # `_dispatch_turn(raw_user_command=user_input, is_synthetic=True)`
    # whose reminder payload is `[CRITICAL] В прошлом цикле ты НЕ вызвал
    # compose_music` (see dialogue_node.py:_build_dj_retry_prompt).
    # rclpy prints that user_input as a turn-start line in the form
    # `[dialog_node-N]   [<pid>] user: '<payload>'` (the `[<pid>]`
    # slot is the logger's process-id formatter; the value varies per
    # container restart). The CRITICAL_MATCH_RE `\bcritical\b` part of
    # that line is purely the reminder text, not a deployment failure
    # — the music guard itself is intentionally escalating the LLM
    # (issue #992 Bug C), and a successful follow-up turn is logged a
    # few lines later without errors. The exclusion is scoped to the
    # `[CRITICAL]` marker + `не вызвал`/`ни один` phrasing so a real
    # dialog_node crash on the same container (which prints a
    # `Traceback (most recent call last):` header followed by an
    # exception line) is still reported. The negative test
    # `test_dialogue_node_dj_retry_critical_reminder_still_reports_real_traceback`
    # locks the safety net.
    r"\[dialogue_node-\d+\]\s+\[\d+\]\s+user:\s*'\[Speaker:[^\]]+\]\s+\[CRITICAL\][^']*не вызвал",
    # Music-stack validator self-report (deploy runs 33330895761 /
    # 33335300188, 30.08 19:31 / 21:07, kanban t_fe19566c, issue
    # #1737): start_voice_assistant.sh runs validate_music_stack.py
    # right after sclang starts and prints "Music stack validation
    # found non-critical errors (degraded but usable)" when sclang has
    # not finished its SynthDef preload yet (same root cause as the
    # `missing critical synthdefs: ...` race already excluded above,
    # see issue #1520). The validator itself already downgraded the
    # severity ("non-critical", "degraded but usable") and the bash
    # harness continues - but the regex still flags the literal
    # "critical" and "errors" words in the message and would open a
    # deploy-critical issue on every green run until sclang finishes
    # preloading.
    r"music stack validation found non-critical errors \(degraded but usable\)",
    # dialog_node bare "Traceback" header without the exact
    # column-zero shape covered by the rule above (issue #1335 retro
    # 15.08 covered only `^traceback \(most recent call last\):$`,
    # but ROS2 node loggers prepend a `[dialog_node-4]` prefix
    # before the header, so the line `[dialog_node-4] Traceback
    # (most recent call last):` slips through and triggers a
    # deploy-critical issue on otherwise green runs - deploy run
    # 33315845764, 30.08 14:08, kanban t_fe19566c, issue #1737). The
    # follow-up Python exception line (e.g. `BrokenPipeError:`,
    # `ModuleNotFoundError:`) still matches CRITICAL_MATCH_RE via
    # "error" and is reported unless it is explicitly excluded by
    # another rule. Drop the `^` anchor so the bare header - alone or
    # with a logger prefix - is excluded uniformly.
    r"^\[.*\] traceback \(most recent call last\):$|^Traceback \(most recent call last\):$",
    # stt_node successful-fallback echo (issue #1875, deploy run
    # 33605805375, 02.09 07:53 UTC, kanban t_198f9374): voice-assistant
    # logs `[stt_attempt] yandex:error(Nms)->...->vosk:ok(Nms '...') ->
    # accepted '...'` whenever Yandex STT returns transient errors but
    # Vosk successfully recognizes the phrase and the turn is accepted.
    # The `yandex:error` token trips CRITICAL_MATCH_RE on the bare word
    # `error` and files a false deploy-critical on otherwise green runs
    # (Vision Pi voice-assistant healthy + 193 ROS2 topics, Main Pi
    # perception healthy, all container_status checks passing). The
    # pre-existing `yandex:empty(.*)->.*:empty(.*) -> rejected` warning
    # exclusion (retro 12.08 t_d3e44336) only covers the empty-rejection
    # code path; the error→ok success path needs its own rule. Narrow
    # the match to lines that carry BOTH `[stt_attempt]` and a `vosk:ok`
    # provider in the same chain - real STT failures (`FATAL: microphone
    # not found`, `yandex:error(1500ms) - no stt provider succeeded`,
    # `[stt_attempt] yandex:error->vosk:error->rejected`) do not match
    # the `vosk:ok` half and continue to surface as critical issues.
    r"\[stt_attempt\][^]]*yandex:error[^]]*vosk:ok",
    # dialog_node self-recovery echo (deploy run 33609815109, 02.09
    # 08:42, kanban t_c9c7238c, issue #1877): dialog_node's babble
    # guard logs `[issue 992 Bug D] LLM babble detected — retrying
    # once with CRITICAL reminder (head=...)` at WARN level when the
    # metalanguage detector trips on the LLM's reply. The literal
    # `CRITICAL reminder` string is part of the retry-injection prompt
    # (see dialogue_node.py:3564-3565), NOT a system failure — the
    # node recovers via the synthetic one-shot retry and continues
    # serving the turn. The bare `CRITICAL` keyword trips
    # CRITICAL_MATCH_RE and was filing a false deploy-critical issue
    # on an otherwise green run (Vision Pi all containers healthy +
    # 189 topics, Main Pi perception healthy). Same root cause /
    # recovery shape as the `[issue 1777 / 1762] LLM skip non-music
    # tool ... retrying once with CRITICAL reminder` echo from the
    # tool-skipped guard (dialogue_node.py:4023) — both are
    # intentional retry notifications, not crashes. The follow-up
    # turn either succeeds (babble gone, tool called) or fails
    # loudly through the normal error channel (Traceback + Error line
    # that does NOT carry `CRITICAL reminder` and is still surfaced).
    r"\[issue 992 bug d\] llm babble detected — retrying once with critical reminder",
    r"\[issue 1777\s*/\s*1762\] llm skip non-music tool .*— retrying once with critical reminder",
    # stt_node structured metric (issue #1893, deploy run 33650766141
    # 02.09 / kanban t_583c838d): stt_node logs every STT attempt as
    # `[stt_attempt_metric] provider=<p> reason=<r> latency_ms=<n>
    # attempt=<n> text=<text>` so the operator can spot provider
    # outages / bad network in Loki. The metric is emitted at INFO
    # level, not ERROR - the word `error` only appears inside the
    # `reason=` field (e.g. `reason=error` when yandex returned an
    # HTTP 5xx or the quota check failed), so CRITICAL_MATCH_RE
    # catches it via the bare \berror\b keyword. The real stt_node
    # failure mode is a Python traceback (see the rules above for
    # `^Traceback` / `BrokenPipeError`), which still surfaces as
    # deploy-critical because it has its own log shape. The metric
    # line by itself is informational and the deploy gate must not
    # file a critical issue every time yandex drops a single
    # request - the e2e voice harness already covers real STT
    # breakage end-to-end (see `.github/e2e/voice_commands/`).
    # Complementary to the #1875 rule above: #1875 covers the
    # `stt_attempt yandex:error->...->vosk:ok -> accepted` success
    # path; this rule covers the `stt_attempt_metric ... reason=error`
    # INFO-level metric line that the multi-provider chain emits on
    # every fallback attempt regardless of the final outcome.
    r"\[stt_attempt_metric\].*reason=(error|timeout)",
    # Эхо health_monitor (Main Pi, perception) WARN-строки stt_node про дедлайн облачного STT
    # (issue #4484, run 42249624372, 06.11 16:14): `[WARN] stt_node (2s ago): ⚠️ [issue 1477]
    # stream error: StatusCode.DEADLINE_EXCEEDED ...` — Yandex SpeechKit не уложился в срок,
    # цепочка уходит на запасной провайдер. Слово «error» в тексте WARN-строки облачного таймаута
    # не делает деплой больным. Узко: только DEADLINE_EXCEEDED у stt_node; другие коды gRPC
    # (UNAUTHENTICATED, PERMISSION_DENIED) остаются critical.
    r"\[warn\] stt_node \(\d+s ago\): .*stream error: statuscode\.deadline_exceeded",
    # promtail → Loki 429 при старте (issue #4484, runs 42288712543, 42302572515, 42312738687,
    # 42319642931, 42324325313, 42335902952): свежий promtail-sound перечитывает /var/log с
    # Offset:0 (positions лежат в /tmp контейнера) и первой же пачкой (~1 МБ, ~9000 строк)
    # упирается в лимит ингеста Loki: `level=warn ... msg="error sending batch, will retry"
    # status=429 ... Ingestion rate limit exceeded`. Это уровень warn самого promtail, пачка
    # будет повторена; контейнеры здоровы. Узко: только статус 429 и фраза про лимит ингеста
    # — другие ошибки отправки в Loki (5xx, connection refused) остаются как были.
    r'msg="error sending batch, will retry" status=429 .*ingestion rate limit exceeded',
]
CRITICAL_EXCLUDE_BY_SCOPE = {
    "main": [
        r"robot is out of bounds",
        r"serial port /dev/ttyusb0 still not available after",
        r"timed out waiting for transform from (base_link|base_footprint) to odom",
        # Same retro t_4acd6da0 / PR #1151 (base_footprint migration): nav2
        # global_costmap waits for /map at startup before rtabmap publishes
        # it. tf_static / odom→base_footprint is published first by diff_drive,
        # so the costmap log line is identical to the "to odom" race above.
        # Ретро 18.08 t_2bfa4793 / issue #1364 (round-129 run 32115362102):
        # deploy detector created an issue on a GREEN run because this
        # startup race was still flagged. Add the "to map" sibling pattern.
        r"timed out waiting for transform from (base_link|base_footprint) to map",
        r"cannot transform tag pose",
        r"sensor origin.*out of map bounds",
        r"can controller state: error-active",
        r"subscriberplugin::subscribeimpl with five arguments has not been overridden",
        r"total errors:",
        # Scope leak (issue #775): telegram_node lives in the vision
        # container (`telegram-bot` service, ROS_DOMAIN_ID=0 + network_mode:
        # host). Its ERROR lines leak into the perception container's docker
        # logs because health_monitor subscribes to the shared /rosout bus and
        # prints them in its periodic report. Upstream root cause is fixed by
        # PR #1145 (watchdog detects duplicate TELEGRAM_BOT_TOKEN holders);
        # this exclusion prevents false deployment-critical issues from being
        # filed against the perception container in the meantime.
        # telegram_node never runs in the main scope — any mention of it in
        # a main container log is by definition cross-container leak.
        r"telegram_node",
        r"telegram bot crashed",
        # Scope leak (issue #1368): audio_node lives in the voice-assistant
        # container on the Vision Pi. The Main Pi perception's
        # context_aggregator subscribes to /rosout (shared ROS_DOMAIN_ID=0
        # bus via Zenoh router) and prints "❌ Нода упала: /audio_node"
        # whenever the Vision Pi voice-assistant restarts audio_node. This
        # surfaces as a false deployment-critical against the perception
        # container, masking the actual issue location. Same shape as the
        # telegram_node exclusion above; the real root cause (voice-assistant
        # restart on Vision Pi) is not a deployment failure.
        r"нода упала: /audio_node",
        r"/audio_node\b",
        # Scope leak (issue #1893, deploy run 33650766141 02.09 /
        # kanban t_583c838d): stt_node lives in the voice-assistant
        # container on the Vision Pi (ROS_DOMAIN_ID=0, shared /rosout
        # bus via Zenoh router). The Main Pi perception's
        # context_aggregator / health_monitor subscribes to /rosout
        # and prints the same lines in its periodic report, e.g.
        # `[WARN] stt_node (1s ago): [stt_attempt] yandex:error(...)->
        # ...`. The bare word `error` in the re-echoed yandex chain
        # is what trips CRITICAL_MATCH_RE in the main scope. Same
        # shape as the telegram_node / audio_node exclusions above —
        # the real root cause is on the Vision Pi (transient yandex
        # 5xx), and the multi-provider fallback chain keeps STT
        # working. A real stt_node crash on the Vision Pi still
        # surfaces in the vision container's own log dump, where the
        # exclusion does not apply. The narrow `[WARN] stt_node`
        # prefix is the health_monitor's exact rewrite shape.
        r"\[warn\] stt_node.*\[stt_attempt\]",
        # rtabmap icp_odometry (issue #2229, deploy run 34300912847
        # 09.09 / kanban t_8bf3e909): on the test-rig the IMU UART
        # on /dev/ttyAMA0 is optional lab hardware and is not
        # attached — perception_bridge logs "Sensor UART
        # /dev/ttyAMA0 not available; reads will no-op until
        # hardware is attached" at startup. rtabmap.icp_odometry
        # then prints `We didn't receive IMU newer than previous
        # image/scan (0.0000 sec)` for every frame until the SLAM
        # node catches up that no IMU is coming, at which point it
        # falls back to vision-only odometry and the pipeline keeps
        # tracking. The ERROR severity is rtabmap's own log level,
        # not a real deployment failure — the rest of the SLAM
        # stack (rtabmap slam node, point-cloud assembly, Nav2)
        # stays healthy on the Vision+main split rig. Same family
        # as the existing rtabmap startup-handshake exclusions for
        # `scan_voxel_size` / `scan_normal_k` / `dropping
        # image/scan` (issues #1485, #1680, #1893 — those live in
        # the WARNING_EXCLUDE lists because rtabmap prints them at
        # WARN level, this one prints at ERROR so it lives in
        # CRITICAL_EXCLUDE): rtabmap prints an informational
        # message during startup handshake about optional lab
        # hardware being absent, deploy gate must not file a
        # critical issue per-run on every test rig. The bare
        # `didn't receive imu` substring is narrow on purpose: a
        # real "no IMU" deployment bug on hardware that DOES have
        # the UART would print additional context (serial-port
        # error, permission-denied on /dev/ttyAMA0) that does NOT
        # match the `\(0\.0000 sec\)$` tail and would still be
        # reported. health_monitor re-echoes the rtabmap line via
        # the shared /rosout bus with the `[ERROR]` /
        # `[FATAL]` prefix — the `rtabmap\.icp_odometry` prefix
        # anchors the rule so an unrelated perception ERROR (e.g.
        # a real librtabmap_core crash) is still surfaced.
        r"rtabmap\.icp_odometry.*didn't receive imu newer than previous image/scan \(0\.0000 sec\)$",
    ],
    # ADR-0159 PR-7 (В9): telegram-bot переехал на Sound Pi — его логи разбираются в
    # scope "sound". Правило ниже раньше стояло в "vision" (там жил telegram-bot);
    # перенесено, а не продублировано.
    "sound": [
        # telegram_node start_polling transient (issue #1433 / deploy run
        # 32170854307, test round-147): on the first long-poll to
        # api.telegram.org the Vision Pi WiFi AP (10.1.1.1, see docs/adr/)
        # is still bringing the DNS/TLS path up, so PTB's
        # start_polling(timeout=30) raises asyncio.TimeoutError. The retry
        # loop in telegram_node._run_telegram_loop catches it, sleeps
        # 5s/10s/15s/... up to 60s and re-enters polling; on the 3rd attempt
        # the connection is warm and the bot stays up. The
        # "[ERROR] telegram_node: Bot crashed (N): Timed out. Retry in Ns"
        # line is the retry loop's own progress log, NOT a deployment
        # failure — container_status / topics / metrics are all healthy.
        # A real telegram_node failure (e.g. "Bot crashed (N): Conflict:
        # terminated by other getUpdates request") does not match this
        # pattern and is still reported; the negative test
        # test_extract_relevant_log_line_still_catches_telegram_node_real_conflict_in_vision_scope
        # covers that case.
        r"bot crashed \(\d+\): timed out\. retry in",
    ],
}

WARNING_EXCLUDE_COMMON = [
    r"^=== .*warnings ===$",
    # audio_node ReSpeaker threshold (issue #1485, deploy round-165):
    # voice-assistant prints "[WARN] [issue 989] ReSpeaker не принял
    # threshold 6.0 dB — программный гейт остаётся" whenever the
    # UAC1.0 ReSpeaker rejects the audio_node-issued hw-ctl threshold.
    # The fallback to a software gate is intentional (issue #989
    # round-117 retro): the audio chain stays healthy, barge-in works
    # through the SW gate, and the threshold issue is tracked
    # separately under issue #989. The Main Pi perception's
    # health_monitor also re-echoes the same warning over the shared
    # /rosout topic — placing this rule in COMMON covers both scopes.
    # Real audio_node failures (ASLA fatal, JACK
    # ProcessGraphAsyncMaster timeouts that miss recovery, sclang
    # crashes) keep their warning/critical severity because the
    # phrasing differs.
    r"\[issue 989\] respeaker не принял threshold",
    r"не принял threshold \d+\.\d+ db — программный гейт оста",
    r"scouting delay elapsed",
    r"нода не найдена",
    r"unknown logical group",
    r"error sending batch.*loki",
    r"enable watchconfig",
    r"serial port /dev/ttyusb0 not found",
    r"framerate:",
    r"animation already playing",
    r"pyaudio status: 2",
    r"speech .* not found in pending_speeches",
    r"speech .* не найден.*pending_speeches",
    r"did not receive data since 5 seconds",
    r"unable to connect to a zenoh router",
    r"could not fetch info from synthdefmanagement server\. using defaults",
    # STT empty-rejection noise: robot heard silence and rejected — not a
    # deployment failure (retro 12.08 t_d3e44336, issue #989, #684).
    r"отклонено \(пустое\)",
    r"yandex:empty\(.*\)->.*:empty\(.*\) -> rejected",
    # STT provider-error rejection (issue #1893, deploy run 33650766141
    # 02.09 / kanban t_583c838d): stt_node logs the provider chain
    # `[stt_attempt] <p1>:<r1>(<ms>ms)-><p2>:<r2>(<ms>ms)->...
    # -> rejected` whenever the multi-provider fallback chain fails
    # and the utterance is dropped. The yandex:error token appears
    # when yandex returned an HTTP 5xx / quota error / network
    # timeout; the chain then falls back to vosk / silero. The word
    # `WARN` is the only signal deploy gate sees (no `error` keyword
    # in WARNING_MATCH_RE) and stt_attempt_metric at INFO level does
    # NOT count. Same exclusion class as the empty-rejection rule
    # above — the existing rule covers the empty path; this sibling
    # covers the error/fallback path. Real STT failures (provider
    # timeout that deadlocks stt_node, missing yaml, missing api
    # key) all surface as a Python traceback in stt_node, which the
    # CRITICAL rules above already catch. Deploy gate must not flag
    # a transient 4xx/5xx from yandex as a deploy-warning.
    r"yandex:error\(.*\)->.*-> rejected",
    r"отклонено \(короткое",
    r"интернет недоступен",
    # PyAudio overflow: input overrun is handled by the audio pipeline,
    # no data loss reported (retro 12.08 t_d3e44336).
    r"pyaudio painputoverflow",
    # zenoh session noise: "Received ResponseFinal for unknown Request"
    # is a stale reply to an already-timed-out query — benign (deploy
    # run round-117, ceiling-camera).
    r"received responsefinal for unknown request",
    # telegram_node startup echo: "Dropping dialogue echo, bot not ready /
    # no active chat" means the bot is up but no chat is bound yet — normal
    # boot behaviour, not a deployment failure (round-117, telegram-bot).
    r"dropping dialogue echo, bot not ready",
    # tts_node voice fallback (issue #1219): voice 'None' → default voice.
    # The chain keeps working; the warning itself is the fix notification.
    r"голос 'none' недоступен у minimax",
    # rtabmap ini auto-create: "Section \"Core\" ... doesn't exist" with the
    # explicit "Ignore this warning if the ini file does not exist yet" —
    # rtabmap creates the file on shutdown, benign (round-117).
    r"section .* in /config/rtabmap/rtabmap.ini doesn't exist",
    # dialog_node self-recovery echo (deploy run 33609815109, 02.09
    # 08:42, kanban t_c9c7238c, issue #1877): the babble/tool-skipped
    # retry notifications in dialogue_node.py:3564 and 4023 log at
    # `[WARN]` severity, and the message text contains the literal
    # phrase `CRITICAL reminder` (part of the synthetic retry prompt
    # name, not a real failure). The CRITICAL exclusion above
    # silences them in the `critical` pass; the WARNING pass scans
    # the same line on the bare `[WARN]` token (`re.compile(r"\b(warn
    # |warning)\b", re.IGNORECASE)`) and would file a parallel
    # `warning_log` finding, producing a duplicate FP for the same
    # healthy turn. Mirror both CRITICAL exclusions here so the
    # WARNING pass also drops them — without this guard, a single
    # babble recovery would still bump `warning_count` and trigger
    # the `DEPLOYMENT COMPLETED WITH ISSUES` path on otherwise green
    # runs.
    r"\[issue 992 bug d\] llm babble detected — retrying once with critical reminder",
    r"\[issue 1777\s*/\s*1762\] llm skip non-music tool .*— retrying once with critical reminder",
    # tts_node STOP command receipt (deploy run 33609815109, 02.09
    # 08:42, kanban t_c9c7238c, issue #1877): tts_node logs
    # `[WARN] 🔇 STOP command received - немедленная остановка TTS`
    # every time the user/operator issues a stop. This is the routine
    # interruption path inside `_handle_stop_command()`
    # (tts_node.py:1529) — playback halts, state publishes "stopped",
    # the audio pipeline comes back to idle. The `WARN` severity is
    # correct from a state-change standpoint, but is unrelated to
    # deployment health. Without this exclusion, the deploy detector
    # filed a warning_log finding on every green run where the user
    # happened to issue a stop command during the deploy window.
    r"stop command received - немедленная остановка tts",
    # rob_box_quest startup PIN echo (deploy run 33609815109, 02.09
    # 08:42, kanban t_c9c7238c, issue #1877): quest_node logs
    # `[WARN] 🔑 Quest PIN: <num> (show this to operator — required
    # to start a session)` ONCE during startup when log_pin is set
    # (quest_node.py:520). The line is informational — telling the
    # operator which PIN to use to start a session — but the node
    # uses `warning()` severity so the deploy detector picks it up.
    # Same exclusion class as the `[issue 989] ReSpeaker не принял
    # threshold` rule above (legitimate WARN carrying operator
    # guidance, not a deployment failure). `extract_relevant_log_line`
    # scans the raw line (no `normalize_pattern` pass), so the PIN
    # number is still present as digits — `.*` matches any digits
    # here. Narrow to the literal `quest pin: <digits> (show this to
    # operator` signature so we don't accidentally silence unrelated
    # WARN lines from rob_box_quest that DO need operator attention.
    r"quest pin: \d+ \(show this to operator",
    # sound_node already-playing echo (issue #2229, deploy run
    # 34300912847 09.09 / kanban t_8bf3e909): sound_node logs
    # `[WARN] ⚠️ Звук уже играет (<current_sound>), пропускаю
    # <trigger|file_path>` whenever an external trigger
    # (`/voice/sound/trigger` or `/voice/sound/play_file`) arrives
    # while a previous sound is still playing. This is the
    # intentional overlap-guard inside trigger_callback /
    # play_file_callback (sound_node.py:226-229, 256-259): the
    # node protects the underlying audio device from being
    # preempted mid-playback, so the operator-visible symptom is
    # "the second sound was skipped, the first keeps playing" —
    # not a deployment failure. Real sound_node outages (mp3
    # decoder crash, ALSA fatal, JACK ProcessGraphAsyncMaster
    # deadlock) keep their WARN/CRITICAL severity because the
    # wording differs. Mirror this rule in COMMON so the same
    # exclusion applies whether the WARN lands in the
    # voice-assistant's own log dump or in the Main Pi
    # health_monitor's /rosout re-echo (the audio device lives
    # on the Vision Pi, but the shared ROS_DOMAIN_ID=0 bus
    # surfaces the warning to context_aggregator on the Main
    # Pi — same scope-leak shape as the stt_node / telegram_node
    # exclusions above). Narrow to the literal `звук уже играет
    # (.*), пропускаю` signature so unrelated sound_node WARNs
    # (e.g. "файл не найден", "звук для триггера ... не
    # найден") stay visible to the operator.
    r"звук уже играет \(.*\), пропускаю",
    # sound_node: `⚠️ Звук "ui_confirm" пропущен: busy (играет: button_click)` (issue #4437,
    # #4484, #4521, #4540: в карточке почти каждого деплоя). Родня правилу выше: охрана
    # наложения звуков в sound_node (звук уровня UI пропущен, пока доигрывает предыдущий),
    # к здоровью деплоя отношения нет. Узко: слово «busy» и «играет:» из того же формата.
    r'звук "[^"]+" пропущен: busy \(играет:',
    # mcp_server ComposeMusicTool exec failure (deploy run 34908172365,
    # 14.09 23:17, issue #2462 / z-{e2e}/test-round-395, kanban
    # t_db1a15c8): ``ComposeMusicTool._execute`` calls
    # ``exec(code, _renardo_context)`` to run the Renardo/FoxDot Python
    # snippet the LLM produced. When the snippet contains an unmatched
    # ``||`` (the Renardo pattern-parallel operator, e.g. ``a || b`` —
    # FoxDot requires exactly two sides) the runtime raises
    # ``ValueError: '||' delimeters must contain exactly 2 elements``
    # which ``ComposeMusicTool._execute`` catches and re-emits as
    # ``{"success": False, "error": "Ошибка выполнения: ..."}``.
    # mcp_server's tool-execution wrapper then logs the line
    # ``❌ Инструмент compose_music завершился с ошибкой: Ошибка
    # выполнения: '||' delimeters must contain exactly 2 elements``
    # at WARN severity (see mcp_server.py:1304). This is a model-side
    # authoring error, not a deploy failure — the music stack comes up
    # healthy and the next LLM turn can re-issue a corrected code
    # block. The bash harness already gates on a successful
    # ``Missing critical SynthDefs: none`` line for the happy path
    # (see CRITICAL exclude above), so a transient ``||`` slip on a
    # synthetic turn does not regress the deploy verdict. Narrow the
    # rule to the literal ``'||' delimeters must contain exactly 2
    # elements`` substring so other ``Ошибка выполнения`` variants
    # (e.g. ``NameError`` from a stale ``pre-roll_msg`` f-string bug —
    # see the voice-pipeline-hardware-debugging skill) still surface.
    r"инструмент compose_music завершился с ошибкой.*\|\|.*delimeters must contain exactly 2 elements",
    # music_guard scope-leak echo (deploy run 34909697360, 14.09
    # 23:37, issue #2466 / z-{e2e}/test-round-396, kanban
    # t_cce8616a): `MusicGuard` in voice-assistant logs
    # `🎵 [issue 992 Bug C] user asked for music but LLM skipped
    # execute_music_code ...` at WARN severity when the LLM
    # answered a vocal request without calling compose_music
    # (music_guard.py:386-388, `_log_warning`). The Main Pi's
    # perception/health_monitor subscribes to the shared /rosout
    # bus and re-echoes the same line under
    # `[WARN] dialog_node (Ns ago): ...` — the bare `warn` token
    # in the echo trips WARNING_MATCH_RE in the main scope and
    # produces a false-positive deploy warning on every run where
    # the LLM happened to satisfy a vocal request without the
    # compose_music tool. Same exclusion class as the
    # `r"[warn] audio_node.*не принял threshold"` /
    # `r"\[warn\] stt_node.*\[stt_attempt\]"` scope-leak rules
    # (issues #1485 / #1893): legitimate guard feedback from a
    # shared node, surfaced through a different container's
    # health_monitor. The rule is anchored on the literal
    # `[issue 992 Bug C] user asked for music but LLM skipped`
    # substring so unrelated `LLM skipped` log lines (e.g. an
    # LLM-side tool-call bug that genuinely breaks deploy
    # behaviour) keep their WARN severity. The CRITICAL pass
    # already silences the sibling `[CRITICAL] ...не вызвал...`
    # reminder (PR #2465, rule above); this rule mirrors that
    # coverage for the WARN-severity echo from health_monitor so
    # the WARNING scan does not file a parallel finding for the
    # same healthy turn.
    r"\[issue 992 bug c\] user asked for music but llm skipped",
]
WARNING_EXCLUDE_BY_SCOPE = {
    "main": [
        r"could not find a connection.*tree",
        r"это заглушка! используйте ai hat \+ yolo",
        r"root link.*inertia",
        r"no real-time kernel",
        r"old-style arguments are deprecated; see --help for new-style arguments",
        r"total warnings:",
        # zenoh peer discovery: "Unable to connect to any locator of scouted
        # peer" during startup handshake is transient network noise, not an
        # outage (round-117, nav2).
        r"unable to connect to any locator of scouted peer",
        # rtabmap icp_odometry (issue #1485, deploy round-165):
        # "IcpOdometry: Transferring value 0.05 of 'Icp/VoxelSize' to ros
        # parameter 'scan_voxel_size' for convenience" is an informational
        # message printed by rtabmap whenever the YAML declares a
        # scan_voxel_size but Icp/VoxelSize is set to 0 — the mapping node
        # copies the YAML value into the RTAB-Map param transparently, the
        # SLAM pipeline is healthy. The word "WARN" is the only reason the
        # deploy gate flagged it (round-165).
        r"transferring value.*scan_voxel_size",
        # rtabmap icp_odometry (issue #1680, deploy round-244): sibling of
        # the scan_voxel_size pattern above. Same root cause (rtabmap
        # copies a YAML-declared Knn/K parameter into its public ROS param
        # namespace transparently), different destination param.
        # "Transferring value 5 of 'Icp/PointToPlaneK' to ros parameter
        # 'scan_normal_k' for convenience" — SLAM pipeline is healthy, the
        # WARN keyword is the only reason the deploy gate flagged it.
        r"transferring value.*scan_normal_k",
        # Scope leak warning (issue #1485, deploy round-165, sibling of
        # the WARNING_EXCLUDE_COMMON "не принял threshold" entry):
        # main/perception's health_monitor rewrites the audio_node line
        # without the "[issue 989]" prefix (`[WARN] audio_node (Ns ago): ⚠️
        # ReSpeaker не принял threshold ...`). The COMMON rule already
        # covers the literal phrase; this MAIN-scope pattern catches the
        # rewritten form so it cannot slip through as a non-voice-msg.
        r"\[warn\] audio_node.*не принял threshold",
        # rtabmap icp_odometry (issue #1893, deploy run 33650766141
        # 02.09 / kanban t_583c838d): rtabmap logs
        # `Dropping image/scan data with stamp <t> (delay...` when
        # the first scan arrives after rtabmap's SLAM node is up
        # but the static TF tree is still being published. The
        # data is dropped once, the next message stamps correctly,
        # and the SLAM pipeline catches up within ~5s. Same family
        # as the `scan_voxel_size` / `scan_normal_k` exclusions
        # above (issue #1485, #1680): rtabmap prints an
        # informational WARN during startup handshake, deploy gate
        # must not flag the warning per-run. Bare "Dropping
        # image/scan" without the `stamp ... (delay` continuation
        # (e.g. a real scan drop after the TF tree is stable) is
        # still reported.
        r"rtabmap\.icp_odometry.*dropping image/scan data with stamp.*\(delay",
        # rtabmap SLAM startup race (deploy run 34909697360, 14.09
        # 23:37, issue #2466 / z-{e2e}/test-round-396, kanban
        # t_cce8616a): on the first frames after rtabmap starts, the
        # visual-features bag is empty (no keypoints/landmarks have
        # been observed yet because the camera frame is still
        # warming up and the SLAM module is filling its memory).
        # rtabmap's odometry node logs
        # `[ WARN] (2026-09-14 23:44:47.894)
        # Memory.cpp:3776::computeTransform() Missing visual
        # features or missing raw data to compute them. Transform
        # cannot be estimated.` at WARN severity (upstream
        # rtabmap_core, not our code — `Memory.cpp` / `rtabmap`
        # library). Once enough frames have been observed (~1-2s
        # after startup), the SLAM module fills its memory and the
        # warning disappears for the rest of the run. The pipeline
        # stays healthy (no restart, no crash, no ICP fallback to
        # error severity). Same exclusion family as the
        # `icp_odometry didn't receive imu` / `dropping image/scan`
        # rules above: rtabmap prints an informational WARN during
        # the SLAM startup handshake, the deploy gate must not file
        # a deploy-warning per-run on a benign visual-feature
        # race. Narrow the rule to the literal
        # `Memory.cpp:3776::computeTransform()` location so a real
        # compute failure (e.g. an OOM that hits
        # `computeTransform` at a different line number) still
        # surfaces to the operator.
        r"memory\.cpp:\d+::computetransform\(\) missing visual features",
    ],
    # ADR-0159: voice-assistant/supercollider/supervisor и (PR-7, В9) telegram-bot
    # живут на Sound Pi, их логи разбираются в scope "sound". Правила ниже раньше
    # стояли в "vision" (там жили voice-assistant и telegram-bot) — перенесены,
    # а не продублированы.
    "sound": [
        # telegram_node /radio disabled echo (issue #2229, deploy run
        # 34300912847 09.09 / kanban t_8bf3e909): when the
        # `audio_common_msgs` python package is not installed in the
        # telegram-bot container, telegram_node publishes the explicit
        # `audio_common_msgs недоступен — /radio выключен, голосовые
        # из Telegram публиковаться не будут` warning ONCE at
        # startup (telegram_node.py:194-201). The warning is the
        # operator-facing notification that the optional Telegram →
        # `/avatar/voice_in` radio pipeline is gracefully disabled
        # (ADR-0018 "honest degradation": the chain is OFF, not
        # silently broken — the `publish_voice_audio_chunk` path
        # short-circuits on the `AudioData is None` guard and never
        # crashes the bot loop). On the test-rig (Sound Pi с ADR-0159 PR-7, раньше Vision Pi) the
        # /radio radio stack is intentionally absent (the
        # `audio_common_msgs` dependency ships in the deploy-time
        # overlay, not the test rig), so this WARN fires on every
        # test deploy and would otherwise surface as a false
        # `warning_log` finding → `DEPLOYMENT COMPLETED WITH ISSUES`.
        # The deploy gate must skip it. Same exclusion class as the
        # `[issue 989] ReSpeaker не принял threshold` /
        # `quest pin: <num> (show this to operator` rules in COMMON:
        # legitimate startup warning carrying operator guidance, not
        # a deployment failure. Narrow to the literal `audio_common_msgs
        # недоступен` signature so a real audio_common_msgs import
        # bug (e.g. an unrelated ImportError mid-loop) keeps its
        # WARN severity.
        r"audio_common_msgs недоступен",
        # audio_node HPFONOFF write (issue #1680, deploy round-244):
        # voice-assistant prints "[WARN] HPFONOFF: write_parameter вернул
        # False (устройство занято?). Используется дефолт firmware."
        # whenever the UAC1.0 ReSpeaker rejects the audio_node-issued
        # high-pass filter control. The fallback to firmware default is
        # intentional (ADR-0013 §3.5: "USB write timeout / unknown device
        # → log-warning, нода продолжает работать с firmware default").
        # Real audio_node failures (ASLA fatal, JACK
        # ProcessGraphAsyncMaster timeouts that miss recovery, sclang
        # crashes) keep their severity because the phrasing differs.
        r"hpfonoff: write_parameter вернул false",
    ],
}


def normalize_pattern(raw_text: str) -> str:
    text = raw_text.strip()
    text = TIMESTAMP_RE.sub(" ", text)
    text = text.lower()
    text = URL_RE.sub("<url>", text)
    text = IP_RE.sub("<ip>", text)
    text = NUMBER_RE.sub("<num>", text)
    text = WHITESPACE_RE.sub(" ", text)
    return text.strip()


def _matches_any(patterns: Iterable[str], text: str) -> bool:
    return any(re.search(pattern, text, re.IGNORECASE) for pattern in patterns)


# Marker pattern for the vesc_hardware_interface transient segfault window
# (issue #1593). When any line of the log dump carries this marker, the
# bare "Segmentation fault (Address not mapped to object [(nil)])" line
# that pairs with it is silenced — see CRITICAL_EXCLUDE_COMMON.
_VESC_SEGFAULT_WINDOW_MARKER = re.compile(
    r"libvesc_hardware_interface\.so.*"
    r"(receiveloop|processcanframe)",
    re.IGNORECASE,
)


def _vesc_segfault_window_active(log_text: str) -> bool:
    """Return True if the log dump carries a libvesc_hardware_interface.so
    stack frame, which gates the vesc transient-segfault exclusion.

    The deploy detector iterates lines one by one, so a multi-line pattern
    (e.g. "Segmentation fault ... [(nil)]" preceded by a vesc stack frame)
    cannot be expressed as a single regex on a single line. Instead, we
    pre-scan the full log dump for the libvesc frame and only apply the
    bare-segfault exclusion when the frame is present. A non-vesc segfault
    on the same hardware produces a different stack trace (librtabmap_core.so,
    libc backtrace, ...) that does NOT carry libvesc_hardware_interface.so,
    so the window stays inactive and the operator still sees the real
    critical issue.
    """
    return bool(_VESC_SEGFAULT_WINDOW_MARKER.search(log_text))


def _klog_level(line: str) -> str | None:
    """Уровень klog-строки (I/W/E/F) или None, если это не klog."""
    match = KLOG_LINE_RE.match(line)
    return match.group(1) if match else None


def _ros_level(line: str) -> str | None:
    """Уровень строки журнала ROS 2 или RTAB-Map (D/I/W/E/F) или None, если уровня в начале строки нет.

    ``[INFO] [stamp] [node]: …``, ``[node-6] [WARN] [stamp] [node]: …`` (вывод ``ros2 launch``),
    ``[rtabmap-2] [ WARN] (2026-12-20 14:00:01.123) Rtabmap.cpp…`` — уровень ставит сам эмиттер. 21.12
    ``[sound_node] [INFO] … 🔔 Триггер: error`` (имя звука) шёл в сводку выкатки critical (#6546, тот же класс).
    """
    match = ROS_LEVEL_RE.match(_strip_ansi(line))
    return ROS_LEVELS[match.group(1).upper()] if match else None


def _critical_exclude_patterns(log_text: str, scope: str) -> list[str]:
    patterns = list(CRITICAL_EXCLUDE_COMMON)
    # The bare "Segmentation fault (Address not mapped to object
    # [(nil)])" pattern is only meaningful inside the vesc race
    # window. Outside of it (a non-vesc segfault on the same
    # hardware), the operator must still see the deploy-fail issue.
    # See _vesc_segfault_window_active() for the rationale.
    if not _vesc_segfault_window_active(log_text):
        patterns = [
            p for p in patterns
            if p != r"segmentation fault \(address not mapped to object \[\(nil\)\]\)"
        ]
    return patterns + CRITICAL_EXCLUDE_BY_SCOPE.get(scope, [])


def _is_health_monitor_proximity_echo(line: str) -> bool:
    """Эхо health_monitor строки proximity_guard, не собственный лог ноды.

    Формат печатает print_report: `[LEVEL] proximity_guard (Ns ago): <msg[:60]>`.
    Обрезка до 60 символов срезает хвост «зона НЕ контролируется», поэтому
    возврат из эха не читается и эхо само окно возврата не двигает.
    """
    return bool(HEALTH_MONITOR_PROXIMITY_ECHO_RE.search(line))


def _proximity_own_blind_present(log_text: str) -> bool:
    """В дампе есть собственная (не эхо) строка слепоты proximity_guard."""
    return any(
        PROXIMITY_BLIND_RE.search(line) and not _is_health_monitor_proximity_echo(line)
        for line in log_text.splitlines()
    )


def _proximity_guard_recovered(log_text: str) -> bool:
    """True, если последнее состояние proximity_guard в дампе — «зона под контролем».

    Нода пишет ERROR при каждом переходе в «слепой» режим и INFO при каждом возврате,
    поэтому решает порядок строк: стартовая гонка (ERROR, затем INFO) — шум, ERROR без
    возврата после него — настоящая потеря скана или одометрии. Эхо health_monitor в
    счёт не идёт: оно обрезано до 60 символов и не является строкой ноды.
    """
    state = None
    for line in log_text.splitlines():
        if _is_health_monitor_proximity_echo(line):
            continue
        if PROXIMITY_BLIND_RE.search(line):
            state = False
        elif PROXIMITY_RECOVERED_RE.search(line):
            state = True
    return bool(state)


# Стартовый fail-fast (issue #4989, run 44817771673): нода пишет ERROR и падает
# («process has died»), docker restart поднимает контейнер, и к проверке логов он
# жив. Карточку на такую гонку не заводим. «Строка знакомая» сама по себе ничего
# не решает (ADR-0148): без свидетельства «жив после» в ЭТОМ дампе строка остаётся
# critical. X_LINK и любой отказ, после которого контейнер не поднялся или
# поднялся и снова упал, карточку получают.
#
# ros2 launch без respawn пишет «process has died» и выходит — контейнер
# перезапускает docker (`restart: unless-stopped`), повторный старт виден как
# новый «process started with pid» ПОСЛЕ смерти. respawn=True того же launch
# пишет «process has died ... restarting process» и контейнер не роняет.
_PROCESS_DIED_RE = re.compile(r"process has died", re.IGNORECASE)
_PROCESS_STARTED_RE = re.compile(r"process started with pid", re.IGNORECASE)
_PROCESS_RESTARTING_RE = re.compile(r"restarting process", re.IGNORECASE)
_FAILFAST_MARKERS = ("fail-fast", "fail fast")


def _failfast_recovered(log_text: str) -> bool:
    """True, если fail-fast в дампе умер, контейнер поднялся и больше не падает.

    Решает порядок строк, а не текст ошибки: смерть процесса, затем старт, и после
    этого старта — ни одной новой смерти. Нет старта после смерти или смерть
    повторилась — контейнер не «жив после», окно не закрыто.
    """
    died = False
    started_after_death = False
    for line in log_text.splitlines():
        if _PROCESS_DIED_RE.search(line):
            if started_after_death:
                return False
            died = True
            started_after_death = False
        elif died and (_PROCESS_STARTED_RE.search(line) or _PROCESS_RESTARTING_RE.search(line)):
            started_after_death = True
    return started_after_death


def _is_recovered_failfast_line(line: str, log_text: str) -> bool:
    """Строка, которую закрытое окно «жив после» снимает с critical.

    Снимаются две строки и только они: сам fail-fast и служебное «process has died»,
    которым ros2 launch отмечает ту же смерть. Вне закрытого окна (нет старта после
    смерти или смерть повторилась) обе остаются critical — голый crash-loop карточку
    получает. Любая другая ошибка в том же дампе не снимается.
    """
    if not _failfast_recovered(log_text):
        return False
    if any(marker in line.lower() for marker in _FAILFAST_MARKERS):
        return True
    return bool(_PROCESS_DIED_RE.search(line))


def _classify_error_like_line(
    line: str,
    exclude_patterns: Iterable[str],
    demoted_patterns: Iterable[str] = CRITICAL_DEMOTED_TO_WARNING,
) -> str | None:
    """Серьёзность строки, похожей по тексту на ошибку: "critical" | "warning" | None.

    None — шум: текст не похож на ошибку, либо строка в исключениях, либо это
    INFO/DEBUG klog или ROS 2 (слово «Error» в тексте INFO-строки ошибкой её не делает).
    "warning" — понижение: klog-WARNING (эмиттер сам назвал её предупреждением)
    или известная проблема мониторинга из CRITICAL_DEMOTED_TO_WARNING. Уровень
    решает код по формату строки, а не по тому, что в ней написано (ADR-0148).
    """
    if not CRITICAL_MATCH_RE.search(line):
        return None
    klog = _klog_level(line)
    # INFO/DEBUG ROS 2 — не проблема при любых словах в тексте. А вот WARN ROS 2 сам по себе не понижаем:
    # голос пишет настоящие отказы на WARN (смерть провайдера TTS, UNAUTHENTICATED у STT — тесты card_noise).
    if klog == "I" or _ros_level(line) in ("D", "I") or _matches_any(exclude_patterns, line):
        return None
    if klog == "W" or _matches_any(demoted_patterns, line):
        return "warning"
    return "critical"


def _zenoh_router_startup_transient(line: str, log_text: str, container: str) -> bool:
    """True, если строка — propagation роутера в окне ~10 с после его же старта.

    Решает дамп и имя контейнера, а не текст ошибки (ADR-0148). Три условия,
    все обязательны: контейнер — zenoh-роутер (``is_zenoh_router_container``),
    в дампе есть строка старта того же процесса (``zenohd v`` /
    ``Zenoh can be reached at:``), ошибка идёт не позже
    ZENOH_ROUTER_STARTUP_WINDOW_SEC после неё. Чужой контейнер, ошибка раньше
    строки старта, позже окна или дамп без строки старта — не транзиент,
    остаётся critical. Метка времени — ISO-8601 с Z; строки без неё окно
    не двигают и не закрывают.
    """
    if not is_zenoh_router_container(container):
        return False
    if not ZENOH_ROUTER_PROPAGATION_RE.search(line):
        return False
    start_before_error, error_at = _zenoh_router_start_and_error(line, log_text)
    if start_before_error is None or error_at is None:
        return False
    delta = (error_at - start_before_error).total_seconds()
    return 0.0 <= delta <= ZENOH_ROUTER_STARTUP_WINDOW_SEC


def _zenoh_router_start_and_error(line: str, log_text: str):
    """(старт раньше ошибки, метка ошибки) или (None, None).

    Старт привязан к ошибке, а не к дампу целиком: последний ``zenohd v`` /
    ``Zenoh can be reached at:`` РАНЬШЕ этой строки. Старт после ошибки окно
    не открывает, повторный старт позже в дампе — тоже. Строки без метки
    ISO-8601 Z окно не двигают.
    """
    start_before_error = None
    target = _strip_ansi(line).strip()
    for row in log_text.splitlines():
        stamp = _iso_z_timestamp(row)
        if stamp is None:
            continue
        plain = _strip_ansi(row)
        if plain.strip() == target and ZENOH_ROUTER_PROPAGATION_RE.search(plain):
            return start_before_error, stamp
        if ZENOH_ROUTER_START_RE.search(plain):
            start_before_error = stamp
    return None, None


def _strip_ansi(text: str) -> str:
    """Снять ANSI-коды цвета. zenohd красит метку времени, уровень и имя модуля."""
    return re.sub(r"\x1b\[[0-9;]*m", "", text)


def _iso_z_timestamp(line: str):
    """Метка ISO-8601 с суффиксом Z из строки лога или None.

    Метка ищется и в сырой строке, и без ANSI: zenohd оборачивает её в
    ``\x1b[2m...\x1b[0m``, и ``\b`` перед цифрой года на таком стыке не срабатывает.
    """
    match = TIMESTAMP_RE.search(line) or TIMESTAMP_RE.search(_strip_ansi(line))
    if match is None:
        return None
    return datetime.fromisoformat(match.group(0).replace("Z", "+00:00").replace("z", "+00:00"))


def _classify_with_dump_windows(
    line: str,
    exclude_patterns: Iterable[str],
    demoted_patterns: Iterable[str],
    *,
    own_blind_present: bool,
    log_text: str,
    container: str = "",
) -> str | None:
    """Классификация с окнами дампа: эхо proximity_guard, fail-fast и старт роутера.

    Эхо — не самостоятельный пункт, только когда собственная строка слепоты ноды
    есть в этом дампе или в дампе соседнего контейнера того же Pi (её и так
    классифицирует окно возврата — там, где она лежит). Без собственной строки
    эхо остаётся critical: понижать его нечем, возврата из обрезки не видно.

    Fail-fast снимается, только если тот же дамп показывает «жив после»: процесс
    умер и после этого стартовал без новой смерти. Знакомая строка без этого
    свидетельства остаётся critical.

    Стартовый транзиент zenoh-роутера понижается до warning, только если контейнер
    — роутер, тот же дамп несёт строку старта процесса и ошибка идёт в пределах
    ~10 с после неё. Чужой контейнер, окно снаружи и дамп без строки старта
    оставляют класс critical.

    Стартовая гонка TF у icp_odometry (своя строка или эхо health_monitor) понижается
    до warning, только если метка скана не позже ~30 с после самой ранней метки ROS
    другой строки того же дампа (#6926).
    """
    severity = _classify_error_like_line(line, exclude_patterns, demoted_patterns)
    if severity == "critical" and own_blind_present and _is_health_monitor_proximity_echo(line):
        return None
    if severity == "critical" and _is_recovered_failfast_line(line, log_text):
        return None
    if severity == "critical" and _zenoh_router_startup_transient(line, log_text, container):
        return "warning"
    if severity == "critical" and _icp_tf_startup_transient(line, log_text):
        return "warning"
    return severity


def _icp_tf_startup_transient(line: str, log_text: str) -> bool:
    """True, если строка — «TF of received laser scan … is not set» icp_odometry в окне старта дампа.

    Своя строка узла и эхо health_monitor решаются одинаково: метка скана из текста против самой ранней
    метки ROS среди ДРУГИХ строк дампа. Сама строка окно не открывает — иначе одиночная строка (обход
    RECOVERED в check_container_logs) понижалась бы всегда. Нет чужих меток или скан позже окна — False.
    """
    match = ICP_TF_ABORT_RE.search(_strip_ansi(line))
    if match is None:
        return False
    scan_at = float(match.group(1))
    target = _strip_ansi(line).strip()
    earliest = None
    for row in log_text.splitlines():
        plain = _strip_ansi(row).strip()
        if not plain or plain == target:
            continue
        stamp = ROS_STAMP_RE.search(plain)
        if stamp is None:
            continue
        value = float(stamp.group(1))
        if earliest is None or value < earliest:
            earliest = value
    if earliest is None:
        return False
    delta = scan_at - earliest
    return -ICP_TF_STARTUP_LEAD_SEC <= delta <= ICP_TF_STARTUP_WINDOW_SEC


def extract_relevant_log_line(
    log_text: str, *, scope: str, severity: str, container: str = "", sibling_logs: str = ""
) -> str | None:
    """Первая строка дампа с серьёзностью ``severity`` или None.

    ``sibling_logs`` — дампы остальных контейнеров того же Pi за то же окно. Нужны
    одному правилу: эхо health_monitor о слепоте proximity_guard — дубль, если
    собственная строка ноды есть у соседа. Ни одна строка соседей в ответ не
    попадает, и окно возврата ими не двигается: оно считается по ``log_text``.
    """
    if severity not in {"critical", "warning"}:
        raise ValueError(f"Unsupported severity: {severity}")

    lines = [line.strip() for line in log_text.splitlines() if line.strip()]
    critical_patterns = _critical_exclude_patterns(log_text, scope)
    demoted = list(CRITICAL_DEMOTED_TO_WARNING)
    if _proximity_guard_recovered(log_text):
        demoted.append(PROXIMITY_BLIND_DEMOTION)
    own_blind = _proximity_own_blind_present(log_text) or _proximity_own_blind_present(sibling_logs)
    if severity == "critical":
        for line in lines:
            if (
                _classify_with_dump_windows(
                    line,
                    critical_patterns,
                    demoted,
                    own_blind_present=own_blind,
                    log_text=log_text,
                    container=container,
                )
                == "critical"
            ):
                return line
        return None

    patterns = WARNING_EXCLUDE_COMMON + WARNING_EXCLUDE_BY_SCOPE.get(scope, [])
    for line in lines:
        # Warning — это и строка со словом warn/warning, и строка, понижённая из
        # critical (см. _classify_error_like_line): без второго условия понижённые
        # строки пропали бы из отчёта совсем, а не стали предупреждением.
        classified = _classify_with_dump_windows(
            line,
            critical_patterns,
            demoted,
            own_blind_present=own_blind,
            log_text=log_text,
            container=container,
        )
        if not (WARNING_MATCH_RE.search(line) or classified == "warning"):
            continue
        if _matches_any(patterns, line):
            continue
        return line
    return None


def build_signature(problem: Mapping[str, str]) -> str:
    normalized = normalize_pattern(problem["raw_text"])
    payload = ":".join(
        [
            problem["environment"],
            problem["scope"],
            problem["container"],
            problem["kind"],
            normalized,
        ]
    )
    digest = hashlib.sha256(payload.encode("utf-8")).hexdigest()[:12]
    return (
        f"deploy-problem:{problem['environment']}:{problem['scope']}:"
        f"{problem['container']}:{problem['kind']}:{digest}"
    )


def build_signature_marker(signature: str) -> str:
    return f"<!-- deploy-signature: {signature} -->"


def _build_issue_title(candidate: Mapping[str, str]) -> str:
    severity_emoji = "🚨" if candidate["severity"] == "critical" else "⚠️"
    severity_text = "Critical" if candidate["severity"] == "critical" else "Warning"
    scope = candidate["scope"].capitalize()
    return (
        f"{severity_emoji} Deployment {severity_text}: {candidate['environment']} / {scope} / "
        f"{candidate['container']} / {candidate['kind']}"
    )


def _build_issue_body(
    candidate: Mapping[str, str],
    *,
    branch: str,
    workflow_run_url: str,
    timestamp: str,
    vision_pi_ip: str,
    main_pi_ip: str,
    sound_pi_ip: str = "",
) -> str:
    diagnostic_ip = {"vision": vision_pi_ip, "sound": sound_pi_ip or main_pi_ip}.get(candidate["scope"], main_pi_ip)
    marker = build_signature_marker(candidate["signature"])
    return f"""## Deployment Problem Report

{marker}

**Branch:** `{branch}`
**Environment:** `{candidate['environment']}`
**Timestamp:** {timestamp}
**Workflow Run:** {workflow_run_url}

### Problem

- Scope: `{candidate['scope']}`
- Container: `{candidate['container']}`
- Kind: `{candidate['kind']}`
- Severity: `{candidate['severity']}`
- Occurrences in this run: {candidate['duplicate_count']}

### Summary

{candidate['summary']}

### Evidence

```text
{candidate['raw_text']}
```

### Quick Commands

```bash
sshpass -p 'open' ssh ros2@{diagnostic_ip} 'docker logs {candidate['container']} --tail 50'
```

---
*Auto-generated by deployment workflow*
"""


def prepare_issue_candidates(
    findings: Iterable[Mapping[str, str]],
    *,
    branch: str,
    workflow_run_url: str,
    timestamp: str,
    vision_pi_ip: str,
    main_pi_ip: str,
    sound_pi_ip: str = "",
) -> list[dict[str, str | int | list[str]]]:
    grouped: dict[str, dict[str, str | int | list[str]]] = {}

    for finding in findings:
        signature = build_signature(finding)
        if signature not in grouped:
            candidate: dict[str, str | int | list[str]] = {
                "signature": signature,
                "signature_marker": build_signature_marker(signature),
                "environment": finding["environment"],
                "scope": finding["scope"],
                "container": finding["container"],
                "kind": finding["kind"],
                "severity": finding["severity"],
                "summary": finding["summary"],
                "raw_text": finding["raw_text"],
                "duplicate_count": 1,
                "labels": ["bug", "deployment"],
                "assignee": "krikz",
            }
            if finding["severity"] == "critical":
                candidate["labels"] = ["bug", "critical", "deployment"]
            candidate["title"] = _build_issue_title(candidate)  # type: ignore[arg-type]
            candidate["body"] = _build_issue_body(
                candidate,  # type: ignore[arg-type]
                branch=branch,
                workflow_run_url=workflow_run_url,
                timestamp=timestamp,
                vision_pi_ip=vision_pi_ip,
                main_pi_ip=main_pi_ip,
                sound_pi_ip=sound_pi_ip,
            )
            grouped[signature] = candidate
            continue

        grouped[signature]["duplicate_count"] = int(grouped[signature]["duplicate_count"]) + 1

    candidates = list(grouped.values())
    for candidate in candidates:
        candidate["title"] = _build_issue_title(candidate)  # type: ignore[arg-type]
        candidate["body"] = _build_issue_body(
            candidate,  # type: ignore[arg-type]
            branch=branch,
            workflow_run_url=workflow_run_url,
            timestamp=timestamp,
            vision_pi_ip=vision_pi_ip,
            main_pi_ip=main_pi_ip,
            sound_pi_ip=sound_pi_ip,
        )

    return sorted(candidates, key=lambda item: str(item["signature"]))


def extract_signature_markers(body: str) -> set[str]:
    return {match.group(1).strip() for match in SIGNATURE_MARKER_RE.finditer(body or "")}


def filter_new_candidates(
    candidates: Iterable[Mapping[str, str | int | list[str]]],
    existing_issues: Iterable[Mapping[str, object]],
) -> list[dict[str, str | int | list[str]]]:
    existing_signatures: set[str] = set()
    for issue in existing_issues:
        existing_signatures.update(extract_signature_markers(str(issue.get("body", ""))))

    return [dict(candidate) for candidate in candidates if str(candidate["signature"]) not in existing_signatures]


def load_json_file(path: str) -> object:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def load_findings(paths: Iterable[str]) -> list[dict[str, str]]:
    findings: list[dict[str, str]] = []
    for path in paths:
        file_path = Path(path)
        if not file_path.exists() or file_path.stat().st_size == 0:
            continue
        for line in file_path.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            findings.append(json.loads(line))
    return findings


def _cmd_prepare(args: argparse.Namespace) -> int:
    findings = load_findings(args.findings_file)
    candidates = prepare_issue_candidates(
        findings=findings,
        branch=args.branch,
        workflow_run_url=args.workflow_run_url,
        timestamp=args.timestamp,
        vision_pi_ip=args.vision_pi_ip,
        main_pi_ip=args.main_pi_ip,
        sound_pi_ip=args.sound_pi_ip,
    )
    json.dump(candidates, sys.stdout, ensure_ascii=False, indent=2)
    sys.stdout.write("\n")
    return 0


def _cmd_filter(args: argparse.Namespace) -> int:
    candidates = load_json_file(args.candidates_file)
    existing_issues = load_json_file(args.issues_file)
    filtered = filter_new_candidates(candidates, existing_issues)  # type: ignore[arg-type]
    json.dump(filtered, sys.stdout, ensure_ascii=False, indent=2)
    sys.stdout.write("\n")
    return 0


def _cmd_extract_log(args: argparse.Namespace) -> int:
    log_text = sys.stdin.read()
    line = extract_relevant_log_line(log_text, scope=args.scope, severity=args.severity, container=args.container)
    if line:
        sys.stdout.write(line + "\n")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Prepare and deduplicate deployment issue candidates.")
    subparsers = parser.add_subparsers(dest="command", required=True)

    prepare_parser = subparsers.add_parser("prepare", help="Build issue candidates from JSONL findings files.")
    prepare_parser.add_argument("--findings-file", action="append", required=True)
    prepare_parser.add_argument("--branch", required=True)
    prepare_parser.add_argument("--workflow-run-url", required=True)
    prepare_parser.add_argument("--timestamp", required=True)
    prepare_parser.add_argument("--vision-pi-ip", required=True)
    prepare_parser.add_argument("--main-pi-ip", required=True)
    # ADR-0159: третий узел. Необязателен — старые вызовы без него валидны
    # (scope=sound без адреса получит диагностику с main_pi_ip, как раньше любой не-vision).
    prepare_parser.add_argument("--sound-pi-ip", default="")
    prepare_parser.set_defaults(func=_cmd_prepare)

    filter_parser = subparsers.add_parser("filter", help="Remove candidates that already exist as open issues.")
    filter_parser.add_argument("--candidates-file", required=True)
    filter_parser.add_argument("--issues-file", required=True)
    filter_parser.set_defaults(func=_cmd_filter)

    extract_parser = subparsers.add_parser("extract-log", help="Extract the first relevant log line for a scope and severity.")
    extract_parser.add_argument("--scope", required=True, choices=["main", "vision", "sound"])
    extract_parser.add_argument("--severity", required=True, choices=["critical", "warning"])
    # Имя контейнера нужно окну старта zenoh-роутера (issue #5124). Старые
    # вызовы без него валидны: окно просто не откроется, строка останется critical.
    extract_parser.add_argument("--container", default="")
    extract_parser.set_defaults(func=_cmd_extract_log)

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
