#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""e2e_tool_match.py — «тул РЕАЛЬНО вызван» vs «тул просто доступен».

Зачем это существует
====================
``check_acceptance`` и ``check_gate1_aggregate`` в ``e2e_voice_test.sh``
искали имя тула ПОДСТРОКОЙ по ``docker logs voice-assistant``. Это не
работает: ``dialog_node`` на каждом ходе печатает в лог весь запрос к
LLM, включая строку

    tools(56): clear_waypoints, compose_music, ..., stop_music, ...

и системный промпт, где тулы упомянуты по именам в правилах.

Замер на живом роботе (run 34408526453, акт 1 ночного марафона, 1065
строк лога, 11 минут прогона)::

    TOOL                       bare  quoted  zapros
    get_current_time             38       4       1   ← реально вызывался
    get_battery_level            36       4       1   ← реально вызывался
    get_sound_info               31       4       1   ← реально вызывался
    get_music_state              17       0       0   ← НЕ вызывался
    move_direction               17       0       0   ← НЕ вызывался
    clear_waypoints              17       0       0   ← НЕ вызывался
    stop_music                   17       0       0   ← НЕ вызывался

Голое имя даёт 17 совпадений у тула, который не вызывали ни разу — это
пол, который создаёт сам лог запроса. Отсюда два следствия, и оба плохие:

* ``expected_tool_calls`` проходил ВСЕГДА. GATE-1 печатал
  «✅ all checks passed» независимо от поведения робота — то есть
  ADR-0022 гейт был декоративным.
* ``must_not_call`` падал ВСЕГДА, когда его выставляли. В акте 1
  марафона шаг «у тебя сейчас играет музыка?» получил
  «❌ forbidden tool calls invoked: ['stop_music', 'request_music']»,
  хотя робот в этом ходе не вызвал вообще ни одного тула (``tools=[]``).

Как отличить вызов от доступности
=================================
Реальный вызов оставляет в логе имя тула В КАВЫЧКАХ или после явного
маркера исполнения:

    dialog_node: ✅ [turn] process_input returned: ... tools=['get_current_time', 'speak_text']
    dialog_node:   [3] assistant: '' tool_calls=(ToolCall(id='...', name='get_current_time', ...),)
    dialog_node: 📤 Отправлен запрос b5119339: get_current_time
    mcp_server:    📥 Запрос выполнения: get_current_time с параметрами {}
    mcp_server:    ✅ Инструмент get_current_time выполнен успешно

Списки доступных тулов и текст промпта имён в кавычках не содержат —
там они через запятую без кавычек. Поэтому кавычки и маркеры исполнения
дают чистый ноль на невызванных тулах (колонки quoted/zapros выше).

Голых кавычек с #5008 мало: мост команд печатает диагностику
``tool_not_available → в запрос добавлены тулы ['get_music_state', ...]``
(``command_bridge.py``) — это каталог, добавленный в СЛЕДУЮЩИЙ запрос, а
не вызов. Имя в кавычках считается вызовом только внутри конструкции
вызова (``tools=[...]``, ``actions=[...]``, ``ToolCall(name=...)``,
``tool_calls=[...]``, ``tools(<digits>): 'x'``); диагностика в этот
список не входит. Каталог ``tools(56): stop_music, ...`` без кавычек
вызовом не является.

Контракт функции
================
``tool_invoked(logs, frag)``:

* ``frag`` похож на имя тула (``^[a-z][a-z0-9_]*$``) → ищем ТОЛЬКО
  маркеры реального вызова;
* иначе (``"STOP command received"``, ``"Cancel: new STT input"``,
  ``"session reset"``) → обычный подстрочный поиск, как раньше.

Второе правило обязательно: сценарии кладут в ``must_not_call`` не
только имена тулов, но и куски строк лога (например, проверка «добавка
куплета не оборвала песню» ищет отсутствие ``STOP command received``).
Ломать этот способ нельзя.
"""

from __future__ import annotations

import re

__all__ = ["TOOL_NAME_RE", "invocation_markers", "tool_invoked", "strip_llm_request_dump",
           "first_invocation_position", "VOICE_CYCLE_MARKERS",
           "registration_outcome", "registration_expected",
           "registration_failures", "registration_pending",
           "identify_failures", "robot_speech", "keyword_hit", "REGEX_PREFIX",
           "drop_unspoken_cancels", "repeated_numerals", "count_continuation_failures",
           "count_reach", "count_end_failures",
           "filler_speech_ids", "count_plan_started",
           "retry_block_reason", "step_verdict", "patterns_missing"]

# Маркеры голосового ответа (любой из них обозначает «робот начал говорить»).
# Используются для assertion «discovery tool был вызван ДО голосового ответа»
# (issue #2406 — verbal-only LLM answers на discovery/inquiry-шагах).
# Все маркеры — lower-case: вызывающий сравнивает с логом в lower-case.
VOICE_CYCLE_MARKERS = (
    # TTS-запрос v2: финальный текст отправлен владельцу речи.
    "🔊 tts:",
    # tool_calls перечисление (speak_text = голосовой ответ, не молчание).
    "'speak_text'",
    # mcp_server финальный ack по speak_text.
    "инструмент speak_text выполнен",
    # TTS ack от yandex_tts / minimax_tts.
    "tts finished",
)

# Issue #3860: дамп LLM-запроса (``deepseek.py::_dump_llm_request``) печатает промпт, историю и
# ``recent_actions`` прошлых ходов -- там имена тулов в кавычках, то есть маркеры вызова.
# В выводе launch у строки дампа есть префикс ``[dialog_node-3]``. Зеркало bash-функции
# ``strip_llm_request_dump`` из e2e_voice_lib.sh, НО с дополнительным альтернативой ``LLM RESPONSE``
# (#4694): дамп ответа отклонённой попытки несёт имена тулов в JSON actions (``"stop_music"``), и
# must_not считал НЕисполненный вызов исполненным. Bash-зеркало не режет RESPONSE: оно питает
# только pattern-check шага, а паттерны сценариев не опираются на имена тулов из ответов.
_DUMP_PREFIX = r"^(?:\[[A-Za-z0-9_]+-[0-9]+\])?\s*"
_DUMP_LINE_RE = re.compile(
    r"LLM REQUEST (?:START|END)"
    r"|LLM RESPONSE"
    r"|" + _DUMP_PREFIX + r"\[[0-9]+\] [A-Za-z_]+: "
    r"|" + _DUMP_PREFIX + r"tools\([0-9]+\): "
)


def strip_llm_request_dump(logs: str) -> str:
    """Лог без строк дампа LLM-запроса и ответа. Режем по форме строки, не блоком START..END:
    при обрезке ``--since`` END может отсутствовать, и блочный фильтр съел бы остаток лога."""
    return "\n".join(line for line in logs.split("\n") if not _DUMP_LINE_RE.search(line))


#: Как выглядит имя тула. Все 56 зарегистрированных тулов —
#: snake_case из ``def name(self) -> str`` в rob_box_mcp_tools/tools/*.py.
TOOL_NAME_RE = re.compile(r"^[a-z][a-z0-9_]*$")


def invocation_markers(tool: str) -> list:
    """Подстроки, каждая из которых доказывает РЕАЛЬНЫЙ вызов ``tool``.

    Все — lower-case: вызывающий сравнивает с логом в lower-case.

    Кавычечные маркеры — только внутри конструкции вызова, не голое имя в
    кавычках: диагностика моста ``в запрос добавлены тулы ['x', ...]``
    печатает каталог, а не вызов (#5008). Конструкции:

    * ``tools=['x']`` / ``actions=['x']`` — итог хода и вердикт моста;
    * ``ToolCall(... name='x' ...)`` — вызов в истории запроса;
    * ``tool_calls=[('x', ...]`` — дамп ответа модели;
    * ``"tool": "x"`` — действие в JSON (query_results, recent_actions,
      отклонённая попытка). Дамп запроса режется
      :func:`strip_llm_request_dump` ДО вердикта (#3860); голый поиск по
      окну без чистки обязан видеть ту же форму, иначе #3860 врёт наоборот;
    * ``tools(<digits>): 'x'`` — turn-tools с именем В КАВЫЧКАХ. Каталог
      ``tools(56): stop_music, ...`` печатает имена БЕЗ кавычек и вызовом
      не является (run 34408526453).
    """
    t = tool.lower()
    quoted = """['\"]%s['\"]""" % re.escape(t)
    return [
        re.compile(r"""\btools=\[(?:[^\]\n]*,\s*)?""" + quoted),
        re.compile(r"""\bactions=\[(?:[^\]\n]*,\s*)?""" + quoted),
        re.compile(r"""\btoolcall\([^)\n]*\bname=""" + quoted),
        re.compile(r"""\btool_calls=\[(?:[^\]\n]*,\s*)?\(""" + quoted),
        re.compile(r"""\btools\([0-9]+\):\s*(?:[^'\n]*,\s*)?""" + quoted),
        re.compile(r"""['"]tool['"]\s*:\s*""" + quoted),
        # dialog_node → mcp_server и обратно: имя после маркера, без кавычек
        "запрос выполнения: %s" % t,
        "инструмент %s выполнен" % t,
        "публикую результат для %s" % t,
    ]


def tool_invoked(logs: str, frag: str) -> bool:
    """True, если ``frag`` найден как РЕАЛЬНЫЙ вызов (или как обычная
    подстрока, если ``frag`` — не имя тула)."""
    if frag is None:
        return False
    low = logs.lower()
    frag_l = frag.strip().lower()
    if not frag_l:
        return False
    if not TOOL_NAME_RE.match(frag_l):
        # свободный текст (кусок строки лога) — поведение как было
        return frag_l in low
    return any(_marker_found(low, m) for m in invocation_markers(frag_l))


def first_invocation_position(logs: str, tool: str) -> int | None:
    """Позиция первого РЕАЛЬНОГО вызова ``tool`` в ``logs`` (lower-case
    индекс первого символа матча), или ``None`` если тул не вызывался.

    Используется для assertion «discovery tool был вызван ДО голосового
    ответа» (issue #2406, ретро n313). Возвращаем позицию (int), чтобы
    вызывающий мог сравнить её с позицией первого voice-cycle маркера.

    Не-имя тула (free text) — функция НЕ поддерживает, контракт ``TOOL_NAME_RE``.
    Вызывающий валидирует имя до вызова.
    """
    if not tool or not TOOL_NAME_RE.match(tool.lower()):
        return None
    low = logs.lower()
    return _first_marker_position(low, invocation_markers(tool.lower()))


def _marker_found(lowered_logs: str, marker: "str | re.Pattern[str]") -> bool:
    """Маркер есть в lower-case логе: подстрока или регэксп конструкции."""
    if isinstance(marker, str):
        return marker in lowered_logs
    return marker.search(lowered_logs) is not None


def _marker_position(lowered_logs: str, marker: "str | re.Pattern[str]") -> int | None:
    """Индекс первого вхождения маркера в lower-case логе, или ``None``."""
    if isinstance(marker, str):
        found = lowered_logs.find(marker)
        return found if found != -1 else None
    match = marker.search(lowered_logs)
    return match.start() if match else None


def _first_marker_position(lowered_logs: str, markers: list | tuple) -> int | None:
    """Индекс первого вхождения любой подстроки или конструкции вызова.

    Возвращает ``None`` если ни один маркер не найден. Раньше аналогичный
    код был inline в check_acceptance, теперь — общий хелпер.
    """
    earliest: int | None = None
    for m in markers:
        idx = _marker_position(lowered_logs, m)
        if idx is None:
            continue
        if earliest is None or idx < earliest:
            earliest = idx
    return earliest


def first_voice_cycle_position(logs: str) -> int | None:
    """Позиция первого маркера голосового цикла в ``logs`` (lower-case индекс),
    или ``None`` если голосового ответа ещё не было.

    Используется для assertion «discovery tool был вызван ДО первого
    голосового ответа» (issue #2406). Маркеры те же, что в soft-hint
    ``check_gate1_aggregate``: 'tts finished' / 'speak_text' в списке tools=
    или TTS-запрос ``🔊 TTS:``. Промежуточная фраза ``understand.progress``
    содержательным ответом не считается.
    """
    low = logs.lower()
    progress_pending = False
    filler_speech_ids: set[str] = set()
    offset = 0
    for line in low.splitlines(keepends=True):
        if "🧭 [turn-v2] промежуточная фраза:" in line:
            progress_pending = True
        if progress_pending and "🔊 tts:" in line:
            progress_pending = False
            match = re.search(r"speech_id=([a-z0-9]+)", line)
            if match:
                filler_speech_ids.add(match.group(1))
            offset += len(line)
            continue
        if not any(f"speech_id={speech_id}" in line for speech_id in filler_speech_ids):
            positions = [line.find(marker) for marker in VOICE_CYCLE_MARKERS if line.find(marker) >= 0]
            if positions:
                return offset + min(positions)
        offset += len(line)
    return None


# =============================================================================
# Issue #2764: expected_keywords искались по ВСЕМУ логу шага
# =============================================================================
# Та же болезнь, что вылечена выше для имён тулов, только в другом канале.
# ``check_acceptance`` матчил ``expected_keywords`` подстрокой по всему
# ``docker logs voice-assistant --since <шаг>``. А в этот лог попадает и
# реплика САМОГО ГОВОРЯЩЕГО, и подпись диктора, которую ставит
# speaker_id_node:
#
#   dialog_node: user_input='[Spkr:Саша] привет, давай знакомиться...'
#   dialog_node: 👤 [issue 1077] Speaker: 'Саша' conf=0.81
#
# Из-за этого три из четырёх keyword-проверок акта 2 были тавтологиями —
# зелёными независимо от поведения робота (замер 22.09.2026):
#
#   n207_recall_sasha      KW=['Саш']                 говорит Саша → «Саш» в логе всегда
#   n209_recall_boris      KW=['Борис|Спартак|пицц']  говорит Борис → «Борис» в логе всегда
#   n211_who_do_you_know   KW=['Саш', 'Борис']        половина ключа бесплатная
#
# А шаг n207 при этом объявлен в сценарии как проверка связки
# «голос → профиль → факты, а не просто вежливый ответ». Проверки не было.
#
# Ключевые слова ищутся только в TTS-запросах и вызовах speak_text.
# Исторический spoken= из удалённого движка v1 не доказывает озвучивание (#4354).
_VOICED_PATTERNS = (
    # 🔊 TTS: ... text='...'  — text идёт последним полем строки. repr()
    # берёт двойные кавычки, если в тексте есть апостроф: без второй ветки
    # такая фраза выпала бы из речи совсем (spoken= её больше не страхует).
    re.compile(r"🔊 TTS:.*?\btext=(?:'(.*?)'|\"(.*?)\")\s*$", re.MULTILINE),
    # Запрос выполнения: speak_text с параметрами {'text': '...', ...}
    re.compile(
        r"speak_text с параметрами \{'text':\s*(?:'(.*?)'|\"(.*?)\")\s*[,}]"
    ),
)


def _voiced_texts(line: str) -> list:
    out: list = []
    for pat in _VOICED_PATTERNS:
        for m in pat.finditer(line):
            out.append(m.group(1) if m.group(1) is not None else m.group(2))
    return out


def robot_speech(logs: str) -> str:
    """Только то, что робот ПРОИЗНЁС, склеенное в одну строку.

    Пустая строка означает «робот в этом окне не сказал ничего» — это
    валидный (красный) исход шага, а не сбой парсера: молчащий робот не
    должен проходить keyword-проверку.

    Одна функция на ``expected_keywords``, ``must_not_say`` и
    ``when_robot_asked`` — правило «что считается речью» у них общее.
    """
    if not logs:
        return ""
    return "\n".join(text for line in logs.splitlines() for text in _voiced_texts(line))


#: Строка ``expected_keywords`` / ``must_not_say`` с этим префиксом -- регэксп по речи робота, а не подстроки.
REGEX_PREFIX = "re:"


def keyword_hit(logs: str, kw: str) -> bool:
    """``kw`` (алтернативы через ``|``) найден в РЕЧИ робота.

    Контракт совпадает со старым ``_keyword_hit``: регистронезависимо,
    ``|`` — это ИЛИ, пустые альтернативы игнорируются.

    Префикс ``re:`` (:data:`REGEX_PREFIX`) -- вся строка после него регэксп (``|`` внутри -- альтернация регэкспа, а не
    разбор на подстроки; ``re.IGNORECASE | re.MULTILINE``, фразы речи разделены переводом строки). Нужен запретам на
    ОБРАЩЕНИЕ по имени (``must_not_say``): подстрока «Нина.» краснит и честный пересказ истории, регэксп -- нет (#4218).
    Битый регэксп не совпал (как ``patterns_missing``).
    """
    speech = robot_speech(logs).lower()
    if not speech:
        return False
    if kw.startswith(REGEX_PREFIX):
        try:
            return re.search(kw[len(REGEX_PREFIX):], speech, re.IGNORECASE | re.MULTILINE) is not None
        except re.error:
            return False
    return any(v.strip() and v.strip() in speech for v in kw.lower().split("|"))


# ── Issue #2846: «register_speaker вызван» != «голос зарегистрирован» ─────────
#
# Живой прогон 35875477264 (акт 2, develop f9b826d): шаги n201…n202c получили
# ``E2E_STEP … OK``, а speaker_id_node отклонял КАЖДУЮ регистрацию:
#
#   [speaker_id_node] ⚠️ [issue #2829] register_request for 'Саша' has no
#       utterance_id -- honest refusal instead of registering whoever speaks next
#   [dialog_node]   ⚠️ [issue #2829] Регистрация 'Саша' отклонена:
#       no_utterance_context (utterance_id=None)
#
# ``expected_tool_calls``/``discovery_tools`` доказывают только, что LLM
# ДЁРНУЛА тул. register_speaker — fire-and-forget публикация в топик: тул
# «выполнен успешно» и тогда, когда нода биометрии профиль не завела.
# Исход регистрации виден ТОЛЬКО по логу speaker_id_node / dialog_node.
#
# Регэкспы ниже — копии f-строк из кода робота, а не «похожий вид»
# (src/rob_box_voice/rob_box_voice/speaker_id_node.py):
#   _do_register:            ✅ Speaker '{name}' registered (id=…)
#   _do_register (ADR-0127): ⚠️ Speaker '{name}' (id=…) — голос похож на уже известного …
#   _do_register:            🔗 Speaker '{name}' merged into existing profile (id=…)
#   _do_register (#3858):    🏷️ [issue #3858] '{name}' представился — имя присвоено профилю без имени (id=…)
#   _on_register_request:    register_request for '{name}' has no utterance_id
#   _register_after_wait:    register_request for '{name}': no embedding for utterance=…
#   _do_register (#2769):    Registration of '{name}' rejected — audio too short
# и dialogue_node.py (_on_speaker_result):
#   Регистрация '{name}' отклонена: {error} (utterance_id=…)
#   Регистрация '{name}' отклонена — реплика …с короче …   (too_short)
# Отказ ищется по ОБЕИМ нодам: dialog_node параллельно правят (#2842), и
# если его строка поменяется, строка speaker_id_node всё равно поймает отказ.

REGISTER_TOOL = "register_speaker"

_REG_ACCEPTED_RES = (
    # Новый профиль (и тёзка #2747 — у него та же строка).
    re.compile(r"✅ Speaker '([^']*)' registered \(id=[0-9a-f]*\)"),
    # ADR-0127: голос похож на чужой, имя другое — заведён ОТДЕЛЬНЫЙ профиль.
    # Это принятая регистрация (данные целы); переспрос проверяют n722/n723.
    re.compile(r"Speaker '([^']*)' \(id=[0-9a-f]*\) — голос похож на уже известного"),
    # #3858 (unnamed_profiles_enabled=true): первая фраза незнакомого голоса >= 3 с уже завела безымянный профиль,
    # представление присваивает имя ЕМУ. Строки «✅ … registered» тогда нет, а профиль с именем есть и дубля нет --
    # это принятая регистрация (не склейка с чужим профилем: _REG_MERGED_RE её не видит).
    re.compile(r"\[issue #3858\] '([^']*)' представился — имя присвоено профилю без имени \(id=[0-9a-f]*\)"),
)
_REG_MERGED_RE = re.compile(
    r"Speaker '([^']*)' merged into existing profile \(id=[0-9a-f]*\)"
)
_REG_REJECTED_RES = (
    (re.compile(r"register_request for '([^']*)' has no utterance_id"),
     "no_utterance_context"),
    (re.compile(r"register_request for '([^']*)': no embedding for utterance="),
     "utterance_not_found"),
    (re.compile(r"Registration of '([^']*)' rejected"), "too_short"),
)
# Причину dialog_node печатает явно после двоеточия; у too_short вместо
# двоеточия тире — тогда причины в строке нет, и это too_short.
_REG_REJECTED_DIALOGUE_RE = re.compile(
    r"Регистрация '([^']*)' отклонена(?::\s*([A-Za-z_]+))?"
)


def registration_outcome(logs: str) -> dict:
    """Что speaker_id_node СДЕЛАЛ с регистрациями в окне ``logs``.

    ``{"accepted": [имя, …], "merged": [строка, …],
    "rejected": [{"name": …, "reason": …}, …]}`` — без дублей: один и тот
    же отказ печатают обе ноды, в вердикт он должен попасть один раз.
    """
    accepted: list = []
    merged: list = []
    rejected: list = []
    seen_rej: set = set()
    if not logs:
        return {"accepted": accepted, "merged": merged, "rejected": rejected}
    for pat in _REG_ACCEPTED_RES:
        for name in pat.findall(logs):
            if name not in accepted:
                accepted.append(name)
    for m in _REG_MERGED_RE.finditer(logs):
        if m.group(0) not in merged:
            merged.append(m.group(0))

    def _add(name: str, reason: str) -> None:
        if (name, reason) not in seen_rej:
            seen_rej.add((name, reason))
            rejected.append({"name": name, "reason": reason})

    for pat, reason in _REG_REJECTED_RES:
        for name in pat.findall(logs):
            _add(name, reason)
    for name, reason in _REG_REJECTED_DIALOGUE_RE.findall(logs):
        _add(name, reason or "too_short")
    return {"accepted": accepted, "merged": merged, "rejected": rejected}


def _acc_list(acc: dict, key: str) -> list:
    val = acc.get(key) or []
    if not isinstance(val, list):
        return []
    return [v for v in val if isinstance(v, str)]


def registration_expected(acc: dict) -> bool:
    """Обязан ли шаг ДОКАЗАТЬ, что регистрация голоса принята.

    Авто-правило: да, если ``register_speaker`` есть в ``expected_tool_calls``
    или ``discovery_tools`` шага — сценарий, требующий вызова тула, требует
    и его результата (иначе зелёный шаг поверх пустой базы дикторов).
    Явное булево ``require_registration_accepted`` перекрывает авто-правило
    в обе стороны. Не-булево значение — ошибка схемы (её отдаёт
    :func:`registration_failures`), при нём действует авто-правило.
    """
    flag = acc.get("require_registration_accepted")
    if isinstance(flag, bool):
        return flag
    return (REGISTER_TOOL in _acc_list(acc, "expected_tool_calls")
            or REGISTER_TOOL in _acc_list(acc, "discovery_tools"))


def _registration_in_scope(acc: dict) -> bool:
    """Шаг вообще про регистрацию (в т.ч. ``must_not_call: [register_speaker]``)
    — тогда склейка профиля тоже проверяется, как в прежней bash-проверке
    ``*register_speaker*`` scenario-цикла (run 35667281570)."""
    return (registration_expected(acc)
            or REGISTER_TOOL in _acc_list(acc, "must_not_call"))


def registration_pending(acc: dict, logs: str) -> bool:
    """True — исход регистрации ожидается, но в логе его ещё нет.

    speaker_id_node ждёт эмбеддинг фразы до 1.5с (_REGISTER_UTTERANCE_WAIT_SEC)
    после вызова тула. Если LLM дёрнула тул последним действием хода, ack
    может лечь в лог позже, чем харнесс начнёт проверку — check_acceptance
    дочитывает лог, пока эта функция True (не дольше таймаута).
    """
    if not registration_expected(acc):
        return False
    out = registration_outcome(logs)
    return not (out["accepted"] or out["merged"] or out["rejected"])


def registration_failures(acc: dict, logs: str) -> list:
    """Причины FAIL шага по исходу регистрации (пустой список — всё честно).

    * отказ speaker_id_node (``no_utterance_context`` / ``utterance_not_found``
      / ``too_short``) — FAIL, даже если тул «выполнен успешно»;
    * регистрация ожидалась, но ни принятия, ни отказа в логе нет — FAIL:
      не доказано — не принято (ADR-0018);
    * склейка с уже известным профилем — FAIL (перенесено из bash-проверки
      scenario-цикла, чтобы вердикт шага был ОДНОЙ строкой, а не
      «✅ all checks passed» и следом «❌ регистрация СКЛЕИЛАСЬ»).
    """
    failures: list = []
    flag = acc.get("require_registration_accepted")
    if flag is not None and not isinstance(flag, bool):
        failures.append(
            f"require_registration_accepted must be true/false, got {flag!r}"
        )
    if not _registration_in_scope(acc):
        return failures
    out = registration_outcome(logs)
    if out["merged"]:
        failures.append(
            "speaker registration merged into an existing profile: "
            + "; ".join(out["merged"])
            + " (not a separate profile, run 35667281570)"
        )
    if not registration_expected(acc):
        return failures
    if out["rejected"]:
        failures.append(
            "speaker registration REJECTED by speaker_id_node: "
            + ", ".join(f"{r['name']!r} {r['reason']}" for r in out["rejected"])
            + " (issue #2846: register_speaker was called, no profile saved)"
        )
    elif not (out["accepted"] or out["merged"]):
        failures.append(
            "speaker registration NOT confirmed: no \"✅ Speaker '<name>' "
            "registered\" from speaker_id_node in the step log (issue #2846: "
            "a register_speaker call alone does not prove the voice was saved)"
        )
    return failures


# ── ADR-0134: «незнакомец НЕ опознан как известный» (per-step инвариант) ──────
#
# Контракт лога (см. ADR-0134 §2.1 + speaker_id_node.py:539/543/646-648):
# финальный вердикт identify живёт в строке вида
#   👤 Speaker: 'Борис'        — успешное опознание (порог пройден)
#   👤 Speaker: 'unknown'      — отказ (порог не пройден, is_known=False)
# Поле `must_not_identify_as` в acceptance.json шага — список имён, которых
# НЕ должно быть в этой строке. Любое совпадение → FAIL шага. Это закрывает
# дыру из issue #2754: «незнакомец опознаётся как Борис (0.816), а шаг
# n210_grisha_no_name зелёный, потому что проверяется только must_not_call:
# register_speaker». Сам факт «identify выдал Бориса» теперь ассертится.
#
# Семантика:
# * ищем ТОЛЬКО финальный verdict (Speaker: 'NAME'), а не «identify
#   candidates: best='Борис'» — это диагностика, ещё не вердикт (#2779
#   использует ту же аксиому для must_not_say);
# * если в логе несколько финальных вердиктов (например, retried шаг с
#   двумя попытками) — провисает ЛЮБОЙ из forbidden ⇒ ошибка;
# * пустой список / отсутствие поля → функция возвращает [] (zero effect).

#: Финальный вердикт speaker_id_node. Покрывает ОБА формата лога:
#: * новый (с эмодзи 👤, post-#2754): ``👤 Speaker: 'Борис' (812 ms)`` —
#:   копия f-string speaker_id_node.py:543;
#: * старый (без эмодзи, pre-#2754): ``Speaker: 'Борис' confidence=0.95``
#:   или ``[speaker_id_node] Speaker: 'Борис' confidence=...``.
#: Если завязаться только на 👤 — мы регрессируем #2754 на старых
#: харнессах (см. ADR-0134 §2.1 «устойчивость якоря»). re.MULTILINE
#: не нужен — ищем по всему логу, шаги не должны пересекаться по логу.
_IDENTIFY_VERDICT_RE = re.compile(
    r"(?:👤\s*)?Speaker:\s*['\"]([^'\"]+)['\"]"
)


def identify_failures(acc: dict, logs: str) -> list:
    """Причины FAIL шага по инварианту ``must_not_identify_as`` (ADR-0134).

    Возвращает список строк-причин. Пустой список — инвариант выполнен:
    ни одно из запрещённых имён не появилось в финальном вердикте identify.

    Формат ``acc``::

        {"must_not_identify_as": ["Борис", "Саша"]}     # список str'ов

    Невалидный тип элемента (не str) — отдельная причина FAIL с подсказкой,
    инвариант всё равно проверяется по остальным (best-effort).
    """
    raw = acc.get("must_not_identify_as", []) or []
    if not isinstance(raw, list):
        return [
            f"must_not_identify_as must be list[str], got {type(raw).__name__}"
        ]
    forbidden: list[str] = []
    type_errors: list[str] = []
    for i, name in enumerate(raw):
        if isinstance(name, str):
            forbidden.append(name)
        else:
            type_errors.append(
                f"must_not_identify_as[{i}] is not str: {name!r}"
            )
    if not forbidden and not type_errors:
        return []
    failures: list = list(type_errors)
    if not forbidden:
        return failures
    # Все forbidden-имена → один проход regex, чтобы не сканровать лог
    # по разу на каждое имя (на act 2 лог шага бывает 100+ КБ).
    verdicts = _IDENTIFY_VERDICT_RE.findall(logs)
    if not verdicts:
        # Вердикта нет вообще — это нормально (шаг не дошёл до биометрии,
        # например wake-gate SKIP). Инвариант не нарушен, провисать
        # нечего. Возвращаем type_errors, если были.
        return failures
    for forbidden_name in forbidden:
        if forbidden_name in verdicts:
            failures.append(
                f"speaker identified as forbidden name {forbidden_name!r} "
                f"(ADR-0134 / issue #2754: незнакомец опознан как известный "
                f"диктор; финальный вердикт 👤 Speaker: '{forbidden_name}' "
                f"в логе шага)"
            )
    return failures


# ── Issue #2902: не повторять шаг поверх изменённого состояния ──────────────
# Принятая регистрация уже записана в БД. Озвученный вопрос следующего
# шага меняет смысл повторной реплики. Харнесс не откатывает это состояние.


def retry_block_reason(logs: str, next_when_robot_asked: str = "") -> str:
    """Почему повтор шага после проваленной попытки делать НЕЛЬЗЯ.

    ``logs`` — лог voice-assistant за окно ЭТОЙ попытки,
    ``next_when_robot_asked`` — поле ``when_robot_asked`` СЛЕДУЮЩЕГО шага
    сценария. Пустая строка — попытка состояния не изменила, ретрай можно.

    Улики смены состояния:

    * регистрация голоса принята или склеена (профиль уже в базе — повтор
      проверял бы повторную регистрацию, а не первую);
    * речь попытки совпала с ``when_robot_asked`` следующего шага — сценарий
      сам объявил этот вопрос сменой хода: следующий шаг на него отвечает.
    """
    if not logs:
        return ""
    reasons: list = []
    reg = registration_outcome(logs)
    if reg["accepted"]:
        reasons.append(
            "speaker registration accepted: "
            + ", ".join(repr(n) for n in reg["accepted"])
        )
    if reg["merged"]:
        reasons.append("speaker registration merged into an existing profile")
    pattern = (next_when_robot_asked or "").strip()
    if pattern:
        try:
            asked = re.search(pattern, robot_speech(logs), re.IGNORECASE)
        except re.error:
            asked = None
        if asked:
            reasons.append(
                f"robot already asked what the next step answers "
                f"(when_robot_asked={pattern!r})"
            )
    return "; ".join(reasons)


# ── Вердикт acceptance шага: ОДНА функция для живого харнесса и сухого стенда ──
#
# Раньше это был python-heredoc внутри ``check_acceptance`` (e2e_voice_test.sh): сухой прогон марафона
# (``scripts/dialog/dry_marathon.py``, #3906) не мог звать те же правила и писал бы вторую реализацию. Теперь
# heredoc — несколько строк, а правила живут здесь; в этот же файл, потому что harness копирует на билд-машину
# фиксированный список файлов (``L-E2E Voice Test.yml``), и новый файл туда бы не доехал.

_VOICE_CHANGED_RE = re.compile(r"\[set_voice\] voice='([^']*)'\s+provider=(\S+)\s+default=(\S+)")


def patterns_missing(logs: str, patterns: list) -> list:
    """Какие из ``patterns`` шага (``grep -E``, регистр важен, как ``check_patterns`` харнесса) в логе не найдены.
    Битый регэксп считается ненайденным, а не падением проверки."""
    missing: list = []
    for pat in patterns or []:
        try:
            found = re.search(pat, logs) is not None
        except re.error:
            found = False
        if not found:
            missing.append(pat)
    return missing


# ── #4196 / #4207: отмена несказанного и повтор счёта в одном шаге ───────────────
#
# ``must_not_call: ["SpeechEvent cancelled"]`` (n807, добавка к идущей речи не должна её рвать) краснел и за
# ``cancelled spoken_chars=0`` -- выброшенный пред-синтез заменённого при правке сегмента, который ещё не звучал
# (марафон-5, run 40801693422): красный не про речь. Рвётся ЗВУЧАЩАЯ речь: ``started`` был, или прозвучали символы.

_UNSPOKEN_CANCEL_RE = re.compile(r"SpeechEvent cancelled speech_id=(\w+)\b[^\n]*?\bspoken_chars=0\b")
_STARTED_RE = re.compile(r"SpeechEvent started speech_id=(\w+)")


def drop_unspoken_cancels(logs: str) -> str:
    """Лог без строк ``SpeechEvent cancelled ... spoken_chars=0`` реплик, у которых в окне нет ``started``.

    Такая реплика не звучала: её отмена -- правка плана, а не обрыв речи. Отмена реплики со ``started`` в окне (в том
    числе до первых символов) и любая отмена с ``spoken_chars>0`` остаются в логе и по-прежнему ловятся. Граница:
    реплика, начавшаяся ДО окна шага и отменённая с ``spoken_chars=0``, неотличима от несказанной -- её отмену харнесс
    не вменяет (``progress`` приходит раньше любой заметной речи)."""
    started = set(_STARTED_RE.findall(logs))

    def keep(line: str) -> bool:
        found = _UNSPOKEN_CANCEL_RE.search(line)
        return not (found and found.group(1) not in started)

    return "\n".join(line for line in logs.split("\n") if keep(line))


_TTS_LINE_RE = re.compile(r"🔊 TTS: speech_id=(\w+),.*?\btext=(?:'(.*?)'|\"(.*?)\")\s*$")
_SPEECH_ID_RE = re.compile(r"speech_id=([a-z0-9]+)")
_ACCEPTED_RE = re.compile(r"✅ ПРИНЯТО")
# Промежуточная фраза хода (``understand.progress``) -- не ответ. Тот же маркер, что в
# :func:`first_voice_cycle_position`: строка помечает speech_id ближайшего ``🔊 TTS``.
_PROGRESS_MARKER = "🧭 [turn-v2] промежуточная фраза:"

# Числительные счёта. Составное («двадцать один») -- одно число, а не два слова: регэксп 1..20 резал его на
# «двадцать» и «один», и правка поверх идущего счёта краснела ложным повтором (#4986, акт 8, run 44808584641).
_ONES = (
    "один",
    "два",
    "три",
    "четыре",
    "пять",
    "шесть",
    "семь",
    "восемь",
    "девять",
    "десять",
    "одиннадцать",
    "двенадцать",
    "тринадцать",
    "четырнадцать",
    "пятнадцать",
    "шестнадцать",
    "семнадцать",
    "восемнадцать",
    "девятнадцать",
)
_TENS = (
    ("девяносто", 90),
    ("восемьдесят", 80),
    ("семьдесят", 70),
    ("шестьдесят", 60),
    ("пятьдесят", 50),
    ("сорок", 40),
    ("тридцать", 30),
    ("двадцать", 20),
)
_NUMERALS = _ONES + tuple(word for word, _value in _TENS)
# Составное -- только десятки 20..90 + единицы 1..19. Любое первое слово здесь съедало бы следующее:
# «девять, десять» читалось бы как одно число, и повтор девятки проверка бы не поймала.
_TENS_WORD_RE = "|".join(word for word, _value in _TENS)
_ONES_WORD_RE = "|".join(sorted(_ONES, key=len, reverse=True))
_COMPOUND_RE = re.compile(
    r"(?<![а-яё])(?:(%s)(?:\s+(%s))?|(%s))(?![а-яё])" % (_TENS_WORD_RE, _ONES_WORD_RE, _ONES_WORD_RE)
)
_TENS_VALUE = {word: value for word, value in _TENS}
_ONES_VALUE = {word: index + 1 for index, word in enumerate(_ONES)}


def _numeral_value(tens: str, ones: "str | None") -> int:
    """«двадцать один» -> 21, «двадцать» -> 20, «один» -> 1. Составное только из десятков 20..90 и единиц 1..19."""
    base = _TENS_VALUE.get(tens)
    if base is None:
        return _ONES_VALUE[tens]
    if ones is None:
        return base
    return base + _ONES_VALUE[ones]


def _spoken_numbers(speech: str) -> list:
    """Числа звучавшей речи по порядку, составные целиком. «двадцать один» -- 21, не 20 и 1.

    Десятки и единицы -- разные группы регэкспа: составное строится только из десятков 20..90, поэтому «девять,
    десять» остаётся двумя числами, а не одним.
    """
    out = []
    for match in _COMPOUND_RE.finditer(speech.lower().replace("ё", "е")):
        head = match.group(1) or match.group(3)
        out.append(_numeral_value(head, match.group(2)))
    return out


def filler_speech_ids(logs: str) -> "set[str]":
    """speech_id промежуточных фраз хода: реплика, помеченная ``промежуточная фраза`` перед своим ``🔊 TTS``.

    Тот же принцип, что в :func:`first_voice_cycle_position` (#2406): филлер -- не содержательный ответ и не счёт.
    """
    pending = False
    found: set = set()
    for line in logs.lower().split("\n"):
        if _PROGRESS_MARKER in line:
            pending = True
        if pending and "🔊 tts:" in line:
            pending = False
            match = _SPEECH_ID_RE.search(line)
            if match:
                found.add(match.group(1))
    return found


def _own_step_logs(logs: str) -> str:
    """Окно от собственного ``✅ ПРИНЯТО`` шага: речь до него принадлежит предыдущему шагу.

    PLAY шага с barge-in ставится на 3 с раньше, чем кончится речь предыдущего, и ``docker logs --since`` захватывает
    её целиком (#4986: окно n807 началось за 3 с до счёта n806 и забрало числа 1..30). Первое ``✅ ПРИНЯТО`` окна --
    команда того, предыдущего шага (её речь ещё звучала); второе -- фраза самого шага. Окно с одним ``✅ ПРИНЯТО``
    не режется: barge-in чужой речи в него не занёс.
    """
    lines = logs.split("\n")
    hits = [i for i, line in enumerate(lines) if _ACCEPTED_RE.search(line)]
    if len(hits) < 2:
        return logs
    return "\n".join(lines[hits[1] :])


def _sounded_speech(logs: str) -> str:
    """Речь, которая ЗВУЧАЛА: тексты ``🔊 TTS`` реплик со ``SpeechEvent started`` (строка TTS ложится при приёме
    реплики, и отменённый до старта пред-синтез попал бы в неё). Нет ни одного ``started`` (v1, сухой лог) --
    :func:`robot_speech`. Речь филлера (:func:`filler_speech_ids`) и речь до собственного ``✅ ПРИНЯТО`` шага
    (:func:`_own_step_logs`) не входят: первая -- не ответ, вторая -- предыдущий шаг."""
    own = _own_step_logs(logs)
    started = set(_STARTED_RE.findall(own))
    fillers = filler_speech_ids(own)
    if not started:
        return robot_speech(own)
    out: list = []
    for line in own.split("\n"):
        found = _TTS_LINE_RE.search(line)
        if found and found.group(1) in started and found.group(1) not in fillers:
            out.append(found.group(2) if found.group(2) is not None else found.group(3))
    return "\n".join(out)


def repeated_numerals(logs: str) -> list:
    """Числительные 1..20, прозвучавшие в окне больше одного раза (счёт не должен идти по кругу после правки).

    Считается звучавшая речь (:func:`_sounded_speech`), регистр не важен, составные -- целиком (:func:`_spoken_numbers`):
    «двадцать один» -- это 21, и слово «один» внутри него повтором единицы не является. Возвращает ``["9 x2", ...]``
    по значениям чисел: слово «двадцать» из «двадцать один» и из «двадцать два» -- разные числа, не повтор.
    """
    counts: dict = {}
    for number in _spoken_numbers(_sounded_speech(logs)):
        counts[number] = counts.get(number, 0) + 1
    return ["%d x%d" % (number, n) for number, n in sorted(counts.items()) if n > 1]


_STEP_RE = re.compile(r"(?<![а-яё])шаг")


def count_continuation_failures(logs: str) -> list:
    """Правка звучащего счёта («добавляй слово шаг», #4207) продолжила его, а не начала заново: механизм речи.

    Смотрит звучавшую речь окна (:func:`_sounded_speech`), числа целиком, включая составные выше 20 (:func:`_spoken_numbers`):
    счёт был слышен; идёт не с единицы; числа следуют подряд (+1, без возврата и пропусков); после первого числа окна
    прозвучало слово «шаг», и оно идёт С ЧИСЛАМИ (:func:`_numbers_with_step`): хотя бы одно число сказано со своим
    «шаг», и после первого такого каждое следующее -- тоже, до конца счёта. Возвращает список причин (пусто --
    продолжение верное).

    Числа до первого «шаг» не судятся: реплика, синтезированная до правки, звучит в прежнем виде (О7). Без правила о
    числах шаг был ложно зелёным: 12.12.2026 (запуск 48921012113) робот досчитал до сорока голыми числами и сказал
    «шаг.» отдельной репликой в конце."""
    speech = _sounded_speech(logs).lower()
    numbers = _spoken_numbers(speech)
    if not numbers:
        return ["no count heard in the window"]
    failures: list = []
    if 1 in numbers:
        failures.append("count restarted from one after the edit")
    broken = [f"{a}->{b}" for a, b in zip(numbers, numbers[1:]) if b != a + 1]
    if broken:
        failures.append(f"numbers not consecutive: {broken}")
    if not _STEP_RE.search(speech):
        failures.append("word 'шаг' not spoken after the edit")
        return failures
    stepped = _numbers_with_step(speech)
    if True not in stepped:
        failures.append("word 'шаг' is spoken apart from the numbers: no number is followed by it")
        return failures
    after = stepped[stepped.index(True) :]
    if not all(after):
        failures.append(f"word 'шаг' does not stay with the numbers: {after.count(False)} of {len(after)} numbers after the first 'шаг' are bare")
    return failures


def _numbers_with_step(speech: str) -> list:
    """По числу звучавшей речи -- сказано ли оно со словом «шаг»: слово стоит в той же реплике после числа и до
    следующего числа («восемь шаг, девять шаг», «восемь, шаг.»). «Шаг.» отдельной репликой к числу не относится."""
    out: list = []
    for line in speech.lower().replace("ё", "е").split("\n"):
        found = list(_COMPOUND_RE.finditer(line))
        ends = [match.start() for match in found[1:]] + [len(line)]
        out.extend(bool(_STEP_RE.search(line[match.end() : end])) for match, end in zip(found, ends))
    return out


# ── #4077 / М9: n802 ложный PASS по SpeechEvent started при урезанном счёте ─────────
#
# «посчитай до сорока» → модель «Считаю… Один… Десять.» (80 симв.) -- шаг зелёный: ждал только
# ``SpeechEvent started``. Конец речи окно не видит (n803 barge-in). Длину плана судим по TTS и по
# старту выступления: счёт кодом на «до сорока» → poem ``segments=8`` (по пять чисел, COUNT_PER_SEGMENT).

#: Чисел на сегмент выступления-счёта (``knowledge.COUNT_PER_SEGMENT`` ядра диалога): ``segments=N`` → до N×5.
#: С ядра 0.7.45 (#4342, решение Шифу 11.12) сегмент счёта -- пять чисел, раньше было десять: с прежним множителем
#: счёт, урезанный до десяти (два сегмента), сошёл бы за двадцать.
_COUNT_PER_SEGMENT = 5
_PERFORM_SEGS_RE = re.compile(r"выступление старт kind=\w+\b[^\n]*\bsegments=(\d+)")


def count_plan_started(logs: str) -> bool:
    """В окне есть собственный план счёта шага, а не только филлер.

    План -- ``выступление старт … segments=N`` либо ``🔊 TTS``, не помеченный строкой ``промежуточная фраза``
    (:func:`filler_speech_ids`). Пока его нет, судить длину счёта нечем: окно пусто, потому что счёт ещё не начался,
    а не потому что оборвался (#4985, акт 8, run 44808584641: вердикт снят по «Секунду, думаю.» за 2,3 с до плана).
    """
    if _PERFORM_SEGS_RE.search(logs):
        return True
    fillers = filler_speech_ids(logs)
    kept = [line for line in logs.split("\n") if not any(f"speech_id={sid}" in line.lower() for sid in fillers)]
    return bool(robot_speech("\n".join(kept)).strip())


def count_reach(logs: str) -> int:
    """До какого числа доходит план счёта в окне шага.

    Берёт максимум из числительных в ``🔊 TTS`` (:func:`robot_speech` -- весь план, не только звучавшее; составные
    целиком, :func:`_spoken_numbers`) и из ``выступление старт … segments=N`` × :data:`_COUNT_PER_SEGMENT` (счёт кодом на
    «до сорока» -- poem из 8 сегментов, а barge-in режет окно на первом; без segments урезание до десяти и полный poem
    неразличимы). Речь промежуточной фразы хода (:func:`filler_speech_ids`) в план не входит.
    """
    fillers = filler_speech_ids(logs)
    speech = (
        robot_speech(
            "\n".join(
                line
                for line in logs.split("\n")
                if not any(f"speech_id={speech_id}" in line.lower() for speech_id in fillers)
            )
        )
        .lower()
        .replace("ё", "е")
    )
    reach = max(_spoken_numbers(speech), default=0)
    for found in _PERFORM_SEGS_RE.findall(logs):
        reach = max(reach, int(found) * _COUNT_PER_SEGMENT)
    return reach


def count_end_failures(logs: str, min_end: int) -> list:
    """Счёт короче ``min_end`` (М9 n802: урезание до десяти при ``SpeechEvent started``). Пусто -- длина достаточна.

    Окно без собственного плана счёта (только филлер «Секунду, думаю.», #4985) не судится: счёт ещё не начался, и
    «reaches 0» описывал бы пустое окно, а не обрыв. Настоящий обрыв -- план есть, а до ``min_end`` он не доходит.
    """
    if not min_end:
        return []
    if not count_plan_started(logs):
        return []
    reach = count_reach(logs)
    if reach >= int(min_end):
        return []
    return ["count reaches %d, need at least %d (#4077 n802: silent cut)" % (reach, int(min_end))]


def step_verdict(acc: dict, logs: str, *, label: str = "", timing_path: str = "") -> dict:
    """Вердикт ``acceptance`` шага по логу шага: те же правила, что исполняет ``check_acceptance`` на роботе.

    ``acc`` — блок ``acceptance`` шага сценария, ``logs`` — лог шага (дампы LLM-запроса и ответа режутся
    здесь, #3860, #4694),
    ``timing_path`` — ``timing.json`` харнесса для ``response_max_ms`` (пусто — не проверяется). Результат — словарь
    ``acceptance.json`` (``pass``, ``reason``, поля диагностики).
    """
    import json  # noqa: PLC0415
    import os  # noqa: PLC0415

    logs = strip_llm_request_dump(logs)
    expected_call = acc.get("expected_tool_calls", []) or []
    must_not = acc.get("must_not_call", []) or []
    expected_kw = acc.get("expected_keywords", []) or []
    must_not_say = acc.get("must_not_say", []) or []
    identification_failures = identify_failures(acc, logs)
    discovery_tools_raw = acc.get("discovery_tools", []) or []
    discovery_tools: list = []
    discovery_tool_errors: list = []
    for _dt in discovery_tools_raw:
        if not isinstance(_dt, str) or not TOOL_NAME_RE.match(_dt.lower()):
            discovery_tool_errors.append(
                f"discovery_tools entry {repr(_dt)} is not a tool name "
                f"(must match ^[a-z][a-z0-9_]*$)"
            )
            continue
        discovery_tools.append(_dt)
    voice_changed_req = bool(acc.get("voice_changed", False))
    response_max_ms = acc.get("response_max_ms", 0) or 0

    recognized = ""
    m = re.search(r"✅ ПРИНЯТО(?: \([^)]*\))?:\s*(.+)", logs)
    if m:
        recognized = m.group(1).strip()

    # #4196: отмена несказанного (пред-синтез при правке) -- не обрыв речи; запрет must_not смотрит остальной лог.
    kept_logs = drop_unspoken_cancels(logs)
    actual_calls: list = []
    for c in (expected_call + must_not):
        if tool_invoked(kept_logs, c) and c not in actual_calls:
            actual_calls.append(c)
    missing_expected = [c for c in expected_call if not tool_invoked(logs, c)]
    forbidden_called = [c for c in must_not if tool_invoked(kept_logs, c)]
    repeated_numbers = repeated_numerals(logs) if acc.get("no_repeat_numbers") else []
    count_failures = count_continuation_failures(logs) if acc.get("count_continues") else []
    min_count_end = int(acc.get("min_count_end") or 0)
    count_end_fail = count_end_failures(logs, min_count_end) if min_count_end else []
    found_keywords = [k for k in expected_kw if keyword_hit(logs, k)]
    missing_keywords = [k for k in expected_kw if not keyword_hit(logs, k)]
    forbidden_said = [k for k in must_not_say if keyword_hit(logs, k)]
    robot_said = robot_speech(logs)

    discovery_failures: list = []
    discovery_records: list = []
    voice_pos = first_voice_cycle_position(logs) if discovery_tools else None
    for _dt in discovery_tools:
        tool_pos = first_invocation_position(logs, _dt)
        discovery_records.append({"tool": _dt, "first_invocation_pos": tool_pos, "first_voice_pos": voice_pos})
        if tool_pos is None:
            discovery_failures.append(
                f"discovery tool {_dt!r} was NOT invoked at all "
                f"(issue #2406: LLM bypassed the required tool call)"
            )
        elif voice_pos is not None and tool_pos > voice_pos:
            discovery_failures.append(
                f"discovery tool {_dt!r} invoked at pos {tool_pos}, "
                f"AFTER verbal answer at pos {voice_pos} "
                f"(issue #2406: verbal-only LLM answer before required tool)"
            )

    voice_change_ok = True
    voice_change_detail = ""
    if voice_changed_req:
        set_voice_matches = _VOICE_CHANGED_RE.findall(logs)
        if not set_voice_matches:
            voice_change_ok = False
            voice_change_detail = (
                "voice did not change: no successful [set_voice] log "
                "(set_voice not called or returned voice_unavailable)"
            )
        elif not any(v.strip().lower() != d.strip().lower() for v, _p, d in set_voice_matches):
            voice_change_ok = False
            voice_change_detail = (
                "voice did not change from default: "
                + ", ".join(f"{v}->{d}" for v, _p, d in set_voice_matches)
            )

    measured_ms = None
    if timing_path and os.path.exists(timing_path):
        try:
            with open(timing_path, encoding="utf-8") as fh:
                measured_ms = json.load(fh).get("metrics_ms", {}).get("total_latency_ms")
        except Exception:  # noqa: BLE001 — нет timing.json: response_max_ms не проверяется
            pass

    failures: list = []
    if missing_expected:
        failures.append(f"expected tool calls not invoked: {missing_expected}")
    if forbidden_called:
        failures.append(f"forbidden tool calls invoked: {forbidden_called}")
    if expected_kw and missing_keywords:
        failures.append(f"expected keywords missing in logs: {missing_keywords}")
    if forbidden_said:
        failures.append(f"forbidden phrases spoken by robot: {forbidden_said}")
    if repeated_numbers:
        failures.append(f"numbers spoken more than once (#4207: count restarted after edit): {repeated_numbers}")
    if count_failures:
        failures.append(f"count not continued after the edit (#4207): {count_failures}")
    if count_end_fail:
        failures.append(f"count too short (#4077): {count_end_fail}")
    if identification_failures:
        failures.extend(identification_failures)
    if discovery_tool_errors:
        failures.extend(discovery_tool_errors)
    if discovery_failures:
        failures.extend(discovery_failures)
    registration = registration_outcome(logs)
    registration_fail = registration_failures(acc, logs)
    failures.extend(registration_fail)
    if not voice_change_ok:
        failures.append(voice_change_detail)
    if response_max_ms and measured_ms and measured_ms > response_max_ms:
        failures.append(f"response time {measured_ms}ms > max {response_max_ms}ms")
    return {
        "label": label,
        "expected_tool_calls": expected_call,
        "actual_tool_calls": actual_calls,
        "missing_expected_calls": missing_expected,
        "forbidden_calls": forbidden_called,
        "expected_keywords": expected_kw,
        "robot_speech": robot_said,
        "recognized": recognized,
        "found_keywords": found_keywords,
        "missing_keywords": missing_keywords,
        "must_not_say": must_not_say,
        "forbidden_said": forbidden_said,
        "no_repeat_numbers": bool(acc.get("no_repeat_numbers")),
        "repeated_numbers": repeated_numbers,
        "count_continues": bool(acc.get("count_continues")),
        "count_failures": count_failures,
        "min_count_end": min_count_end,
        "count_reach": count_reach(logs) if min_count_end else 0,
        "count_end_failures": count_end_fail,
        "must_not_identify_as": acc.get("must_not_identify_as", []) or [],
        "identify_failures": identification_failures,
        "discovery_tools": discovery_tools,
        "discovery_records": discovery_records,
        "discovery_first_voice_pos": voice_pos,
        "registration_expected": registration_expected(acc),
        "registration": registration,
        "registration_failures": registration_fail,
        "voice_changed": voice_changed_req,
        "voice_change_ok": voice_change_ok,
        "voice_change_detail": voice_change_detail,
        "response_max_ms": response_max_ms,
        "measured_total_ms": measured_ms,
        "pass": not failures,
        "reason": "; ".join(failures) if failures else "all checks passed",
    }
