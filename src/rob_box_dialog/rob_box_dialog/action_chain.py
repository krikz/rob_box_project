"""Вереница действий (ADR-0165, #4403): команда модели → шаги, оценка времени и тип задачи, фразы плана и итога.

Чистый модуль без портов и часов. Знание (классы в веренице, лимиты типов задач, глаголы фраз) - в ``knowledge``
(``CHAIN_*``), тексты - ``phrases/ru.yaml`` (``chain.*``). Из этого
модуля читают валидатор команды (:func:`runs_as_chain`, :func:`mixed`, :func:`plan_claims`) и раннер шагов хода
(``turn.run_chain``: план, шаги по одному, итог).

Имя не ``chain``: «цепочка» в коде - цепочка провайдеров LLM (``status_feed.describe_chain``).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, Dict, List, Mapping, Optional, Sequence, Tuple

from rob_box_core.tool_catalog import get_tool
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.words import done_claims

if TYPE_CHECKING:  # command импортирует этот модуль (валидатор): типы - только для проверки
    from rob_box_dialog.command import Command, ToolCall

#: Исход шага «сделано»; остальные исходы исполнителя (``rejected``, ``timeout``, ``cancelled``) - «не сделано».
_DONE = "done"
#: Шаг начат, итог придёт позже (озвучка ``say_aloud``: «Озвучил (N с)» скажет её поздний итог): в итоге вереницы его
#: нет - ни «сделал», ни «не сделал».
_PENDING = "pending"


@dataclass(frozen=True)
class Step:
    """Шаг вереницы: вызов модели, его класс (``knowledge.call_class``) и ожидаемая длительность, с."""

    call: "ToolCall"
    cls: str
    expected_s: float


@dataclass(frozen=True)
class Chain:
    """Шаги одной команды в порядке модели и тип задачи (``knowledge.CHAIN_TASKS``)."""

    steps: Tuple[Step, ...]
    task: str

    @property
    def estimate_s(self) -> float:
        """Оценка времени - сумма ожидаемых длительностей шагов (ADR-0165 §4)."""
        return sum(step.expected_s for step in self.steps)

    @property
    def long(self) -> bool:
        """Вереница со фразой плана: дольше ``CHAIN_PLAN_AFTER_S`` (решение Шифу В1). Короче - короткая команда."""
        return self.estimate_s > kn.CHAIN_PLAN_AFTER_S

    @property
    def trips(self) -> int:
        return _trips(self.steps)


@dataclass(frozen=True)
class StepOutcome:
    """Исход шага для итога: статус исполнителя или ``CHAIN_STEP_SKIPPED`` (шаг не начинался); ``note`` - фраза
    владельца о причине провала (``respond``), её итог говорит после «не сделал». ``cut`` - шаг шёл, когда стоп погасил
    вереницу (ADR-0165 §6): его статус - исход владельца (``step_status``), а причины нет - исполнитель подменил исход
    на ``cancelled{stale_epoch}``, и фраза владельца о нём («Остановился.») - о подмене, а не о шаге. ``said`` - шаг
    сделан и на остановке прозвучали слова: реплика (``ToolCall.say``, rob_box_project#5756) или слова хода по приезде
    (``ToolCall.then``): человек слышал, что робот приехал и что он там сказал, - итог такой шаг сделанным не
    перечисляет."""

    step: Step
    status: str
    note: str = ""
    cut: bool = False
    said: bool = False


def _trips(steps: Sequence[Step]) -> int:
    """Сколько шагов везут робота к цели (``CHAIN_TRIP_TOOLS``): по ним маршрут отличается от поручения."""
    return sum(1 for step in steps if step.call.tool in kn.CHAIN_TRIP_TOOLS)


def step_label(call: "ToolCall") -> str:
    """Чем шаг назвать человеку: первое непустое строковое значение аргументов не из перечня схемы тула (имя точки,
    слова запроса музыки; ``intent=track`` и ``action=louder`` - коды, не слова), не код по имени аргумента
    (``id``, ``speaker_id`` - ``CHAIN_LABEL_CODE_SUFFIX``) и не длиннее ``CHAIN_LABEL_MAX_CHARS`` (текст озвучки
    целиком - не имя). Нет такого - ``""``: шаг назовёт слово тула или класса. Шаг озвучки
    (``knowledge.CHAIN_QUOTED_TOOLS``) - цитата своих слов (:func:`quoted`)."""
    if call.tool in kn.CHAIN_QUOTED_TOOLS:
        return quoted(call)
    props = get_tool(call.tool).parameters.get("properties", {})
    for name, value in call.args.items():
        text = value.strip() if isinstance(value, str) else ""
        if text and _wordy(name, props.get(name, {})) and len(text) <= kn.CHAIN_LABEL_MAX_CHARS:
            return text
    return ""


def quoted(call: "ToolCall") -> str:
    """Цитата слов шага озвучки: «Купите слона!»; длиннее ``CHAIN_LABEL_MAX_CHARS`` - начало целыми словами и «…»;
    слов нет - ``""``."""
    text = " ".join(str(call.args.get("text") or "").split())
    if len(text) > kn.CHAIN_LABEL_MAX_CHARS:
        head = text[:kn.CHAIN_LABEL_MAX_CHARS]
        text = (head.rsplit(" ", 1)[0] if " " in head else head).rstrip(" ,.;:!?—-") + "…"
    return f"«{text}»" if text else ""


def turns_in_place(call: "ToolCall") -> bool:
    """Шаг поворачивает робота на месте: разворот к людям рядом (``knowledge.FACE_GROUP_TOOL``) или ``move_direction``
    налево/направо (``knowledge.TURN_DIRECTIONS``); вперёд и назад - езда."""
    if call.tool == kn.FACE_GROUP_TOOL:
        return True
    return call.tool == kn.MOVE_DIRECTION_TOOL and call.args.get("direction") in kn.TURN_DIRECTIONS


def _named(steps: Sequence[Step], chain_steps: Sequence[Step]) -> List[Step]:
    """Шаги ``steps``, что фраза вереницы называет: в веренице с поездками поворот на месте (:func:`turns_in_place`) -
    часть приезда («на точке развернись к гостям», правило ``tour``), а не свой шаг: «Еду: столовая, аудитория 101,
    холл.», а не «… Делаю: поездка.» (стенд 19.12.2026 06:02Z). Без поездок поворот - сам шаг, его называют
    (поворот и сам шаг вереницы с поручением, ``knowledge.CHAIN_TRIP_TOOLS``, - поездкой здесь он не считается)."""
    if not any(step.call.tool in kn.CHAIN_TRIP_TOOLS and not turns_in_place(step.call) for step in chain_steps):
        return list(steps)
    return [step for step in steps if not turns_in_place(step.call)]


def describe(chain: Chain) -> List[str]:
    """Шаги вереницы для строки лога: тул, имя шага (:func:`step_label`) и начало слов на остановке - поручения по
    приезде (``+пометка«…»``) или реплики (``+реплика«…»``), до ``knowledge.CHAIN_LOG_WORDS_CHARS`` знаков."""
    rows = []
    for step in chain.steps:
        label = step_label(step.call)
        row = f"{step.call.tool}({label})" if label else step.call.tool
        if step.call.then:
            row += f"+пометка«{step.call.then[:kn.CHAIN_LOG_WORDS_CHARS]}»"
        elif step.call.say:
            row += f"+реплика«{step.call.say[:kn.CHAIN_LOG_WORDS_CHARS]}»"
        rows.append(row)
    return rows


def _wordy(name: str, prop: Mapping[str, Any]) -> bool:
    """Аргумент несёт слова, а не код: не перечень схемы и не ``id``/``*_id`` (``CHAIN_LABEL_CODE_SUFFIX``)."""
    return ("enum" not in prop and name not in kn.CHAIN_LABEL_CODE_ARGS
            and not f"_{name}".endswith(kn.CHAIN_LABEL_CODE_SUFFIX))


def expected_s(cls: str, call: "ToolCall") -> float:
    """Ожидаемая длительность шага: замер ``CHAIN_EXPECTED_S``, до замера - срок класса (верхняя граница). Поездка
    (``LATE_SPOKEN_TOOLS``) - весь срок, что шаг её ждёт (``TRIP_WAIT_S``, rob_box_project#5632): со сроком класса
    вереница с дорогой дольше двух минут закрывалась «Не успел за отведённое время.» и бросала остаток. У класса без
    срока (озвучка: срок задаёт длина речи) - текст вызова на скорость речи ``SPEECH_CHARS_PER_S_GUESS``."""
    if call.tool in kn.LATE_SPOKEN_TOOLS:
        return float(kn.TRIP_WAIT_S)
    if cls in kn.CHAIN_EXPECTED_S:
        return kn.CHAIN_EXPECTED_S[cls]
    timeout = kn.ACTION_CLASSES[cls].timeout_s
    if timeout is not None:
        return float(timeout)
    chars = sum(len(v) for v in call.args.values() if isinstance(v, str))
    return chars / kn.SPEECH_CHARS_PER_S_GUESS


def task_of(trips: int) -> str:
    """Тип задачи по числу поездок: в лимите поручения - поручение, больше - маршрут (ADR-0165 §5)."""
    errand = kn.CHAIN_TASKS[kn.CHAIN_ERRAND]
    return kn.CHAIN_ERRAND if errand.trips_max is None or trips <= errand.trips_max else kn.CHAIN_ROUTE


def _known(actions: Sequence["ToolCall"]) -> Tuple["ToolCall", ...]:
    """Вызовы тулов из таблицы классов; тул вне неё судит валидатор своим нарушением (``unknown_tool``)."""
    return tuple(call for call in actions if call.tool in kn.TOOL_CLASSES)


def chain_of(actions: Sequence["ToolCall"]) -> Chain:
    """Шаги команды: действия классов-шагов (``ChainClass.step``) в порядке модели; ``query``, знакомство и
    выступление шагами не бывают."""
    steps = []
    for call in _known(actions):
        cls = kn.call_class(call.tool, call.args)
        if kn.CHAIN_CLASSES[cls].step:
            steps.append(Step(call, cls, expected_s(cls, call)))
    return Chain(tuple(steps), task_of(_trips(steps)))


def task_limits(task: str) -> "kn.ChainTask":
    """Лимиты типа задачи (:data:`knowledge.CHAIN_TASKS`): шаги, поездки, срок. Одно место для валидатора и раннера."""
    return kn.CHAIN_TASKS[task]


def term_s(chain: Chain) -> Optional[float]:
    """Срок вереницы, с: число типа задачи, иначе сумма сроков классов шагов (ADR-0165 §5). ``None`` - срока нет
    (пустая вереница: оценивать нечего)."""
    named = task_limits(chain.task).term_s
    if named is not None:
        return float(named)
    if not chain.steps:
        return None
    return chain.estimate_s


def over_limit(chain: Chain) -> bool:
    """Вереница за лимитом своего типа - не начинается (код говорит ``CHAIN_TOO_LONG_PHRASE``, ADR-0165 §5)."""
    task = task_limits(chain.task)
    named = task.term_s
    return (
        len(chain.steps) > task.steps_max
        or (task.trips_max is not None and chain.trips > task.trips_max)
        or (named is not None and chain.estimate_s > named)
    )


def past_term(chain: Chain, elapsed_s: float) -> bool:
    """Срок вереницы вышел (:func:`term_s`): новый шаг не начинается, идущий доживает (ADR-0165 §5, §7). Часы
    снаружи - модуль их не читает."""
    limit = term_s(chain)
    return limit is not None and float(elapsed_s) > limit


def stop_cuts(kind: Optional[str]) -> bool:
    """Вид Tier-1 гасит вереницу (``CHAIN_STOP_KINDS``: «стой», «хватит»). «Замолчи» и «хватит говорить» - нет
    (решение Шифу В4). Решение кода, не текста промпта."""
    return kind in kn.CHAIN_STOP_KINDS


def _stays_short(known: Sequence["ToolCall"]) -> bool:
    """В команде ``query`` (данные идут модели - query-цикл хода до плана, §4.1) или тул с вопросом подтверждения
    (``TOOL_QUESTIONS``: удаление трека, склейка лиц, публикация в топик - вопрос ждёт ответа человека в ходе, а не
    посреди вереницы)."""
    asking = {tool for tool, _ in kn.TOOL_QUESTIONS}
    return any(kn.call_class(call.tool, call.args) == "query" or call.tool in asking for call in known)


def _crowded(steps: Sequence[Step]) -> bool:
    """Два шага класса «один на вереницу» (``ChainClass.single``: два стопа музыки одной командой) - одно действие
    владельца, а не вереница: команда идёт, как раньше."""
    counts: Dict[str, int] = {}
    for step in steps:
        counts[step.cls] = counts.get(step.cls, 0) + 1
    return any(n > 1 and kn.CHAIN_CLASSES[cls].single for cls, n in counts.items())


def speaks_at_stops(chain: Chain) -> bool:
    """У шага вереницы есть дело на остановке: реплика (``ToolCall.say``, rob_box_project#5756) или поручение по
    приезде (``ToolCall.then``, шаг 2). Сказать слова и исполнить поручение может только шаг вереницы - после своего
    исхода. Такая команда идёт вереницей и из одного шага: «едь на базу и когда приедешь, скажи бугагашеньки» -
    поездка и слова по приезде, а не поездка с обещанием «Еду к точке …» и потерянными словами."""
    return any(step.call.say or step.call.then for step in chain.steps)


def _worth_steps(chain: Chain) -> bool:
    """Шаги стоит вести по одному с фразой плана: их не меньше ``CHAIN_MIN_STEPS`` и оценка дольше
    ``CHAIN_PLAN_AFTER_S`` - или у шага есть реплика остановки (:func:`speaks_at_stops`)."""
    return (len(chain.steps) >= kn.CHAIN_MIN_STEPS and chain.long) or speaks_at_stops(chain)


def runs_as_chain(actions: Sequence["ToolCall"]) -> bool:
    """Команда идёт вереницей (ADR-0165 §4): шагов без тихих (``QUIET_WITH_SPEECH_TOOLS``: «Привет, Саша!» +
    ``memory_save`` - ответ, а не план) не меньше ``CHAIN_MIN_STEPS``, оценка дольше ``CHAIN_PLAN_AFTER_S``, и среди них
    поездка или их больше ``CHAIN_SHORT_STEPS_MAX``. Иначе - короткая команда, как раньше: один шаг (решение
    координатора 09.11) и до трёх быстрых действий без поездки (таблица §4) исполняются разом, итог - фраза исхода.
    Реплика остановки у шага (:func:`speaks_at_stops`) делает вереницей и один шаг: сказать её больше некому."""
    known = _known(actions)
    if _stays_short(known):
        return False
    chain = chain_of(known)
    if _crowded(chain.steps):
        return False
    if speaks_at_stops(chain):
        return True
    loud = [step for step in chain.steps if step.call.tool not in kn.QUIET_WITH_SPEECH_TOOLS]
    if len(loud) < kn.CHAIN_MIN_STEPS or not chain.long:
        return False
    return chain.trips > 0 or len(loud) > kn.CHAIN_SHORT_STEPS_MAX


def step_status(status: str, reason: Optional[str], data: Mapping[str, Any]) -> str:
    """Исход шага для итога: ``cancelled{stale_epoch}`` с исходом владельца до подмены (``STALE_OUTCOME_KEY``) -
    этот исход. Непрерываемый шаг дожил до конца после стопа: точка удалена - «удалил» (ADR-0165 §6)."""
    if status == "cancelled" and reason == "stale_epoch":
        return str(data.get(kn.STALE_OUTCOME_KEY) or status)
    return status


def mixed(cmd: "Command") -> Tuple[str, ...]:
    """Классы команды, которым рядом с длинной вереницей нельзя (``ChainClass.alongside``: знакомство, выступление).
    Вереница короткая или из одного шага (``CHAIN_MIN_STEPS``) - ``()``: команда идёт как сейчас (ADR-0165 §4.1,
    нарушение ``chain_mixed``). Один шаг по оценке сроком класса бывает «долгим» (звук - 10 с), а «звук и шутка»
    (``play_sound`` + ``perform``) - законная команда живого прогона."""
    classes = [kn.call_class(call.tool, call.args) for call in _known(cmd.actions)]
    if cmd.perform is not None:
        classes.append("action.perform")
    banned = tuple(dict.fromkeys(cls for cls in classes if not kn.CHAIN_CLASSES[cls].alongside))
    if not banned or not _worth_steps(chain_of(cmd.actions)):
        return ()
    return banned


def plan_claims(speech: Optional[str]) -> Tuple[str, ...]:
    """Что речь плана утверждает сделанным (``words.done_claims``). До первого шага сделанного нет: любое утверждение -
    неправда, даже если тул в команде есть (ADR-0165 §3, §9.1)."""
    return done_claims(speech or "")


def _item(step: Step) -> str:
    noun = kn.CHAIN_TURN_NOUN if turns_in_place(step.call) else kn.CHAIN_CLASS_NOUNS[step.cls]
    return step_label(step.call) or kn.CHAIN_TOOL_NOUNS.get(step.call.tool) or noun


def _grouped(steps: Sequence[Step], key: str) -> List[str]:
    """Фразы шагов по глаголам (``CHAIN_VERBS``) в порядке первого появления: «Удаляю: хил-один, хил-два.»."""
    groups: Dict[str, List[str]] = {}
    for step in steps:
        verb = kn.CHAIN_VERBS.get(step.call.tool, kn.CHAIN_VERB_DEFAULT)
        groups.setdefault(getattr(verb, key), []).append(_item(step))
    return [phrases.text(phrase, items=", ".join(dict.fromkeys(items))) for phrase, items in groups.items()]


def code_plan(chain: Chain) -> str:
    """Фраза плана кода из действий - запасная при плане модели (ADR-0165 §3): о будущем, без слов о сделанном.
    Поворот на месте у поездки фраза не называет (:func:`_named`)."""
    return " ".join(_grouped(_named(chain.steps, chain.steps), "plan"))


def plan(chain: Chain, speech: Optional[str]) -> Tuple[str, str]:
    """Кто говорит план и что: ``("model", речь)`` - речь команды, если план модели (``CHAIN_PLAN_BY``), она не пуста и
    ничего не утверждает сделанным (:func:`plan_claims`); иначе ``("code", фраза кода)``."""
    text = (speech or "").strip()
    if kn.CHAIN_PLAN_BY == "model" and text and not plan_claims(text):
        return "model", text
    return "code", code_plan(chain)


def _head(outcomes: Sequence[StepOutcome], stopped: bool, timed_out: bool) -> Optional[str]:
    if stopped:
        return kn.CHAIN_STOPPED_PHRASE
    if timed_out:
        return kn.CHAIN_TIMEOUT_PHRASE
    return kn.CHAIN_DONE_PHRASE if all(o.status in (_DONE, _PENDING) for o in outcomes) else None


def _skipped_phrase(outcomes: Sequence[StepOutcome], stopped: bool) -> str:
    """Остаток после несостоявшейся поездки - «Дальше не еду», иначе (стоп, срок) - «Не стал». Стоп погасил и поездку,
    и остаток - «Не стал»: остаток отменил человек, а не провал поездки (ADR-0165 §12 HIL п. 3)."""
    if stopped:
        return kn.CHAIN_SKIPPED_PHRASE
    motion_failed = any(
        o.status not in (_DONE, _PENDING, kn.CHAIN_STEP_SKIPPED) and kn.CHAIN_CLASSES[o.step.cls].stops_rest
        for o in outcomes
    )
    return kn.CHAIN_MOTION_FAILED_PHRASE if motion_failed else kn.CHAIN_SKIPPED_PHRASE


def _reason(outcome: StepOutcome) -> str:
    """Фраза владельца о причине без начала, которое уже сказала фраза «не сделал» шага: «Не доехал: навигация
    прервалась.» после «Не доехал: спальня.» - «Навигация прервалась.»."""
    verb = kn.CHAIN_VERBS.get(outcome.step.call.tool, kn.CHAIN_VERB_DEFAULT)
    head = phrases.text(verb.missed, items="\x00").split("\x00")[0].strip()
    note = outcome.note.strip()
    if head and note.startswith(head) and note[len(head) :].strip():
        rest = note[len(head) :].strip()
        return rest[0].upper() + rest[1:]
    return note


def _told(outcomes: Sequence[StepOutcome], stopped: bool) -> List[str]:
    """Что итог говорит о шагах: сделанные (кроме сказавших свою реплику остановки, ``StepOutcome.said``), не
    сделанные и причины их владельцев (кроме шага, что шёл при стопе: ``StepOutcome.cut``), не начатые. Сделанный и не
    начатый поворот на месте у поездок - часть приезда (:func:`_named`); не сделанный поворот итог называет."""
    steps = [o.step for o in outcomes]
    done = _named([o.step for o in outcomes if o.status == _DONE and not o.said], steps)
    skipped = _named([o.step for o in outcomes if o.status == kn.CHAIN_STEP_SKIPPED], steps)
    missed = [o for o in outcomes if o.status not in (_DONE, _PENDING, kn.CHAIN_STEP_SKIPPED)]
    told = _grouped(done, "did")
    told += _grouped([o.step for o in missed], "missed")
    told += list(dict.fromkeys(_reason(o) for o in missed if o.note and not o.cut))
    if skipped:
        items = ", ".join(dict.fromkeys(map(_item, skipped)))
        told.append(phrases.text(_skipped_phrase(outcomes, stopped), items=items))
    return told


def summary(outcomes: Sequence[StepOutcome], stopped: bool = False, timed_out: bool = False) -> str:
    """Итог вереницы кодом по исходам шагов (ADR-0165 §7, ADR-0148): начало по исходу и слова о шагах
    (:func:`_told`). Одна реплика. Всё сделано, и каждый сделанный шаг сказал свою реплику остановки - перечислять
    нечего, итога нет (``""``): «Готово. Доехал: …» после слов робота на последней точке - шум
    (rob_box_project#5756). То же, когда всё сделано и последним словом вереницы были слова робота на последней
    остановке (шаг 2: доклад «Фёдора Ивановича на кафедре нет.»): «Готово. Доехал: кафедра.» следом - про остановку,
    где робот промолчал сам, потому что говорить было некому."""
    head = _head(outcomes, stopped, timed_out)
    told = _told(outcomes, stopped)
    if head == kn.CHAIN_DONE_PHRASE and outcomes and outcomes[-1].said:
        return ""
    if not told and head == kn.CHAIN_DONE_PHRASE and any(o.said for o in outcomes):
        return ""
    return " ".join(([phrases.text(head)] if head else []) + told)


__all__ = [
    "Chain",
    "Step",
    "StepOutcome",
    "chain_of",
    "code_plan",
    "describe",
    "expected_s",
    "mixed",
    "over_limit",
    "past_term",
    "plan",
    "plan_claims",
    "quoted",
    "runs_as_chain",
    "speaks_at_stops",
    "step_label",
    "step_status",
    "stop_cuts",
    "summary",
    "task_limits",
    "task_of",
    "term_s",
    "turns_in_place",
]
