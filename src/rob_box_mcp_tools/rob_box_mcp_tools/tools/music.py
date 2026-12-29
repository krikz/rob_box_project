#!/usr/bin/env python3
"""
music.py - музыкальные тулы вокруг движка v2 (ADR-0149)

Модуль предоставляет:
- StopMusicTool: выключить всю музыку (сет, деку движка v2, mp3 из библиотеки)
- GetMusicStateTool: что сейчас играет — по владельцу плеера v2 (#3613)
- SetMusicVolumeTool: громкость музыки (мастер-фейдер scsynth)
- LookupMelodyTool / SearchMelodyTool: поиск мелодий в RTTTL-архиве

Звук играет только движок v2 (``engine/``); Renardo и scsynth поднимает ``engine.renardo_runtime.RenardoRuntime``.
"""

from typing import Any, Dict, List, Optional, Tuple

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from rob_box_dialog.knowledge import ORDER_CANCELLED_FIELD, VOICE_STEP_AT_LIMIT
from rob_box_music.works import key_slot

from ..engine import master_gain as mg
from ..engine.renardo_adapter import ENGINE_BOOTING_TEXT
from ..engine.search import find, find_rare
from ..core.rtttl_library import RtttlLibrary, display_title, match_info


def _search_alternatives(
    library: Optional["RtttlLibrary"],
    query: Optional[str],
    chosen_title: Optional[str],
    limit: int = 4,
) -> List[Dict[str, Optional[str]]]:
    """До ``limit`` соседних результатов ``search(query)``, кроме выбранной записи."""
    if not query or library is None:
        return []
    alternatives: List[Dict[str, Optional[str]]] = []
    try:
        hits = library.search(query, limit=max(limit * 2, 6))
        for hit in hits:
            title = hit.get("title") or hit.get("name")
            if title == chosen_title:
                continue
            alternatives.append({"name": hit.get("name"), "title": title})
            if len(alternatives) >= limit:
                break
    except Exception:  # noqa: BLE001 — альтернативы необязательны, не мокнутый
        # search() в тестах (RtttlLibrary заменён на Mock() без .search)
        # не должен ронять весь вызов — альтернативы просто пустые.
        return []
    return alternatives


# ---------------------------------------------------------------------------
# issue #2964 — прозрачность вместо молчаливой подмены песни
# ---------------------------------------------------------------------------
# ``RtttlLibrary.get()`` (см. её докстринг) сознательно всегда возвращает
# лучшего ПО ТЕКСТУ кандидата — даже при слабом совпадении (issue #2896).
# Раньше единственной защитой было предупреждение в message: «сверь title
# с тем, что просил юзер». Живой прогон 24.09 показал, что LLM (minimax)
# это предупреждение игнорирует и играет что дали.
#
# Товарищ Шифу (правка к #2964): жёсткий порог/гейт по этому поводу НЕ
# нужен — история отката #2882→#2896 показала, что единая эвристика
# отказа под одно слабое совпадение («stranger things» → None) ломает
# сильные («super mario»). Вместо гейта — ``core.rtttl_library.match_info``/
# ``display_title`` (IDF-вес по корпусу, БЕЗ хардкод-списка стоп-слов) дают
# тулу и промпту скилла composer честную структурированную сверку; решение
# «это та же песня или нет» остаётся у модели по общему правилу в промпте.


def _resolve_melody_with_candidate(
    library: Optional["RtttlLibrary"],
    name: str,
    variants: Optional[List[str]],
) -> Tuple[Optional[str], Optional[Dict[str, Any]]]:
    """Пройти ``name`` → ``variants`` по порядку, вернуть первое найденное.

    Тот же порядок кандидатов, что и раньше (``name`` первым, затем
    ``variants``) — это НЕ вердикт «эта ли песня», просто первая запись,
    которую ``library.get()`` вообще нашла хоть как-то (issue #2896: он
    всегда возвращает лучшего по тексту кандидата). Возвращает
    ``(candidate, rec)`` — ``candidate`` нужен вызывающей стороне, чтобы
    строить ``alternatives``/``match_info`` против ТОГО ЖЕ запроса, что
    реально нашёл запись. ``(None, None)``, если ничего не нашлось вовсе.
    """
    if library is None:
        return None, None
    # #3399: слова запроса целиком нашлись в записи после разбора (падежи, транслит, служебные слова) —
    # «терминатора» → ``terminat``; запрос, который ``get`` и так покрывает, даёт ту же запись.
    hit = find(library, name)
    if hit.found and hit.confidence >= 1.0:
        return hit.query, hit.record
    rare = find_rare(library, name)  # #3599: «полёт валькирий» - редкое слово названия, остальное архиву неизвестно
    if rare.found:
        return rare.query, rare.record
    for candidate in [name] + [v for v in (variants or []) if v]:
        rec = library.get(candidate)
        if rec is not None:
            return candidate, rec
    return None, None


def _mismatch_note(match: Optional[Dict[str, Any]], requested: str) -> str:
    """Текст-предупреждение, если запрос покрыт записью не полностью.

    Не вердикт (см. модульный докстринг выше про issue #2964) — явно
    называет, какие значимые слова запроса не нашлись в найденной записи,
    чтобы модель сама решила, объявлять ли найденное под именем из
    запроса (общее правило — в промпте скилла composer, не здесь).
    """
    if not match or not match.get("unmatched"):
        return ""
    unmatched = ", ".join(match["unmatched"])
    return (
        f" ⚠️ Из запроса «{requested}» не нашлись слова: {unmatched} — "
        "возможно, это другая песня. Не объявляй найденное под именем из "
        "запроса, если по смыслу это не она."
    )


# ---------------------------------------------------------------------------
# Стоп, состояние и громкость — от владельца плеера v2 (#3614, #3613)
# ---------------------------------------------------------------------------


def stop_text(was_playing: bool, cancelled: bool = False) -> str:
    """Фраза о стопе по результату (ADR-0148): код знает, звучало ли что-то на деке и готовился ли заказ."""
    if was_playing:
        return "Музыка остановлена."
    return CANCELLED_TEXT if cancelled else "Музыка и так не играла — на всякий случай всё остановил."


#: Стоп застал тишину, но хор или битбокс ещё готовились и зазвучали бы сами (#5542).
CANCELLED_TEXT = "Заказ отменён: то, что готовилось, не зазвучит."


#: Стоп по ``track_id``, а на деке уже другая музыка (трек человека): тул её не трогает и говорит об этом.
STOP_OTHER_TRACK_TEXT = "Этот трек уже не играет — другую музыку не трогал."


class StopMusicTool(MCPTool):
    """Выключить всю музыку: сет и деку движка v2 (через их владельцев) и mp3 из библиотеки в ``sound_node``."""

    #: PlayerOwner в процессе mcp_server: was_playing до стопа
    event_source = "inproc:player_owner"

    @property
    def name(self) -> str:
        return "stop_music"

    @property
    def description(self) -> str:
        return (
            "Выключить всю музыку: диджей-сет, трек или пьесу движка и mp3 из библиотеки. Отменяет и песню, которая "
            "ещё готовится (music_state preparing). Повторный вызов в тишине безопасен. Что сказать, вернёт тул."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [MCPToolParameter(name="boundary", type="string", required=False, enum=["now", "bar"],
                                 description="now — сразу (по умолчанию); bar — бит выступления на ближайшем такте"),
                MCPToolParameter(name="track_id", type="string", required=False,
                                 description="только для кода выступления: снять именно этот трек (его бит); играет "
                                             "другая музыка — не трогать. Не указывай: «выключи музыку» гасит всё")]

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    @property
    def destructive(self) -> bool:
        return False

    def execute(self, boundary: str = "now", track_id: str = "") -> MCPToolResult:
        """Сет закрывает ``DjSetTool``, деку — ``PlayerOwner`` (``MCPServer._stop_deck``); трек кэша тоже на деке (ADR-0158 PR-2).
        ``boundary=bar`` при звучащем бите выступления — outro на ближайшем такте (``BackingDeck``, ADR-0150 PR-7c).
        ``track_id`` — снять только его (бит выступления, хвост ревью PR #4111): :meth:`_stop_track`."""
        if track_id:
            return self._stop_track(track_id, boundary)
        deck = getattr(self.node, "_backing_deck", None)
        if boundary == "bar" and deck is not None and deck.playing:
            outro = deck.outro()
            self.log_info(f"[stop_music] outro бита выступления: {outro}")
            return MCPToolResult(success=True, data={"was_playing": True, **outro}, message=stop_text(True))
        owner = getattr(self.node, "_player_owner", None)
        dj_set = getattr(self.node, "_dj_set_tool", None)
        was_playing = bool(owner is not None and owner.is_playing()) or bool(getattr(dj_set, "running", False))
        cancelled = owner is not None and owner.coming.drop()  # хор, который готовится, сам уже не запоёт (#5542)
        stop_deck = getattr(self.node, "_stop_deck", None)
        if callable(stop_deck):
            stop_deck("user_stop")
        if owner is not None and not was_playing:
            owner.stop("user_stop")  # явный стоп в «тишине»: снять деку и погасить группу всё равно
        self.log_info(f"[stop_music] was_playing={was_playing}")
        if cancelled:
            self.log_info("[stop_music] заказ, который ещё готовился, отменён")
        data = {"was_playing": was_playing, **({ORDER_CANCELLED_FIELD: True} if cancelled else {})}
        return MCPToolResult(success=True, data=data, message=stop_text(was_playing, cancelled))

    def _stop_track(self, track_id: str, boundary: str) -> MCPToolResult:
        """Снять ОДИН трек, а не всю музыку: код выступления снимает свой бит по id (ADR-0148). На деке этого id нет
        (трек уже кончился, или человек поставил другой) — ничего не трогаем: чужую музыку выступление не гасит."""
        deck = getattr(self.node, "_backing_deck", None)
        if boundary == "bar" and deck is not None and deck.playing and deck.track_id == track_id:
            outro = deck.outro()
            self.log_info(f"[stop_music] outro бита выступления: {outro}")
            return MCPToolResult(success=True, data={"was_playing": True, **outro}, message=stop_text(True))
        owner = getattr(self.node, "_player_owner", None)
        state = owner.now_playing() if owner is not None else {}
        if track_id not in (state.get("track_id"), state.get("pending")):
            self.log_info(f"[stop_music] track_id={track_id} на деке нет — другую музыку не трогаю")
            return MCPToolResult(success=True, data={"was_playing": False, "stopped": False, "track_id": track_id},
                                 message=STOP_OTHER_TRACK_TEXT)
        owner.stop("user_stop")
        self.log_info(f"[stop_music] снят track_id={track_id}")
        return MCPToolResult(success=True, data={"was_playing": True, "stopped": True, "track_id": track_id},
                             message=stop_text(True))


def _engine_note(runtime: Any, owner: Any) -> Tuple[str, Dict[str, Any]]:
    """Хвост фразы ``get_music_state`` о звуковом движке и его данные: движок поднят - пусто; поднимается в фоне после
    запуска сервера тулов (#5636) - это не отказ; иначе - причина, по которой его нет."""
    wired = runtime is not None and owner is not None
    if wired and runtime.available:
        return "", {}
    if wired and getattr(runtime, "booting", False):
        return f" {ENGINE_BOOTING_TEXT}", {"engine_booting": True}
    reason = getattr(runtime, "last_error", None) if runtime is not None else "не создан"
    return f" Звуковой движок недоступен: {reason or 'Renardo не поднялся'}.", {"engine_error": reason}


class GetMusicStateTool(MCPTool):
    """Что сейчас играет — по владельцу плеера v2 (сет, трек, пьеса), фразу строит код (#3613, ADR-0148)."""

    def __init__(self, node, runtime: Any = None) -> None:
        super().__init__(node)
        self._runtime = runtime

    @property
    def name(self) -> str:
        return "get_music_state"

    @property
    def description(self) -> str:
        return (
            "Что сейчас играет: диджей-сет (трек N из M, мелодия), трек или пьеса (название, источник, "
            "темп, инструмент, сколько играет и сколько осталось) или «ничего». Отвечай фразой из message."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return []

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    @property
    def read_only(self) -> bool:
        return True

    @property
    def destructive(self) -> bool:
        return False

    def execute(self) -> MCPToolResult:
        """Сет идёт — его статус (``DjSetTool.status``); иначе дека (``PlayerOwner.now_playing``)."""
        from rob_box_dialog_host.media_phrases import NOTHING_PLAYING_TEXT, now_playing_track_text

        owner = getattr(self.node, "_player_owner", None)
        dj_set = getattr(self.node, "_dj_set_tool", None)
        deck = owner.now_playing() if owner is not None else {"playing": False}
        status = dj_set.status() if dj_set is not None else None
        data: Dict[str, Any] = {"deck": deck}
        if isinstance(status, dict):
            data["dj_set"] = status
        if isinstance(status, dict) and status.get("active"):
            message = status["message"]
        elif deck.get("playing") or deck.get("pending"):
            message = now_playing_track_text(deck)
            if isinstance(status, dict) and status.get("waiting"):  # заказ посреди сета: сет вернётся (#6949)
                message += f" {status['message']}"
        else:
            message = NOTHING_PLAYING_TEXT
        coming = owner.coming.title if owner is not None else ""
        if coming:
            data["preparing"] = coming
            message += f" Готовлю «{coming}» — скоро зазвучит."
        note, engine = _engine_note(self._runtime, owner)
        message += note
        data.update(engine)
        data["playing"] = bool(deck.get("playing")) or bool(isinstance(status, dict) and status.get("active"))
        return MCPToolResult(success=True, data=data, message=message)


# ---------------------------------------------------------------------------
# Громкость музыки: фраза и результат строит код из исхода scsynth (#3790, ADR-0148)
# ---------------------------------------------------------------------------

#: Почему не вышло (``GainOutcome.reason``) - хвост фразы «не получилось»; без выдуманного процента.
VOLUME_FAIL_WHY: Dict[str, str] = {
    mg.NO_MASTER_NODE: "в звуковом сервере нет мастер-фейдера",
    mg.OSC_ERROR: "звуковой сервер не отвечает",
    mg.TIMEOUT: "звуковой сервер не подтвердил новый уровень",
    mg.MISMATCH: "сервер держит другой уровень",
    mg.SERVER_FAIL: "сервер отказал",
}


#: Уровни фейдера ближе этого - тот же уровень: ручка на пределе или уже так стоит.
SAME_GAIN = 1e-3


def volume_fail_text(outcome: "mg.GainOutcome") -> str:
    """Честная фраза отказа: «Не получилось поменять громкость музыки (причина).» - ни старого, ни нового процента."""
    why = VOLUME_FAIL_WHY.get(outcome.reason, outcome.reason or outcome.status)
    return f"Не получилось поменять громкость музыки ({why})."


def volume_ok_text(before: float, after: float, max_gain: float) -> str:
    """Фраза подтверждённого уровня: «X% → Y%» или «не изменилась» (предел фейдера / уже такая)."""
    pct = round(after / max_gain * 100)
    if abs(after - before) < SAME_GAIN:
        edge = "максимальная" if after >= max_gain else "уже такая"
        return f"Громкость музыки не изменилась ({edge}, {pct}%)"
    return f"Громкость музыки: {round(before / max_gain * 100)}% → {pct}%"


def volume_result(outcome: "mg.GainOutcome", before: float, max_gain: float) -> MCPToolResult:
    """Результат тула из исхода: ``success`` - только ``applied`` (сервер вернул заказанный уровень)."""
    base: Dict[str, Any] = {"outcome": outcome.status, "old_gain": round(before, 3)}
    if not outcome.applied:
        text = volume_fail_text(outcome)
        data = {**base, "applied": False, "reason": outcome.reason, "detail": outcome.detail}
        return MCPToolResult(success=False, data=data, error=text, message=text)
    after = float(outcome.confirmed)  # type: ignore[arg-type]
    data = {**base, "applied": True, "new_gain": round(after, 3), "percent": round(after / max_gain * 100)}
    if abs(after - before) < SAME_GAIN:  # диалогу: «Громче музыку уже не сделать», а не «Сделал музыку громче»
        data["reason"] = VOICE_STEP_AT_LIMIT
    return MCPToolResult(success=True, data=data, message=volume_ok_text(before, after, max_gain))


class SetMusicVolumeTool(MCPTool):
    """Issue #3125 — громкость МУЗЫКИ (мастер-фейдер scsynth), не голоса.

    Живой сет 28.09.2026: «играй громче» во время DJ-сета — у LLM был только
    ``set_volume``, а он крутит ``/tts_node volume_db``, то есть ГОЛОС. Уровень
    музыки задавал лишь ROS-параметр ``music_master_gain`` при старте, до LLM
    он не доходил, и модель честно выполнить просьбу не могла — фантазировала
    «подкручиваю трек на максимум» при неизменном уровне.

    Тул двигает тот же фейдер, что и параметр: ``RenardoRuntime.set_master_gain``
    → ``/n_set 999 gain <v>`` (синт ``masterlimiter``, сглаживание ``Lag.kr``,
    без щелчка). Шаг ``louder``/``quieter`` — ±3 dB (×√2 по амплитуде), как у
    ``set_volume`` для голоса. ``normal`` — значение ``music_master_gain``, с
    которым стартовал сервер. Уровень клэмпится в [0, 1]: выше 1.0 фейдер
    не поднимается (``set_master_gain``).

    Issue #3154: фейдер стоит ПОСЛЕ радио-динамики ``masterfilter`` (лимитер
    держит пик −1 dBFS до фейдера), поэтому шаг ±3 dB — ровно ±3 dB на
    выходе, а не упор в лимитер; на ``max`` (1.0) пик выхода −1 dBFS.
    """

    #: ±3 dB по амплитуде.
    STEP_FACTOR: float = 10 ** (3.0 / 20.0)
    #: Нижний предел ШАГОВОГО «тише»: шаги не должны молча заглушить музыку
    #: в ноль (для тишины есть ``stop_music``); явный ``level=0`` разрешён.
    MIN_STEP_GAIN: float = 0.05
    MAX_GAIN: float = 1.0
    #: Исход - ответ scsynth (``/s_get``) владельцу фейдера ``RenardoRuntime`` в процессе mcp_server; результат вызова -
    #: подтверждённый уровень или отказ (``engine.master_gain``), а не «отправлено» (ADR-0150 §5.2).
    event_source = "inproc:renardo_runtime"

    def __init__(self, node, runtime: Any) -> None:
        super().__init__(node)
        self._runtime = runtime
        #: Уровень «как было при старте» — значение ROS-параметра
        #: ``music_master_gain``, с которым поднят звуковой сервер.
        self._normal_gain: float = float(runtime.master_gain)

    @property
    def name(self) -> str:
        return "set_music_volume"

    @property
    def description(self) -> str:
        return (
            "Громкость МУЗЫКИ (трек/DJ-сет: request_music, dj_set), "
            "а НЕ голоса робота. Юзер просит "
            "«громче/тише/погромче/потише» и сейчас играет музыка, или прямо "
            "говорит «музыку/трек/бит громче» — вызывай ЭТОТ тул, а не "
            "set_volume (set_volume меняет только голос). Музыку не "
            "перезапускает: играющий трек продолжает играть, меняется только "
            "уровень. action: louder/quieter — шаг ±3 dB, max — максимум, "
            "normal — стартовый уровень, set — абсолютный уровень level "
            "0..100 (% от максимума). Трек из библиотеки генераций "
            "(music_library play) играет на той же деке — регулируется тоже."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="action",
                type="string",
                description=(
                    "louder — громче на шаг, quieter — тише на шаг, max — на "
                    "максимум, normal — стартовый уровень, set — выставить level"
                ),
                required=True,
                enum=["louder", "quieter", "max", "normal", "set"],
            ),
            MCPToolParameter(
                name="level",
                type="integer",
                description=(
                    "Только для action=set: уровень музыки в процентах от "
                    "максимума, 0..100 (значения вне диапазона обрезаются)."
                ),
                required=False,
            ),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    @property
    def destructive(self) -> bool:
        return False

    def _target_gain(self, action: str, level: Optional[float], current: float):
        """Целевой уровень для ``action`` или ``(None, error)``."""
        if action == "louder":
            return min(self.MAX_GAIN, current * self.STEP_FACTOR), None
        if action == "quieter":
            return max(self.MIN_STEP_GAIN, current / self.STEP_FACTOR), None
        if action == "max":
            return self.MAX_GAIN, None
        if action == "normal":
            return self._normal_gain, None
        if action == "set":
            if level is None:
                return None, "action=set требует level 0..100"
            try:
                pct = float(level)
            except (TypeError, ValueError):
                return None, f"level должен быть числом 0..100, получено {level!r}"
            return max(0.0, min(100.0, pct)) / 100.0 * self.MAX_GAIN, None
        return None, f"Неизвестное действие: {action}"

    def execute(self, action: str, level: Optional[float] = None) -> MCPToolResult:
        """Изменить уровень мастер-фейдера музыки; успех - только по подтверждению scsynth (#3790)."""
        current = float(self._runtime.master_gain)
        target, error = self._target_gain(action, level, current)
        if error is not None:
            return MCPToolResult(success=False, error=error)
        outcome = self._runtime.apply_master_gain(target)
        self.log_info(
            f"[set_music_volume] action={action} level={level} master_gain {current:.2f} → "
            f"{outcome.status}/{outcome.reason or '-'} confirmed={outcome.confirmed}"
        )
        return volume_result(outcome, current, self.MAX_GAIN)


class LookupMelodyTool(MCPTool):
    """Найти известную мелодию по имени и вернуть её ТОЧНЫЕ ноты.

    Ищет в RTTTL-библиотеке (архив ``data/rtttl_melodies.jsonl.gz``,
    10461 готовых мелодий) и возвращает СЫРУЮ RTTTL-строку в
    ``data['rtttl']`` — БЕЗ воспроизведения и БЕЗ конвертации. Ноты
    играет ``request_music`` (движок v2, ADR-0149 §5.1), а не модель.
    Не допускает ошибку #1810 — сыграть гамму и назвать её «кузнечиком».
    """

    def __init__(
        self,
        node,
        rtttl_library: Optional[RtttlLibrary] = None,
    ) -> None:
        super().__init__(node)
        self._rtttl_library = rtttl_library

    @property
    def name(self) -> str:
        return "lookup_melody"

    @property
    def description(self) -> str:
        return (
            "Найти известную мелодию по имени и вернуть её ТОЧНЫЕ ноты сырой "
            "RTTTL-строкой в data['rtttl'], НИЧЕГО не играя: проверить, есть ли "
            "такая мелодия и как она точно называется. Играет мелодию "
            "request_music(intent=melody, text=слова человека) — ноты и "
            "аранжировку решает код. Имя ищи на "
            "АНГЛИЙСКОМ или транслитом («имперский марш» → \"imperial march\"). "
            "Если не нашлось — честно скажи, что не знаешь точных нот."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="name",
                type="string",
                description="Название мелодии (английским или транслитом): "
                "«имперский марш» → \"imperial march\", «кузнечик» → "
                "\"grasshopper\", «happy birthday», «jingle bells»…",
                required=True,
            ),
            MCPToolParameter(
                name="variants",
                type="array",
                description=(
                    "Дополнительные варианты названия (английским/транслитом), "
                    "которые пробовать по порядку, если name не найдётся. "
                    "Например name=\"imperial march\", variants=[\"darth vader\", "
                    "\"star wars theme\"]."
                ),
                required=False,
                items=MCPToolParameter(
                    name="variant",
                    type="string",
                    description="Альтернативное написание/название мелодии.",
                ),
            ),
        ]

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    @property
    def read_only(self) -> bool:
        return True

    @property
    def destructive(self) -> bool:
        return False

    def execute(
        self,
        name: str,
        variants: Optional[List[str]] = None,
    ) -> MCPToolResult:
        """Найти ноты и вернуть сырую RTTTL-строку (без воспроизведения)."""
        # 1. RTTTL-библиотека — приоритет.
        if self._rtttl_library is not None:
            # issue #2964 (правка товарища Шифу — НЕ жёсткий гейт, см.
            # модульный докстринг у _resolve_melody_with_candidate): как и
            # раньше (issue #2896), берётся лучший ПО ТЕКСТУ кандидат —
            # ``get()`` его всё равно всегда находит. Честность — в
            # прозрачности результата: реальное название (``display_title``
            # — с исполнителем, если title сам по себе неинформативен по
            # корпусу, напр. «Theme») и явная сверка значимых слов запроса
            # (``match`` — :func:`match_info`, IDF по корпусу, без
            # хардкод-списка стоп-слов). Решение «это та же песня» —
            # у модели, по общему правилу в промпте скилла composer.
            # ADR-0157 PR-3: тональность («Токкату ре минор») — слот, не слова поиска: «ре минор» находил
            # «Minority», а «токкату» оставалось вне поиска (#3491).
            name, key = key_slot(name)
            candidate, rec = _resolve_melody_with_candidate(
                self._rtttl_library, name, variants
            )
            if rec is not None:
                title = rec.get("title")
                shown_title = display_title(self._rtttl_library, rec)
                alternatives = _search_alternatives(self._rtttl_library, candidate, title)
                match = match_info(self._rtttl_library, rec, candidate or name)
                return MCPToolResult(
                    success=True,
                    data={
                        "name": rec.get("name"),
                        "title": title,
                        "display_title": shown_title,
                        "rtttl": rec.get("rtttl"),
                        "alternatives": alternatives,
                        "match": match,
                        "key": key,
                    },
                    message=(
                        f"Нашёл «{shown_title}». Точные ноты в data['rtttl']. "
                        + _mismatch_note(match, candidate or name)
                    ),
                )
        # Нет архива или нет совпадения — честный отказ (готового кода мелодий нет: ноты решает только архив).
        return MCPToolResult(
            success=False,
            error=(
                f"Мелодия {name!r} не найдена в библиотеке. Скажи юзеру "
                "честно, что не знаешь точных нот, и предложи сыграть "
                "что-то в похожем духе — НЕ выдавай импровизацию за оригинал."
            ),
        )


class SearchMelodyTool(MCPTool):
    """Поиск по RTTTL-библиотеке (10460 готовых мелодий) по имени/жанру/тегу.

    Возвращает кандидатов (метаданные, без нот). Ноты конкретной мелодии
    берутся через lookup_melody. Нужен, когда юзер хочет не одну мелодию, а
    выбор: «найди новогодние», «что есть из игр?».
    """

    def __init__(self, node, library: RtttlLibrary) -> None:
        super().__init__(node)
        self._library = library

    @property
    def name(self) -> str:
        return "search_melody"

    @property
    def description(self) -> str:
        return (
            "Найти мелодии в RTTTL-библиотеке по названию/жанру/тегу "
            "(английским или транслитом: «новогодние» → \"christmas\", "
            "«игры» → \"game\"). Возвращает до limit кандидатов с "
            "названием, артистом и тегами. Поиск идёт по названию, "
            "исполнителю, тегам и имени внутри формата мелодии. "
            "Чтобы СЫГРАТЬ конкретную — вызови lookup_melody(name=...)."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="query",
                type="string",
                description="Строка поиска: имя, артист, жанр или тег.",
                required=True,
            ),
            MCPToolParameter(
                name="limit",
                type="integer",
                description="Сколько кандидатов вернуть (по умолчанию 20).",
                required=False,
            ),
        ]

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    @property
    def destructive(self) -> bool:
        return False

    def execute(self, query: str, limit: int = 20) -> MCPToolResult:
        try:
            limit = max(1, min(50, int(limit or 20)))
        except (TypeError, ValueError):
            limit = 20
        hits = self._library.search(query, limit=limit)
        if not hits:
            return MCPToolResult(
                success=False,
                # 07.10: «танец утят» не нашёлся, хотя «Chicken Dance» в архиве есть, и робот сказал «в нотах
                # нет». Промах — по одной строке, а не отсутствие мелодии: код говорит, что именно проверено.
                error=(
                    f"В RTTTL-архиве (названия английские) по строке {query!r} записей нет — проверена только "
                    "эта строка. Если у мелодии есть оригинальное или английское название, повтори "
                    "search_melody с ним; не говори, что мелодии нет, пока не искал по нему."
                ),
            )
        return MCPToolResult(
            success=True,
            data={"melodies": hits, "total": len(hits)},
            message=f"Найдено {len(hits)} мелодий по запросу {query!r}.",
        )
