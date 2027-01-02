"""VoiceOwner - единственный владелец выбранного голоса TTS (ADR-0150 §8, PR-4 ч.3, #3693).

``VoiceState{requested, applied, provider}`` живёт в ``tts_node``: он один знает, какой голос реально звучит
(фолбек провайдера, голос не из каталога). Тул ``set_voice`` ничего не хранит - он просит
(``/voice/tts/voice_request``) и ждёт ``SpeechEvent voice_changed{requested, applied, provider}``; фраза «Говорю
голосом X» / «Голос X недоступен, остаюсь на Y» строится кодом по этому событию (ADR-0148). Выбор переживает
рестарт: файл ``voice_state_file`` рядом с ``tts_provider_state.json`` (тот же механизм, что у tts_node; другие
файлы ``/data`` не трогаем).

Голоса по агенту (слово владельца 15.12.2026: «я хочу сам менять голос тарсу и личности»): голос личности - голос
робота, живой параметр провайдера, как раньше. У ТАРС (агент ``operator``) свой выбор поверх него: реплики ТАРС без
своего ``voice`` звучат им (:func:`agent_voice`), пока провайдер тот же. Не выбран - ТАРС говорит голосом робота.
"""

from __future__ import annotations

import json
import os
import types
from typing import Any, Callable, Dict, Optional, Tuple

from rob_box_dialog_host.tts_voice_registry import PROVIDER_VOICES, find_voice, resolve_voice

#: Провайдеры, чей голос можно выбрать, — ключи каталога голосов (один источник; Химера с #5492).
PROVIDERS = tuple(PROVIDER_VOICES)
#: Причина ``/voice/tts/provider_state``, с которой владелец объявляет смену голоса робота (:meth:`VoiceOwner._apply`).
VOICE_CHANGED = "voice_changed"
#: Причина ``/voice/tts/provider_state`` при смене голоса ТАРС: голос робота при ней прежний (:func:`robot_voice_of`).
OPERATOR_VOICE_CHANGED = "operator_voice_changed"
#: Агенты со своим голосом: личность (голос робота) и ТАРС. Нет агента в запросе - личность.
PERSONALITY = "personality"
OPERATOR = "operator"
AGENTS = (PERSONALITY, OPERATOR)


def robot_voice_of(node: Any, provider: str, default: str, reason: str = "", voice: Optional[str] = None) -> str:
    """Голос РОБОТА у провайдера ``provider`` для ``/voice/tts/provider_state`` (#5819) - выбор владельца голоса, а не
    голос последней реплики: у роли сказки он свой, и читателям (каталог ролей, ``tts_context`` модели) он не нужен.

    Выбор лежит в ``VoiceOwner.state`` (он же переживает рестарт). В самом объявлении смены (``reason`` -
    :data:`VOICE_CHANGED`) новый голос приходит аргументом ``voice``: состояние владелец обновляет после него. У
    провайдера, для которого выбора нет (звучит запасной после сбоя основного), - ``default``."""
    if reason == VOICE_CHANGED and voice:
        return voice
    state = getattr(getattr(node, "_voice_owner", None), "state", None) or {}
    chosen = state.get("applied") if state.get("provider") == provider else None
    return str(chosen or default)


def minimax_voice(node: Any, requested: Optional[str]) -> Tuple[str, str]:
    """Голос реплики у MiniMax: названный в запросе важнее выбранного на узле (#2183), незнакомый - голос по умолчанию
    (#1219). Второе значение - имя, которого у MiniMax нет, или пусто: молча подменять голос нельзя."""
    asked = requested or getattr(node, "minimax_voice", None)
    voice, fell_back = resolve_voice("minimax", asked)
    return voice, (asked or "") if fell_back else ""


def operator_voice_of(node: Any, provider: str) -> str:
    """Голос ТАРС у провайдера ``provider``; не выбран или выбран у другого провайдера - пусто: ТАРС говорит голосом
    робота. Читатели - ``provider_state`` (меню голоса шлема, ``operator_voice``) и реплики ТАРС (:func:`agent_voice`)."""
    chosen = getattr(getattr(node, "_voice_owner", None), "operator_voice", None)
    return str(chosen(provider) or "") if callable(chosen) else ""


def operator_voice_state(node: Any, provider: str) -> Optional[str]:
    """Поле ``operator_voice`` в ``/voice/tts/provider_state``: голос ТАРС или ``None`` - свой не выбран. Поле есть в
    каждом сообщении: по нему консоль шлема узнаёт, что робот различает голоса личности и ТАРС (#5933)."""
    return operator_voice_of(node, provider) or None


def robot_voice_request(node: Any, payload: Optional[Dict[str, Any]]) -> Optional[Tuple[Dict[str, Any], str]]:
    """Запрос ``/voice/tts/set_voice`` -> ``(payload, voice_id)`` для голоса робота; ``None`` - запрос битый (warning)
    или это голос ТАРС (``agent: operator``, меню голоса шлема): его выбор отдан владельцу голоса, голос робота прежний."""
    log = node.get_logger()
    if payload is None:
        log.warning("⚠️ [voice-vr 21] set_voice: bad JSON or non-dict payload")
        return None
    voice_id = payload.get("voice_id")
    if not isinstance(voice_id, str) or not voice_id.strip():
        log.warning("⚠️ [voice-vr 21] set_voice: missing or empty voice_id")
        return None
    if str(payload.get("agent") or "").strip().lower() == OPERATOR:
        node._voice_owner.set_operator("", voice_id.strip(), str(payload.get("provider") or "").strip().lower())
        return None
    return payload, voice_id.strip()


def agent_voice(node: Any, agent: str) -> str:
    """Голос реплики агента без своего ``voice``: у ТАРС - его выбор у звучащего провайдера; иначе пусто - голос робота."""
    if agent != OPERATOR or getattr(node, "_voice_owner", None) is None:
        return ""
    return operator_voice_of(node, str(node._effective_provider() or ""))


def engine_refusal(node: Any, provider: str) -> str:
    """Почему движок провайдера звучать не может (Химера: нет бинаря, не тот SHA, нет словаря); может — пусто.

    Спрашивает адаптер ноды (``_<провайдер>_tts.refusal()``); адаптера или такого метода нет — пусто: облачный
    провайдер о себе узнаёт только на синтезе, там за него отвечает цепочка."""
    refusal = getattr(getattr(node, f"_{provider}_tts", None), "refusal", None)
    return str(refusal() or "") if callable(refusal) else ""


def engine_chosen(node: Any, provider: str) -> None:
    """Сказать адаптеру провайдера, что его голос выбран (``_<провайдер>_tts.chosen()``): Химера по этому слову
    просит прогреть расстановщик ударений (#5492). Адаптера или такого метода нет — ничего."""
    chosen = getattr(getattr(node, f"_{provider}_tts", None), "chosen", None)
    if callable(chosen):
        chosen()


def request_fields(msg: Any) -> Tuple[str, str, str, str]:
    """``/voice/tts/voice_request`` -> ``(request_id, voice, provider, agent)``; битый JSON - пустые поля."""
    try:
        payload = json.loads(msg.data or "{}")
    except (TypeError, ValueError):
        payload = {}
    payload = payload if isinstance(payload, dict) else {}

    def field(key: str) -> str:
        return str(payload.get(key) or "").strip()

    return field("request_id"), field("voice"), field("provider").lower(), field("agent").lower()


def read_state(path: str) -> Dict[str, Any]:
    """Сохранённый выбор; нет файла или он битый - пусто (старт с дефолтов провайдера)."""
    try:
        with open(path, encoding="utf-8") as fh:
            data = json.load(fh)
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def write_state(path: str, state: Dict[str, Any]) -> None:
    """Атомарная запись (tmp + replace), как у ``_persist_provider_state``."""
    tmp = path + ".tmp"
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(state, fh, ensure_ascii=False)
    os.replace(tmp, path)


def attach_voice_owner(node: Any) -> "VoiceOwner":
    """Владелец голоса на ноде ``tts_node``: параметр файла, подписка на запросы, восстановление после рестарта."""
    node.declare_parameter("voice_state_file", "/data/tts_voice_state.json")
    owner = VoiceOwner(node, str(node.get_parameter("voice_state_file").value), node_voice_changed_emitter(node))
    from std_msgs.msg import String  # noqa: PLC0415

    node.voice_request_sub = node.create_subscription(String, "/voice/tts/voice_request", owner.on_request, 10)
    owner.restore()
    return owner


def node_voice_changed_emitter(node: Any) -> Callable[..., None]:
    """Событие ``voice_changed`` через владельца речи ноды (ленивый импорт: цикл core -> speech_owner)."""
    from .speech_owner import owner_of  # noqa: PLC0415

    return lambda *args: owner_of(node).voice_changed(*args)


class VoiceOwner:
    """Применяет запросы смены голоса к ``tts_node`` и помнит результат."""

    def __init__(self, node: Any, path: str, emit: Callable[..., None]) -> None:
        self._node = node
        self._path = path
        self._emit = emit  # (request_id, requested, applied, provider, reason[, agent]); без agent - личность
        self.state: Dict[str, Any] = {}
        self.operator: Dict[str, Any] = {}  # голос ТАРС {provider, requested, applied}; пусто - голос робота

    def restore(self) -> None:
        """Применить сохранённый выбор (после рестарта голос не сбрасывается на дефолт провайдера)."""
        saved = read_state(self._path)
        chosen = saved.pop(OPERATOR, None)
        if isinstance(chosen, dict) and chosen.get("provider") in PROVIDERS and chosen.get("applied"):
            self.operator = dict(chosen)
            self._node.get_logger().info(f"🎙️ голос ТАРС восстановлен: {chosen['provider']}/{chosen['applied']}")
        provider, applied = saved.get("provider"), saved.get("applied")
        if provider in PROVIDERS and applied and not engine_refusal(self._node, str(provider)):
            self._apply(str(provider), str(applied), "restore")
            self.state = saved
            self._node.get_logger().info(f"🎙️ голос восстановлен из {self._path}: {provider}/{applied}")

    def _persist(self) -> None:
        """Оба выбора в одном файле: голос робота - верхний уровень (как до голосов по агенту), ТАРС - ключ ``operator``."""
        if self._path:
            write_state(self._path, {**self.state, **({OPERATOR: self.operator} if self.operator else {})})

    def on_request(self, msg: Any) -> None:
        """``/voice/tts/voice_request`` ``{"request_id", "voice", "provider"?, "agent"?}`` -> применить -> событие.

        ``agent: operator`` - голос ТАРС (:meth:`set_operator`); нет агента или другой - голос робота, как раньше."""
        rid, voice, provider, agent = request_fields(msg)
        if agent == OPERATOR:
            self.set_operator(rid, voice, provider)
            return
        if not provider:
            # Провайдера не назвали: голос ищем у звучащего, а нет у него — у того единственного, у кого он есть
            # (#5492: «Химера детская» при звучащем MiniMax — Химера, а не «голос недоступен»).
            sounding = str(self._node._effective_provider() or "")
            provider = find_voice(voice, sounding)[0] or sounding
        if provider not in PROVIDERS:
            self._emit(rid, voice, "", provider, "unknown_provider")
            return
        refusal = engine_refusal(self._node, provider)
        if refusal:  # движка нет: голос не меняем и не обещаем — фразу отказа строит диалог по причине
            self._node.get_logger().warning(f"🎙️ голос {provider}/{voice or '—'} не применён: движок не готов ({refusal})")
            self._emit(rid, voice, "", provider, f"engine_unavailable:{refusal}")
            return
        applied, fell_back = resolve_voice(provider, voice)
        self._apply(provider, applied, "voice_request")
        self.state = {"provider": provider, "requested": voice, "applied": applied}
        self._persist()
        self._emit(rid, voice, applied, provider, "voice_unavailable" if voice and fell_back else "")

    def operator_voice(self, provider: str) -> str:
        """Выбор ТАРС у провайдера ``provider``; нет выбора или он у другого провайдера - пусто."""
        return str(self.operator.get("applied") or "") if self.operator.get("provider") == provider else ""

    def _robot_sound(self, provider: str) -> str:
        """Голос робота у провайдера - живой атрибут голоса провайдера в ``tts_node``."""
        mapped = self._node._param_for_set_voice_provider(provider)
        return str((getattr(self._node, mapped[0], "") if mapped else "") or "")

    def _operator_sound(self, provider: str) -> str:
        """Чем звучит ТАРС у провайдера: свой выбор, иначе голос робота."""
        return self.operator_voice(provider) or self._robot_sound(provider)

    def set_operator(self, rid: str, voice: str, provider: str = "") -> None:
        """Голос ТАРС. Только у звучащего провайдера: реплики ТАРС идут через общую цепочку провайдеров, своей у него
        нет. Пустой голос - выбор снят, ТАРС снова говорит голосом робота. Голос не нашёлся или он у другого провайдера
        - выбор не меняется, событие говорит, чем ТАРС звучит сейчас (``voice_unavailable``)."""
        sounding = str(self._node._effective_provider() or "")
        if not voice:
            self.operator = {}
        else:
            target = provider or find_voice(voice, sounding)[0] or sounding
            applied, fell_back = resolve_voice(sounding, voice) if target == sounding else ("", True)
            if fell_back:
                self._emit(rid, voice, self._operator_sound(sounding), sounding, "voice_unavailable", OPERATOR)
                return
            self.operator = {"provider": sounding, "requested": voice, "applied": applied}
        self._persist()
        self._node.get_logger().info(f"🎙️ голос ТАРС: {sounding}/{self.operator.get('applied') or 'как у робота'}")
        self._emit(rid, voice, self._operator_sound(sounding), sounding, "", OPERATOR)
        # ``voice`` сообщения - голос робота: голос робота не менялся (без него в поле встал бы голос по умолчанию)
        self._node._publish_provider_state(OPERATOR_VOICE_CHANGED, provider=sounding,
                                           voice=self._robot_sound(sounding) or None)

    def _apply(self, provider: str, voice: str, source: str) -> None:
        """Выставить провайдера (цепочка) и голос в живой параметр ``tts_node``, переопубликовать ``provider_state``."""
        if provider != self._node._effective_provider():
            self._node._on_set_provider(types.SimpleNamespace(data=json.dumps(
                {"provider": provider, "voice": voice, "source": source})))
        param_name, display = self._node._param_for_set_voice_provider(provider)
        self._node._apply_set_voice(param_name, display, provider, voice, source)
        engine_chosen(self._node, provider)
        self._node._publish_provider_state(VOICE_CHANGED, provider=provider, voice=voice)
