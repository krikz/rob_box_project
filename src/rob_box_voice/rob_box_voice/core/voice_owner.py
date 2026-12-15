"""VoiceOwner - единственный владелец выбранного голоса TTS (ADR-0150 §8, PR-4 ч.3, #3693).

``VoiceState{requested, applied, provider}`` живёт в ``tts_node``: он один знает, какой голос реально звучит
(фолбек провайдера, голос не из каталога). Тул ``set_voice`` ничего не хранит - он просит
(``/voice/tts/voice_request``) и ждёт ``SpeechEvent voice_changed{requested, applied, provider}``; фраза «Говорю
голосом X» / «Голос X недоступен, остаюсь на Y» строится кодом по этому событию (ADR-0148). Выбор переживает
рестарт: файл ``voice_state_file`` рядом с ``tts_provider_state.json`` (тот же механизм, что у tts_node; другие
файлы ``/data`` не трогаем).
"""

from __future__ import annotations

import json
import os
import types
from typing import Any, Callable, Dict, Optional

from rob_box_dialog_host.tts_voice_registry import PROVIDER_VOICES, find_voice, resolve_voice

#: Провайдеры, чей голос можно выбрать, — ключи каталога голосов (один источник; Химера с #5492).
PROVIDERS = tuple(PROVIDER_VOICES)
#: Причина ``/voice/tts/provider_state``, с которой владелец объявляет смену голоса робота (:meth:`VoiceOwner._apply`).
VOICE_CHANGED = "voice_changed"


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

    def __init__(self, node: Any, path: str, emit: Callable[[str, str, str, str, str], None]) -> None:
        self._node = node
        self._path = path
        self._emit = emit  # (request_id, requested, applied, provider, reason)
        self.state: Dict[str, Any] = {}

    def restore(self) -> None:
        """Применить сохранённый выбор (после рестарта голос не сбрасывается на дефолт провайдера)."""
        saved = read_state(self._path)
        provider, applied = saved.get("provider"), saved.get("applied")
        if provider in PROVIDERS and applied and not engine_refusal(self._node, str(provider)):
            self._apply(str(provider), str(applied), "restore")
            self.state = saved
            self._node.get_logger().info(f"🎙️ голос восстановлен из {self._path}: {provider}/{applied}")

    def on_request(self, msg: Any) -> None:
        """``/voice/tts/voice_request`` ``{"request_id", "voice", "provider"?}`` -> применить -> событие."""
        try:
            payload = json.loads(msg.data or "{}")
        except (TypeError, ValueError):
            payload = {}
        rid, voice = str(payload.get("request_id") or ""), str(payload.get("voice") or "").strip()
        provider = str(payload.get("provider") or "").strip().lower()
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
        if self._path:
            write_state(self._path, self.state)
        self._emit(rid, voice, applied, provider, "voice_unavailable" if voice and fell_back else "")

    def _apply(self, provider: str, voice: str, source: str) -> None:
        """Выставить провайдера (цепочка) и голос в живой параметр ``tts_node``, переопубликовать ``provider_state``."""
        if provider != self._node._effective_provider():
            self._node._on_set_provider(types.SimpleNamespace(data=json.dumps(
                {"provider": provider, "voice": voice, "source": source})))
        param_name, display = self._node._param_for_set_voice_provider(provider)
        self._node._apply_set_voice(param_name, display, provider, voice, source)
        engine_chosen(self._node, provider)
        self._node._publish_provider_state(VOICE_CHANGED, provider=provider, voice=voice)
