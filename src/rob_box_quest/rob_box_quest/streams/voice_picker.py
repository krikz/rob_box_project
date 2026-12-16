"""voice_picker — pure-функция валидации голоса по кэшу ``/voice/tts/voices``.

Источник истины для списка голосов — latched-топик ``/voice/tts/voices``,
который ``tts_node`` публикует на старте и при каждой смене провайдера.
``QuestBridge`` кэширует его в ``_voices_cache`` (``list[dict]``, где
каждый dict — это ``voice_info_for(provider, voice_id)``: ``voice_id``,
``display_name``, ``language``, ``gender``, ``presets``, ``provider``).

Этот модуль выделяет ЧИСТУЮ часть валидации (``pick_voice``), чтобы её
можно было тестировать без ``audio_common_msgs`` и без импорта
``QuestBridge`` (который тянет rclpy/geometry_msgs и skip'ается на
dev-env без Docker — см. ``test_quest_bridge.py:_make_voice_bridge``).

Почему ВАЛИДАЦИЯ ПО КЭШУ, а не по компайл-тайм реестру
(``rob_box_dialog_host.tts_voice_registry``):

* До фикса issue #2138 ``QuestBridge.set_voice`` ходил через
  ``voices_for(provider)`` из ``tts_voice_registry``. В образе
  ``rob-box-quest`` этого пакета нет (конвенция «пакет должен
  оставаться импортируемым без rob_box_voice» — см. ``mcp_tools``).
  Fallback импорта возвращал ``[]``, и ``set_voice`` ВСЕГДА отдавал
  ``tts_unreachable`` при живом TTS. UI Quest показывал «TTS
  недоступен» хотя спикер-выбор реально работал в tts_node.
* tts_node — единственный источник правды о том, какие голоса
  реально есть у провайдера в текущий момент (провайдер может
  сменить каталог в любой момент, и tts_node это отразит, а
  компайл-тайм реестр — нет).

Capability-honest: пустой кэш = честный ``tts_unreachable``, не
молчаливый «ОК» (см. ADR-0018 / task body §1 требования «Источник
истины — то, что провайдер реально отдал»).
"""

from __future__ import annotations

from typing import Any, NamedTuple, Optional

# Контракт причин nack — стабильный wire-формат, читается ws_handler
# и клиентом Quest (см. docs/architecture/meta-quest-api.md §5.2,
# test_ws_server_voice.py).
VOICE_UNREACHABLE_REASON: str = "tts_unreachable"
VOICE_UNAVAILABLE_REASON: str = "voice_unavailable"


class VoiceChoice(NamedTuple):
    """Результат валидации voice_id по кэшу.

    * ``ok=True, reason=None, available=None`` — голос подтверждён.
    * ``ok=False, reason=VOICE_UNREACHABLE_REASON, available=None`` —
      кэш пуст/None (tts_node ещё не прислал latched-топик, или упал,
      или кэш протух по TTL). Это capability-honest nack.
    * ``ok=False, reason=VOICE_UNAVAILABLE_REASON, available=list[str]`` —
      кэш есть, но голоса в нём нет. ``available`` — список voice_id из
      кэша (для UI-подсказки).
    """

    ok: bool
    reason: str | None
    available: list[str] | None


def pick_voice(
    cache_voices: list[dict] | None,
    *,
    voice_id: str,
) -> VoiceChoice:
    """Валидировать ``voice_id`` по кэшу ``/voice/tts/voices``.

    Args:
        cache_voices: список словарей от ``voice_info_for`` (поля
            ``voice_id``, ``display_name`` и т.д.). ``None`` или ``[]``
            трактуются как «кэш пуст» → честный
            ``tts_unreachable``. Этот модуль НЕ проверяет TTL —
            за свежестью кэша следит вызывающий (см.
            ``QuestBridge.list_voices_snapshot``).
        voice_id: запрошенный клиентом voice_id.

    Returns:
        ``VoiceChoice`` с полями ``ok``, ``reason``, ``available``.

    Поведение (см. test_voice_picker.py):
        * ``cache_voices`` пуст/None → ``tts_unreachable``.
        * ``voice_id in cache_voices`` (точное равенство строк) →
            ``ok=True``.
        * ``voice_id not in cache_voices`` → ``voice_unavailable`` +
            ``available = [v["voice_id"] for v in cache_voices]``.
        * Дубликаты ``voice_id`` в кэше дедуплицируются в ``available``.
    """
    if not cache_voices:
        # Capability-honest: кэш пуст — не делаем вид, что голос валиден.
        return VoiceChoice(
            ok=False,
            reason=VOICE_UNREACHABLE_REASON,
            available=None,
        )

    available_ids = _voice_ids_dedup(cache_voices)

    if voice_id in available_ids:
        return VoiceChoice(ok=True, reason=None, available=None)

    return VoiceChoice(
        ok=False,
        reason=VOICE_UNAVAILABLE_REASON,
        available=available_ids,
    )


# ── Годен ли кэш списка голосов (issue #5831) ───────────────────────────────────────────────────────────────────
#
# ``tts_node`` издаёт список защёлкнутой темой вслед за каждым ``provider_state``: при старте, при смене
# провайдера или голоса, когда провайдер помечен мёртвым и после каждой удачной реплики. По расписанию не
# повторяет. Раньше узел консоли считал список годным 300 с после получения: робот пять минут молчит — и клиент
# получает пустой список; меню выбора голоса писало «провайдер не отдаёт список голосов», хотя список выбросила
# сама консоль (15.12.2026, консоль площадки: запущена в 01:50Z, в 03:22Z меню пустое).
#
# Список стареет не от времени, а от пропажи источника. Пока у темы виден издатель — список в силе.


class VoicesVerdict(NamedTuple):
    """Годен ли кэш списка голосов и что сказать клиенту, если нет."""

    usable: bool
    # Почему списка нет (``None`` — список в силе). Уходит клиенту полем ``voice_list.error``.
    reason: str | None
    # Когда издатель темы последний раз был виден, монотонные секунды. Вызывающий хранит и отдаёт в следующий вызов.
    source_seen_at: float


def probe_source_alive(probe: Any) -> Optional[bool]:
    """Виден ли издатель темы списка голосов. ``None`` — спросить нечем или граф не ответил.

    ``probe`` — функция без аргументов (у узла — ``count_publishers(тема) > 0``). Ответ не логического типа и
    исключение графа знанием не считаются.
    """
    if not callable(probe):
        return None
    try:
        alive = probe()
    except Exception:  # noqa: BLE001 — узел закрывается или граф недоступен: это «не знаю», а не «издателя нет»
        return None
    return alive if isinstance(alive, bool) else None


def voices_cache_verdict(
    *,
    received_at: float,
    source_seen_at: float,
    source_alive: Optional[bool],
    now: float,
    ttl_s: float,
) -> VoicesVerdict:
    """Решить, отдавать ли клиенту кэш списка голосов.

    * списка не было (``received_at <= 0``: не приходил или сброшен сменой провайдера) — нет, причина
      ``tts_unreachable``;
    * издатель темы виден — да, сколько бы ни прошло с получения;
    * издателя не видно или спросить нечем — да, пока с последнего раза, когда он был виден (или с получения
      списка), прошло не больше ``ttl_s``; ``ttl_s <= 0`` — срока нет;
    * срок вышел — нет, причина ``tts_unreachable``.

    Времена — секунды одной монотонной шкалы.
    """
    if received_at <= 0.0:
        return VoicesVerdict(False, VOICE_UNREACHABLE_REASON, source_seen_at)
    if source_alive is True:
        return VoicesVerdict(True, None, now)
    last_known = max(received_at, source_seen_at)
    if ttl_s <= 0.0 or (now - last_known) <= ttl_s:
        return VoicesVerdict(True, None, source_seen_at)
    return VoicesVerdict(False, VOICE_UNREACHABLE_REASON, source_seen_at)


def voices_snapshot(
    cache_voices: list[dict],
    verdict: VoicesVerdict,
    active_provider: str,
    active_voice: str,
    operator_voice: Optional[str] = None,
) -> dict[str, Any]:
    """Полезная нагрузка ``voice_list`` для клиента (без ``type`` и ``ts_ms``).

    Список не в силе — ``voices: []`` и ``error`` с причиной: клиент отличает «робот не прислал список» от
    «провайдер отдал пустой список» (второе — ``voices: []`` без ``error``).

    ``operator_voice`` (#5827, ядро 0.7.84) — голос ТАРС; ``""`` — ТАРС своего не выбирал и говорит голосом личности;
    ``None`` — робот голоса агентов не различает, поля в снимке нет (шлем тогда меню переключателем не делит).
    """
    snapshot: dict[str, Any] = {
        "voices": list(cache_voices) if verdict.usable else [],
        "active_provider": active_provider,
        "active_voice": active_voice,
    }
    if operator_voice is not None:
        snapshot["operator_voice"] = operator_voice
    if verdict.reason is not None:
        snapshot["error"] = verdict.reason
    return snapshot


#: Агенты, голос которых меняют раздельно (#5827, ядро 0.7.84 ``set_voice.agent``): личность и ТАРС.
VOICE_AGENTS = ("personality", "operator")


def operator_voice_of(provider_state: dict[str, Any]) -> Optional[str]:
    """Голос ТАРС из ``/voice/tts/provider_state`` (ключ ``operator_voice``, #5827).

    Ключа нет — ``None``: робот голоса агентов не различает. Ключ есть, а голоса нет (``null``, пусто) — ``""``:
    ТАРС говорит голосом личности.
    """
    if "operator_voice" not in provider_state:
        return None
    voice = provider_state.get("operator_voice")
    return voice if isinstance(voice, str) else ""


def operator_voice_kept(payload: dict[str, Any], current: Optional[str]) -> Optional[str]:
    """Голос ТАРС из защёлкнутой ``/voice/tts/voices``: ключ есть — по нему (как :func:`operator_voice_of`), нет —
    прежнее знание (старый робот кладёт голос ТАРС только в ``provider_state``, а она не защёлкнута: после перезапуска
    консоли до первой реплики робота её нет)."""
    return operator_voice_of(payload) if "operator_voice" in payload else current


def robot_voice_of(provider_state: dict[str, Any]) -> Optional[str]:
    """Голос робота (личности) из ``/voice/tts/provider_state``: ``robot_voice`` — выбор владельца голоса (#5819).

    ``voice`` там — голос ПОСЛЕДНЕЙ реплики: после реплики ТАРС своим голосом (#5939) он чужой, и меню «ГОЛОС»
    показывало голос ТАРС у личности (консоль площадки 16.12 02:45Z). ``voice``/``default_voice`` — запасом для робота
    без ``robot_voice``. Голоса нет — ``None``.
    """
    for key in ("robot_voice", "voice", "default_voice"):
        voice = provider_state.get(key)
        if isinstance(voice, str) and voice:
            return voice
    return None


def voice_agent(payload: dict[str, Any]) -> tuple[Optional[str], Optional[str]]:
    """Агент из команды ``set_voice``: (агент или ``None`` — поля нет, это личность; ошибка для ``BAD_PAYLOAD``)."""
    agent = payload.get("agent")
    if agent is None:
        return None, None
    if agent not in VOICE_AGENTS:
        return None, "set_voice: agent must be personality|operator"
    return agent, None


def set_voice_request(
    voice_id: str, preset: Optional[str], provider: str, ts_ms: int, agent: Optional[str] = None
) -> dict[str, Any]:
    """JSON запроса в ``/avatar/set_voice``: агента нет — поля нет (старый супервизор, голос личности)."""
    request: dict[str, Any] = {"voice_id": voice_id, "preset": preset, "provider": provider, "ts_ms": ts_ms}
    if agent is not None:
        request["agent"] = agent
    return request


def _voice_ids_dedup(cache_voices: list[dict]) -> list[str]:
    """Достать voice_id'ы из кэша, дедуплицировать, сохранить порядок.

    Защита от двух случаев:
        1. dict без поля ``voice_id`` (мусор от кривого upstream) — пропускаем.
        2. Дубликаты ``voice_id`` в latched-payload (например, tts_node
           дважды прислал один и тот же голос с разными метаданными) —
           оставляем только первое вхождение, чтобы ``available`` не
           показывал один и тот же id дважды.
    """
    seen: set[str] = set()
    out: list[str] = []
    for entry in cache_voices:
        if not isinstance(entry, dict):
            continue
        vid = entry.get("voice_id")
        if not isinstance(vid, str) or not vid:
            continue
        if vid in seen:
            continue
        seen.add(vid)
        out.append(vid)
    return out


__all__ = [
    "VoiceChoice",
    "VoicesVerdict",
    "VOICE_AGENTS",
    "VOICE_UNREACHABLE_REASON",
    "VOICE_UNAVAILABLE_REASON",
    "operator_voice_of",
    "pick_voice",
    "probe_source_alive",
    "robot_voice_of",
    "set_voice_request",
    "voice_agent",
    "voices_cache_verdict",
    "voices_snapshot",
]
