"""Unit-тесты QuestBridge с mock-publishers (без rclpy).

Цель: убедиться что publish_quest / publish_emergency / feed_client_alive /
emergency_stop правильно роутят в publishers и обновляют TeleopController
+ Watchdog.

Эти тесты требуют rclpy/geometry_msgs (только в Docker image). На dev-env
без ROS — skip через importorskip. На роботе (Phase 1.7 e2e) — реальный
test.
"""

import json
import time

import pytest

from rob_box_quest.core.safety import WATCHDOG_TIMEOUT_S
from rob_box_quest.server.session import (
    WATCHDOG_TIMEOUT_S as SESSION_WATCHDOG_TIMEOUT_S,
)
from rob_box_quest.core.teleop import (
    DEADMAN_TIMEOUT_S,
    MAX_ANGULAR_RAD_S,
    MAX_LINEAR_M_S,
)


class _MockPublisher:
    """Имитация rclpy.Publisher.publish(msg) — собирает все сообщения."""

    def __init__(self) -> None:
        self.published: list[tuple] = []

    def publish(self, msg) -> None:
        self.published.append(msg)


class _MockNode:
    """Минимум для QuestBridge — нужен get_logger().warning + .info."""

    def __init__(self) -> None:
        self.warnings: list[str] = []
        # ADR-0073 / issue #2138.C: ловим .info() для регрессии, чтобы
        # зафиксировать «publishing…» / «published…» в bridge.set_voice.
        self.infos: list[str] = []

    def get_logger(self):
        return _Logger(self.warnings, self.infos)


class _Logger:
    def __init__(self, sink_warn: list[str], sink_info: list[str]) -> None:
        self._sink_warn = sink_warn
        self._sink_info = sink_info

    def warning(self, msg: str) -> None:
        self._sink_warn.append(msg)

    def info(self, msg: str) -> None:
        # None означает «sink недоступен» — даунгрейд до no-op, чтобы старые
        # тесты, которые создают _Logger с одним аргументом, не падали.
        if self._sink_info is not None:
            self._sink_info.append(msg)


def _make_bridge():
    """Lazy import — quest_node тянет rclpy + geometry_msgs; для теста моста
    нужен только QuestBridge + mock publishers.

    Если geometry_msgs недоступен (типичный dev-env на Windows без
    colcon build) — пропускаем, мост покрывается e2e-тестом Phase 1.7.
    """
    pytest.importorskip("geometry_msgs", reason="QuestBridge требует rclpy/geometry_msgs (только в Docker image)")
    from rob_box_quest.quest_node import QuestBridge

    node = _MockNode()
    pub_quest = _MockPublisher()
    pub_emergency = _MockPublisher()
    bridge = QuestBridge(
        node=node,
        cmd_vel_quest_pub=pub_quest,
        cmd_vel_emergency_pub=pub_emergency,
    )
    return bridge, pub_quest, pub_emergency, node


def test_publish_quest_publishes_twist():
    bridge, pub_quest, pub_emergency, _ = _make_bridge()
    bridge.publish_quest(0.5, 0.2)
    assert len(pub_quest.published) == 1
    msg = pub_quest.published[0]
    assert abs(msg.linear.x - 0.5) < 1e-9
    assert abs(msg.angular.z - 0.2) < 1e-9
    assert len(pub_emergency.published) == 0


def test_publish_quest_clamps_values():
    bridge, pub_quest, _, _ = _make_bridge()
    bridge.publish_quest(99.0, -99.0)
    msg = pub_quest.published[0]
    assert msg.linear.x == MAX_LINEAR_M_S
    assert msg.angular.z == -MAX_ANGULAR_RAD_S


def test_publish_emergency_publishes_to_emergency_topic_and_logs():
    bridge, pub_quest, pub_emergency, node = _make_bridge()
    bridge.publish_emergency()
    assert len(pub_emergency.published) == 1
    # log warning emitted
    assert any("EMERGENCY" in w for w in node.warnings)


def test_feed_client_alive_resets_watchdog():
    """DISARMED по умолчанию → нет trip без feed().
    После feed() → ARMED, в окне timeout — не tripped, после — tripped."""
    bridge, _, _, _ = _make_bridge()
    import time as _t

    t0 = _t.monotonic()
    # Без feed() — DISARMED, не триггерится (анти-спам на старте ноды).
    assert bridge.watchdog_check(t0) is False
    assert bridge.watchdog_check(t0 + 3600.0) is False
    # Feed → ARMED.
    bridge.feed_client_alive()
    assert bridge._watchdog.armed is True
    # Свежий — не tripped. issue #2232: было ``+ 1.0``, что БОЛЬШЕ таймаута
    # (0.6 с) — то есть «свежесть» проверялась моментом, когда watchdog уже
    # обязан сработать. Берём заведомо меньше таймаута.
    assert bridge.watchdog_check(_t.monotonic() + SESSION_WATCHDOG_TIMEOUT_S / 2) is False
    # После timeout — tripped.
    assert bridge.watchdog_check(_t.monotonic() + 3600.0) is True


def test_publish_emergency_is_edge_triggered():
    """publish_emergency() публикует ОДИН раз, повторные вызовы — no-op."""
    bridge, pub_quest, pub_emergency, node = _make_bridge()
    bridge.publish_emergency()
    assert len(pub_emergency.published) == 1
    first_warning_count = sum(1 for w in node.warnings if "EMERGENCY" in w)
    # 10 повторных вызовов — должно остаться ровно 1 warning и 1 publish.
    for _ in range(10):
        bridge.publish_emergency()
    assert len(pub_emergency.published) == 1, "спам в cmd_vel_emergency!"
    final_warning_count = sum(1 for w in node.warnings if "EMERGENCY" in w)
    assert final_warning_count == first_warning_count, "спам WARNING в логах!"


def test_feed_client_alive_clears_emergency_edge():
    """feed_client_alive() снимает _emergency_published → можно снова
    публиковать emergency если клиент опять пропал."""
    bridge, _, pub_emergency, _ = _make_bridge()
    bridge.publish_emergency()
    assert len(pub_emergency.published) == 1
    bridge.publish_emergency()
    assert len(pub_emergency.published) == 1, "не должно быть второго publish до feed"
    # Клиент вернулся → feed → edge снят.
    bridge.feed_client_alive()
    # Снова публикуем — должно быть уже 2.
    bridge.publish_emergency()
    assert len(pub_emergency.published) == 2


def test_watchdog_consume_trip_does_not_spam():
    """watchdog_consume_trip() возвращает True ОДИН раз, потом False —
    это и есть анти-спам для timer 10 Гц."""
    bridge, _, _, _ = _make_bridge()
    import time as _t

    bridge.feed_client_alive()  # ARMED
    later = _t.monotonic() + 3600.0  # гарантированно tripped
    trips = 0
    for _ in range(100):  # 100 тиков timer'а
        if bridge.watchdog_consume_trip(later):
            trips += 1
        later += 0.1
    assert trips == 1, f"должен быть ровно 1 trip, получили {trips}"


def test_watchdog_check_uses_session_timeout():
    """Watchdog моста настроен на SESSION_WATCHDOG_TIMEOUT_S (с 14.12.2026 — 1,5 с, #5579).

    issue #2232: тест сверялся с ``core.safety.WATCHDOG_TIMEOUT_S`` (0.5),
    хотя мост берёт ``server.session.WATCHDOG_TIMEOUT_S`` —
    ``quest_node.py``. Две разные константы с одинаковым именем в
    разных модулях; докстринг называл правильную, а assert сверял чужую.

    Мост и сеанс обязаны жить на одном пороге: при срабатывании мост сам закрывает
    молчащие сеансы, и с меньшим порогом рвал бы их раньше сторожа сеанса.
    """
    bridge, _, _, _ = _make_bridge()
    assert bridge._watchdog.timeout_s == SESSION_WATCHDOG_TIMEOUT_S
    # Страховка от «починим сравнением с самим собой»: константы разные.
    assert SESSION_WATCHDOG_TIMEOUT_S != WATCHDOG_TIMEOUT_S


def test_emergency_stop_locks_teleop_and_zeroes_output():
    bridge, pub_quest, _, _ = _make_bridge()
    bridge.publish_quest(0.5, 0.2)
    bridge.emergency_stop()
    # consume после emergency → None, публикуется zero.
    bridge.publish_quest(0.5, 0.2)
    last = pub_quest.published[-1]
    assert last.linear.x == 0.0
    assert last.angular.z == 0.0


def test_tick_publishes_zero_after_deadman_timeout():
    import time as _t

    bridge, pub_quest, _, _ = _make_bridge()
    t0 = _t.monotonic()
    bridge.publish_quest(0.5, 0.1)  # sets last_input = t0
    # Свежий tick — публикуем тот же twist.
    bridge.tick_publish(t0 + DEADMAN_TIMEOUT_S - 0.05)
    msg = pub_quest.published[-1]
    assert msg.linear.x == 0.5
    # Через > DEADMAN_TIMEOUT_S — публикуем zero.
    bridge.tick_publish(t0 + DEADMAN_TIMEOUT_S + 0.1)
    msg = pub_quest.published[-1]
    assert msg.linear.x == 0.0
    assert msg.angular.z == 0.0


def test_tick_goes_silent_after_the_stop_tail():
    """Нули после срока dead-man идут STOP_TAIL_S секунд, потом узел в cmd_vel_quest не пишет.

    Раньше нули шли на каждом тике, пока открыт сеанс консоли: вход quest в twist_mux (приоритет 90) не гас,
    и открытая вкладка консоли без руля глушила Nav2.
    """
    import time as _t

    from rob_box_quest.core.teleop import STOP_TAIL_S

    bridge, pub_quest, _, _ = _make_bridge()
    t0 = _t.monotonic()
    bridge.publish_quest(0.5, 0.1)
    bridge.tick_publish(t0 + DEADMAN_TIMEOUT_S + STOP_TAIL_S / 2)
    in_tail = len(pub_quest.published)
    assert pub_quest.published[-1].linear.x == 0.0, "в хвосте — нули"

    for extra in (0.2, 1.0, 30.0):
        bridge.tick_publish(t0 + DEADMAN_TIMEOUT_S + STOP_TAIL_S + extra)
    assert len(pub_quest.published) == in_tail, "после хвоста узел молчит"


def test_tick_publishes_nothing_for_a_session_that_never_drove():
    """Сеанс открыт, команд движения не было: тики ничего не публикуют."""
    import time as _t

    bridge, pub_quest, _, _ = _make_bridge()
    t0 = _t.monotonic()
    for step in range(60):
        bridge.tick_publish(t0 + step / 30.0)
    assert pub_quest.published == []


def test_reset_clears_emergency_and_watchdog():
    import time as _t

    bridge, _, _, _ = _make_bridge()
    bridge.publish_quest(0.5, 0.2)
    bridge.emergency_stop()
    bridge.reset()
    # Teleop снова работает.
    bridge.publish_quest(0.3, 0.1)
    # Watchdog тоже сброшен (свежий tick).
    assert bridge.watchdog_check(_t.monotonic()) is False


# --- Робот-голос (P7): буфер PCM → /audio/quest_in -----------------------


def _make_voice_bridge():
    """QuestBridge с mock-паблишерами голосового пути (radio + robot voice)."""
    pytest.importorskip("geometry_msgs", reason="QuestBridge требует rclpy/geometry_msgs (только в Docker image)")
    from rob_box_quest.quest_node import QuestBridge

    node = _MockNode()
    voice_in = _MockPublisher()
    tts_control = _MockPublisher()
    sound_stop = _MockPublisher()
    stt_in = _MockPublisher()
    set_voice_mode = _MockPublisher()
    bridge = QuestBridge(
        node=node,
        cmd_vel_quest_pub=_MockPublisher(),
        cmd_vel_emergency_pub=_MockPublisher(),
        voice_in_pub=voice_in,
        stop_speech=lambda: tts_control.publish("cancel"),
        sound_stop_pub=sound_stop,
        stt_in_pub=stt_in,
        set_voice_mode_pub=set_voice_mode,
    )
    return bridge, voice_in, tts_control, sound_stop, stt_in, set_voice_mode


def _pcm_chunk(*samples: int) -> bytes:
    """int16 LE PCM-чанк из заданных сэмплов."""
    out = bytearray()
    for s in samples:
        s &= 0xFFFF
        out.append(s & 0xFF)
        out.append((s >> 8) & 0xFF)
    return bytes(out)


def _pcm20ms(value: int) -> bytes:
    """20 мс @ 16 kHz = 320 int16-сэмплов одного значения (реальный чанк webxr_client)."""
    return _pcm_chunk(*([value] * 320))


def test_voice_radio_mode_streams_to_voice_in():
    bridge, voice_in, _tts, _sound, stt_in, _svm = _make_voice_bridge()
    bridge.publish_voice_audio(_pcm_chunk(4000, 4000))
    assert len(voice_in.published) == 1
    # issue #2232: под настоящим rclpy ``AudioData.data`` — ``array('B', ...)``,
    # и сравнение с list даёт False. list() приводит к сравнимому виду
    # (тот же приём, что в test_quest_bridge_wake_segmentation.py).
    assert list(voice_in.published[0].data) == [0xA0, 0x0F, 0xA0, 0x0F]
    assert len(stt_in.published) == 0


def test_voice_robot_mode_flushes_on_silence():
    """EOU: фраза уходит в STT по паузе, пока грип ещё зажат (не ждём release).

    issue #2232 / #2199: механизм сменился, поведение — нет. Раньше
    ``publish_voice_audio`` само считало тишину и флашило буфер после
    ``VOICE_SILENCE_TIMEOUT_MS``; тест кормил 15 тихих кадров и ждал
    публикацию прямо в ``publish_voice_audio``.

    После #2199 сегментацией занимается общий ``PhraseSegmenter``
    (``DEFAULT_ROBOT_VOICE_CONFIG``: peak > 500, gap 0.3 с, min 0.25 с),
    а закрывает фразу по паузе ``tick_voice_audio`` — его дёргает
    таймер ноды (``quest_node.py:2573``), как и для wake-канала. Тихие
    кадры теперь просто не речь, они фразу не закрывают.

    Тест переписан под новый механизм; проверяемое свойство прежнее —
    фраза уходит одним сообщением в /audio/quest_in до отпускания грипа.
    """
    import time as _t

    bridge, voice_in, tts_control, sound_stop, stt_in, _svm = _make_voice_bridge()
    bridge.publish_voice_robot_start()
    assert len(tts_control.published) == 1  # barge-in: SpeechCancel речи робота
    assert len(sound_stop.published) == 1  # barge-in STOP sound

    # 20 × 20 мс = 0.4 с речи — больше min_phrase_s (0.25 с).
    for _ in range(20):
        bridge.publish_voice_audio(_pcm20ms(4000))
    # Кадры копятся: ни в /avatar/voice_in, ни в STT ничего не ушло.
    assert len(voice_in.published) == 0
    assert len(stt_in.published) == 0

    # Пауза больше gap_timeout_s (0.3 с) → тик закрывает фразу.
    bridge.tick_voice_audio(_t.monotonic() + 10.0)

    assert len(stt_in.published) == 1
    assert len(stt_in.published[0].data) > 0
    # Грип ещё зажат — в динамик робота по-прежнему ничего не ушло.
    assert len(voice_in.published) == 0


def test_voice_robot_leading_silence_ignored():
    """Ведущая тишина (до речи) не публикует пустой буфер."""
    bridge, _voice_in, _tts, _sound, stt_in, _svm = _make_voice_bridge()
    bridge.publish_voice_robot_start()
    for _ in range(20):
        bridge.publish_voice_audio(_pcm20ms(0))
    assert len(stt_in.published) == 0


def test_voice_robot_stop_flushes_remainder():
    """Release без завершающей тишины → остаток фразы уходит в STT."""
    bridge, _voice_in, _tts, _sound, stt_in, _svm = _make_voice_bridge()
    bridge.publish_voice_robot_start()
    bridge.publish_voice_audio(_pcm20ms(4000))
    bridge.publish_voice_audio(_pcm20ms(-32000))
    assert len(stt_in.published) == 0
    bridge.publish_voice_robot_stop()
    assert len(stt_in.published) == 1
    assert len(stt_in.published[0].data) == 640 * 2


def test_voice_robot_stop_with_empty_buffer_publishes_nothing():
    bridge, voice_in, _tts, _sound, stt_in, _svm = _make_voice_bridge()
    bridge.publish_voice_robot_start()
    bridge.publish_voice_robot_stop()  # пусто → no-op в STT
    assert len(stt_in.published) == 0
    assert len(voice_in.published) == 0


# --- Wake-канал (stream_id=2): буфер PCM → /audio/quest_wake (issue #1992) ---


def _make_wake_bridge():
    """QuestBridge с mock-паблишером wake-канала (/audio/quest_wake)."""
    pytest.importorskip("geometry_msgs", reason="QuestBridge требует rclpy/geometry_msgs (только в Docker image)")
    from rob_box_quest.quest_node import QuestBridge

    node = _MockNode()
    quest_wake = _MockPublisher()
    bridge = QuestBridge(
        node=node,
        cmd_vel_quest_pub=_MockPublisher(),
        cmd_vel_emergency_pub=_MockPublisher(),
        quest_wake_pub=quest_wake,
    )
    return bridge, quest_wake


# issue #2232 / #2135: два теста, стоявшие здесь
# (``test_publish_quest_wake_audio_publishes_to_quest_wake_pub`` и
# ``test_publish_quest_wake_audio_multiple_chunks_publish_individually``),
# удалены как устаревшие. Они проверяли поведение ДО #2135 — «каждый
# 20мс-кадр публикуется отдельным AudioData, без буферизации/EOU-логики».
# #2135 это поведение и чинил: кадры копятся в WakePhraseSegmenter и
# уходят ОДНИМ AudioData на фразу, закрываемую паузой через
# tick_wake_audio. Именно из-за покадровой публикации вейк «ТАРС» из
# шлема не мог сработать никогда.
#
# Тесты остались красными и невидимыми: CI не запускал rob_box_quest
# (#2232), а локально они skip-аются без geometry_msgs.
#
# Актуальный контракт полностью покрыт в
# test_quest_bridge_wake_segmentation.py (фраза по паузе, две реплики —
# два сообщения, потолок буфера, сброс при disconnect).


def test_publish_quest_wake_audio_none_publisher_is_noop():
    """Юнит-тесты моста конструируют QuestBridge без ROS (quest_wake_pub=None
    по умолчанию) — publish_quest_wake_audio обязан молчать, а не падать."""
    pytest.importorskip("geometry_msgs", reason="QuestBridge требует rclpy/geometry_msgs (только в Docker image)")
    from rob_box_quest.quest_node import QuestBridge

    bridge = QuestBridge(
        node=_MockNode(),
        cmd_vel_quest_pub=_MockPublisher(),
        cmd_vel_emergency_pub=_MockPublisher(),
    )
    # Не должно бросить исключение.
    bridge.publish_quest_wake_audio(_pcm_chunk(4000, 4000))


def test_set_voice_mode_maps_wire_to_param_and_publishes():
    bridge, _voice_in, _tts, _sound, _stt_in, set_voice_mode = _make_voice_bridge()
    bridge.set_voice_mode("ttts_proxy")
    assert len(set_voice_mode.published) == 1
    assert set_voice_mode.published[0].data == "quest_ttts"


def test_set_voice_mode_off_maps_to_respeaker():
    bridge, _voice_in, _tts, _sound, _stt_in, set_voice_mode = _make_voice_bridge()
    bridge.set_voice_mode("off")
    assert set_voice_mode.published[0].data == "respeaker"


def test_set_voice_mode_unknown_ignored():
    bridge, _voice_in, _tts, _sound, _stt_in, set_voice_mode = _make_voice_bridge()
    bridge.set_voice_mode("bogus_mode")
    assert len(set_voice_mode.published) == 0


# ── Шаг 4б grip-pipeline config (t_80e7aa1e) ──────────────────────────
# Контракт: ws_server → QuestBridge.publish_voice_pipeline → ROS String в
# /avatar/voice_pipeline → supervisor._on_grip_voice_pipeline.
# Тест проверяет, что JSON, который supervisor реально распарсит,
# содержит именно {llm_enabled: bool, preset: str, language: str}.


def _make_voice_pipeline_only_bridge(quest_node_mod):
    """QuestBridge с mock-publisher'ом для /avatar/voice_pipeline.

    Использует фикстуру ``quest_node_mod`` из conftest.py — она подменяет
    ROS-пакеты (rclpy, audio_common_msgs) заглушками. Без этого фикстура
    падает ``ModuleNotFoundError: No module named 'audio_common_msgs'``
    на dev-env без ROS (§4.3 ловушка из operator-handoff).
    """
    QuestBridge = quest_node_mod.QuestBridge

    node = _MockNode()
    voice_pipeline_pub = _MockPublisher()
    bridge = QuestBridge(
        node=node,
        cmd_vel_quest_pub=_MockPublisher(),
        cmd_vel_emergency_pub=_MockPublisher(),
        voice_pipeline_pub=voice_pipeline_pub,
    )
    return bridge, voice_pipeline_pub


def test_publish_voice_pipeline_publishes_json_to_ros(quest_node_mod):
    """publish_voice_pipeline → 1 String в /avatar/voice_pipeline."""
    bridge, voice_pipeline_pub = _make_voice_pipeline_only_bridge(quest_node_mod)
    bridge.publish_voice_pipeline(True, "translate", "en")
    assert len(voice_pipeline_pub.published) == 1
    msg = voice_pipeline_pub.published[0]
    # Payload — String.data, формат сериализации делает bridge, не ws_server.
    data = msg.data
    # Проверяем: это JSON-строка с ровно тремя контрактными полями.
    parsed = json.loads(data)
    assert parsed == {"llm_enabled": True, "preset": "translate", "language": "en"}


def test_publish_voice_pipeline_style_off_payload(quest_node_mod):
    """«Без стиля»: llm_enabled=False + preset='' → payload с пустым preset.

    Supervisor трактует preset='' как «Без стиля» (GRIP_OFF_PRESETS, см.
    supervisor_node.py:359). Важно, чтобы bridge не дропал пустой
    preset и не нормализовал в «none» — supervisor ждёт строку из
    списка GRIP_OFF_PRESETS = {"", "none", "off"}.
    """
    bridge, voice_pipeline_pub = _make_voice_pipeline_only_bridge(quest_node_mod)
    bridge.publish_voice_pipeline(False, "", "ru")
    assert len(voice_pipeline_pub.published) == 1
    parsed = json.loads(voice_pipeline_pub.published[0].data)
    assert parsed == {"llm_enabled": False, "preset": "", "language": "ru"}


def test_publish_voice_pipeline_missing_publisher_logs_and_silently_drops(
    quest_node_mod,
):
    """Если publisher не сконфигурирован — no-op + warning, не exception.

    Мост создаётся раньше publisher'а (см. quest_node.py — set_voice_*
    публикаторы тоже None до конструктора ноды). Чтобы ws_server мог
    жить, мост должен корректно падать в no-op, иначе первый
    voice_pipeline cmd отвалит handler.
    """
    QuestBridge = quest_node_mod.QuestBridge

    node = _MockNode()
    bridge = QuestBridge(
        node=node,
        cmd_vel_quest_pub=_MockPublisher(),
        cmd_vel_emergency_pub=_MockPublisher(),
        # voice_pipeline_pub явно не передаём → None
    )
    bridge.publish_voice_pipeline(True, "translate", "en")
    # Никаких exceptions. Warning залогирован.
    assert any("voice_pipeline" in w for w in node.warnings)


# ── AV-27 / issue #1919 — TTS picker (list_voices / set_voice / preview_voice) ─


class _MockStringPublisher(_MockPublisher):
    """Publisher, ожидающий std_msgs/String payload как .data."""

    def publish(self, msg) -> None:
        # Сохраняем .data (как rclpy.String) + repr для отладки.
        super().publish(getattr(msg, "data", msg))


# issue #2232: раньше эта фабрика называлась ``_make_voice_bridge`` — как и
# фабрика на строке ~226, возвращающая ШЕСТЬ значений. Второе определение
# затеняло первое, и восемь тестов выше падали с
# ``ValueError: not enough values to unpack (expected 6, got 3)``.
# Локально это не видно: без geometry_msgs они skip-аются.
def _make_voice_picker_bridge(
    set_voice_pub=None, preview_voice_pub=None, voices_cache_ttl_sec=300.0, voices_source_alive=None
):
    """Construct QuestBridge с mock-publishers для voice-picker.

    set_voice_pub / preview_voice_pub опциональны (None → мост будет
    возвращать nack для set_voice / молча drop для preview_voice).

    QuestBridge живёт в rob_box_quest.quest_node, который тянет rclpy +
    audio_common_msgs — пропускаем в dev-env (см. _make_bridge выше).

    NB: возвращает ТОЛЬКО (bridge, svp, pvp) — node доступен через
    ``bridge._node`` напрямую (тест-наблюдатель может подменить его на
    свой ``_MockNode`` для сбора .info() — см. test_set_voice_*).
    """
    pytest.importorskip("audio_common_msgs", reason="QuestBridge требует rclpy/audio_common_msgs (только в Docker image)")
    from rob_box_quest.quest_node import QuestBridge

    node = _MockNode()
    pub_quest = _MockPublisher()
    pub_emergency = _MockPublisher()
    svp = set_voice_pub or _MockStringPublisher()
    pvp = preview_voice_pub or _MockStringPublisher()
    bridge = QuestBridge(
        node=node,
        cmd_vel_quest_pub=pub_quest,
        cmd_vel_emergency_pub=pub_emergency,
        set_voice_pub=svp,
        preview_voice_pub=pvp,
        voices_cache_ttl_sec=voices_cache_ttl_sec,
        voices_source_alive=voices_source_alive,
    )
    return bridge, svp, pvp


def _string_msg(payload_str: str):
    """Создаёт fake ros String без зависимости от rclpy."""
    class _Msg:
        def __init__(self, d: str) -> None:
            self.data = d
    return _Msg(payload_str)


def test_voices_cache_empty_snapshot_before_latched_publish():
    """Без latched-publish от tts_node — snapshot возвращает voices=[]."""
    bridge, _, _ = _make_voice_picker_bridge()
    snap = bridge.list_voices_snapshot()
    assert snap["voices"] == []
    assert snap["active_provider"] == ""
    assert snap["active_voice"] == ""


def test_voices_cache_hit_after_latched_publish():
    """После on_voices_message с приличным payload — snapshot содержит voices."""
    bridge, _, _ = _make_voice_picker_bridge()
    payload = json.dumps({
        "provider": "yandex",
        "voice": "alena",
        "default_voice": "anton",
        "voices": [
            {"voice_id": "alena", "display_name": "Алёна", "language": "ru-RU", "gender": "female"},
            {"voice_id": "anton", "display_name": "Антон", "language": "ru-RU", "gender": "male"},
        ],
        "ts": 12345.0,
    })
    bridge.on_voices_message(_string_msg(payload))
    snap = bridge.list_voices_snapshot()
    assert len(snap["voices"]) == 2
    assert snap["voices"][0]["voice_id"] == "alena"
    assert snap["active_provider"] == "yandex"
    assert snap["active_voice"] == "alena"


def test_voices_cache_expiry_returns_empty():
    """voices_cache_ttl_sec=0.1 → через 0.2 с snapshot пустой (TTL истёк)."""
    bridge, _, _ = _make_voice_picker_bridge(voices_cache_ttl_sec=0.1)
    payload = json.dumps({
        "provider": "yandex",
        "voice": "alena",
        "default_voice": "anton",
        "voices": [{"voice_id": "alena"}],
        "ts": 1.0,
    })
    bridge.on_voices_message(_string_msg(payload))
    snap1 = bridge.list_voices_snapshot()
    assert snap1["voices"] != []
    time.sleep(0.15)
    snap2 = bridge.list_voices_snapshot()
    assert snap2["voices"] == [], f"cache should expire but got {snap2['voices']}"


# issue #5831: список голосов стареет не от времени, а от пропажи источника. 15.12.2026 консоль площадки через
# полтора часа после старта отдавала пустой список: tts_node издаёт его вслед за provider_state и по расписанию
# не повторяет, а кэш жил 300 с с получения.
_ONE_VOICE_PAYLOAD = json.dumps({"provider": "yandex", "voice": "alena", "voices": [{"voice_id": "alena"}], "ts": 1.0})


def test_voices_cache_outlives_the_ttl_while_the_publisher_is_visible():
    """Издатель темы виден — список в силе и после срока годности."""
    bridge, _, _ = _make_voice_picker_bridge(voices_cache_ttl_sec=0.1, voices_source_alive=lambda: True)
    bridge.on_voices_message(_string_msg(_ONE_VOICE_PAYLOAD))
    time.sleep(0.15)
    snap = bridge.list_voices_snapshot()
    assert [voice["voice_id"] for voice in snap["voices"]] == ["alena"]
    assert "error" not in snap


def test_voices_cache_expires_after_the_publisher_is_gone_and_says_why():
    """Издатель пропал — список живёт ещё срок, считая с последнего раза, когда издатель был виден."""
    alive = {"value": True}
    bridge, _, _ = _make_voice_picker_bridge(voices_cache_ttl_sec=0.1, voices_source_alive=lambda: alive["value"])
    bridge.on_voices_message(_string_msg(_ONE_VOICE_PAYLOAD))
    time.sleep(0.15)
    assert bridge.list_voices_snapshot()["voices"] != [], "издатель виден — список в силе"
    alive["value"] = False
    assert bridge.list_voices_snapshot()["voices"] != [], "издатель только что пропал — срок ещё идёт"
    time.sleep(0.15)
    snap = bridge.list_voices_snapshot()
    assert snap["voices"] == []
    assert snap["error"] == "tts_unreachable"


def test_voices_snapshot_before_any_list_says_the_robot_sent_none():
    """Список не приходил: пусто и причина — клиент не должен винить провайдера."""
    bridge, _, _ = _make_voice_picker_bridge(voices_source_alive=lambda: True)
    snap = bridge.list_voices_snapshot()
    assert snap["voices"] == []
    assert snap["error"] == "tts_unreachable"


def test_voices_cache_with_zero_ttl_never_expires():
    """Параметр обещал «0 — не протухает»; раньше при 0 кэш считался протухшим всегда."""
    bridge, _, _ = _make_voice_picker_bridge(voices_cache_ttl_sec=0.0)
    bridge.on_voices_message(_string_msg(_ONE_VOICE_PAYLOAD))
    time.sleep(0.05)
    snap = bridge.list_voices_snapshot()
    assert [voice["voice_id"] for voice in snap["voices"]] == ["alena"]


def test_on_provider_state_message_invalidates_cache_on_provider_change():
    """Смена провайдера → invalidate cache (TTL=0, чтобы следующий list увидел [])."""
    bridge, _, _ = _make_voice_picker_bridge()
    payload = json.dumps({
        "provider": "yandex",
        "voice": "alena",
        "default_voice": "anton",
        "voices": [{"voice_id": "alena"}],
        "ts": 1.0,
    })
    bridge.on_voices_message(_string_msg(payload))
    assert bridge.list_voices_snapshot()["voices"] != []
    # Провайдер сменился на minimax → cache invalidates.
    bridge.on_provider_state_message(_string_msg(json.dumps({"provider": "minimax", "voice": "male-qn-qingse"})))
    snap = bridge.list_voices_snapshot()
    assert snap["voices"] == [], "cache should be invalidated by provider change"
    assert snap["active_provider"] == "minimax"
    assert snap["active_voice"] == "male-qn-qingse"


def test_set_voice_unknown_returns_nack_with_available():
    """set_voice(bogus) при активном yandex → nack + available=текущий список."""
    bridge, svp, _ = _make_voice_picker_bridge()
    # Актитируем активный провайдер через provider_state (как сделал бы tts_node).
    bridge.on_provider_state_message(_string_msg(json.dumps({"provider": "yandex", "voice": "alena"})))
    # Загружаем voices_payload (через on_voices_message).
    bridge.on_voices_message(_string_msg(json.dumps({
        "provider": "yandex",
        "voice": "alena",
        "default_voice": "anton",
        "voices": [
            {"voice_id": "alena"},
            {"voice_id": "anton"},
        ],
        "ts": 1.0,
    })))
    ok, applied, reason, available = bridge.set_voice("bogus", None)
    assert ok is False
    assert applied is None
    assert reason == "voice_unavailable"
    assert sorted(available) == ["alena", "anton"]
    assert svp.published == [], "set_voice publisher must not be called on nack"


def test_set_voice_success_publishes_json_with_provider_hint():
    """set_voice(alena) при активном yandex → ack + publish в /avatar/set_voice.

    ADR-0073 / issue #2138.C: дополнительно проверяем две отладочные
    строки, которые позволяют отличить «picker ничего не прислал» (H5)
    от «pub/sub не доезжает до supervisor» (H2/H3) при поиске пропавших
    смен голоса в docker logs (см. PR-body).
    """
    bridge, svp, _ = _make_voice_picker_bridge()
    bridge.on_provider_state_message(_string_msg(json.dumps({"provider": "yandex", "voice": "alena"})))
    bridge.on_voices_message(_string_msg(json.dumps({
        "provider": "yandex",
        "voice": "alena",
        "default_voice": "anton",
        "voices": [{"voice_id": "alena"}],
        "ts": 1.0,
    })))
    # Подменяем ``_node`` на наш логгер со сбором .info(), чтобы сверить,
    # что debug-логи моста действительно пишутся (это и есть contract
    # observability-фикса в #2138.C).
    node = _MockNode()
    bridge._node = node  # type: ignore[assignment]  # pyright: QuestNode vs MockNode
    ok, applied, reason, available = bridge.set_voice("alena", "friendly")
    assert ok is True
    assert applied == "alena"
    assert reason is None
    assert available is None
    assert len(svp.published) == 1
    parsed = json.loads(svp.published[0])
    assert parsed["voice_id"] == "alena"
    assert parsed["preset"] == "friendly"
    assert parsed["provider"] == "yandex"
    assert "ts_ms" in parsed
    # Две info-строки: «publishing…» ДО publish + «published…» ПОСЛЕ publish.
    publishing_lines = [m for m in node.infos if "set_voice: publishing" in m]
    published_lines = [m for m in node.infos if "set_voice: published" in m]
    assert publishing_lines, (
        f"bridge.set_voice должна логировать «publishing…» ДО publish; "
        f"получили infos={node.infos}"
    )
    assert published_lines, (
        f"bridge.set_voice должна логировать «published…» ПОСЛЕ publish; "
        f"получили infos={node.infos}"
    )
    assert "voice_id=alena" in publishing_lines[0]
    assert "voice_id=alena" in published_lines[0]
    assert "/avatar/set_voice" in publishing_lines[0]
    # «published» идёт ПОСЛЕ «publishing» — порядок критичен (если видна
    # только первая — publish завис/упал, и это явный сигнал проблемы).
    assert node.infos.index(publishing_lines[0]) < node.infos.index(published_lines[0]), (
        "«publishing» ОБЯЗАН появиться раньше «published» — иначе теряется "
        "смысл observability-фикса (см. ADR-0073 §3.3)"
    )


def test_set_voice_no_active_provider_returns_tts_unreachable():
    """Без provider_state — set_voice возвращает tts_unreachable, ничего не публикует."""
    bridge, svp, _ = _make_voice_picker_bridge()
    ok, _, reason, _ = bridge.set_voice("alena", None)
    assert ok is False
    assert reason == "tts_unreachable"
    assert svp.published == []


def test_publish_preview_voice_emits_json():
    """publish_preview_voice → JSON в preview_voice_pub с request_id/voice_id/text."""
    bridge, _, pvp = _make_voice_picker_bridge()
    bridge.on_provider_state_message(_string_msg(json.dumps({"provider": "yandex", "voice": "alena"})))
    bridge.publish_preview_voice("req-1", "alena", "Привет, оператор!")
    assert len(pvp.published) == 1
    parsed = json.loads(pvp.published[0])
    assert parsed["request_id"] == "req-1"
    assert parsed["voice_id"] == "alena"
    assert parsed["text"] == "Привет, оператор!"
    assert parsed["provider"] == "yandex"
    assert "ts_ms" in parsed


def test_publish_preview_voice_without_provider_still_emits():
    """preview_voice без provider_state (холодный старт) — provider="", но payload валиден."""
    bridge, _, pvp = _make_voice_picker_bridge()
    bridge.publish_preview_voice("req-x", "alena", "test")
    assert len(pvp.published) == 1
    parsed = json.loads(pvp.published[0])
    assert parsed["provider"] == ""
    assert parsed["request_id"] == "req-x"


# ── issue #2138 — регресс «set_voice всегда tts_unreachable» ──────────────
#
# До фикса ``QuestBridge.set_voice`` валидировал ``voice_id`` через
# компайл-тайм реестр ``rob_box_dialog_host.tts_voice_registry``. В образе
# ``rob-box-quest`` пакета нет (конвенция «пакет должен оставаться
# импортируемым без rob_box_voice»), и защищённый fallback возвращал
# ``[]`` → ``set_voice`` ВСЕГДА отдавал ``tts_unreachable`` при живом TTS.
#
# Фикс: валидация по latched-кэшу ``/voice/tts/voices``
# (``streams.voice_picker.pick_voice``). Тесты ниже фиксируют НОВЫЙ
# контракт — что ``quest_node.py`` НЕ зависит от ``tts_voice_registry``
# напрямую и НЕ требует его наличия в образе. Если кто-то снова
# потащит реестр в quest-узел (нарушая конвенцию импортируемости без
# rob_box_voice) — эти тесты укажут на регресс.
#
# Сама чистая логика валидации покрыта ``test_voice_picker.py`` —
# работает без rclpy/audio_common_msgs и на dev-env, и в Docker image.


def test_quest_node_does_not_import_tts_voice_registry():
    """Source-level регресс #2138: ``quest_node.py`` НЕ должен напрямую
    импортировать ``tts_voice_registry``.

    Парсим исходник AST-ом (работает на любом окружении). Если кто-то
    снова потащит реестр голосов прямо в quest-узел — образ
    ``rob-box-quest`` (без rob_box_voice) сломается с ``Restarting``
    loop на старте, как в регрессии PR #2105 (issue #2099).
    """
    import ast
    from pathlib import Path

    repo_root = Path(__file__).resolve().parents[4]  # test/unit/... → repo root
    quest_node_path = repo_root / "src" / "rob_box_quest" / "rob_box_quest" / "quest_node.py"
    assert quest_node_path.exists(), f"quest_node.py not found at {quest_node_path}"

    source = quest_node_path.read_text(encoding="utf-8")
    tree = ast.parse(source)

    bad_imports = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.ImportFrom):
            continue
        if node.module != "rob_box_dialog_host.tts_voice_registry":
            continue
        bad_imports.append(ast.dump(node))

    assert not bad_imports, (
        "quest_node.py НЕ должен импортировать rob_box_dialog_host.tts_voice_registry — "
        "пакет rob_box_voice отсутствует в образе rob-box-quest, и жёсткий/даже "
        "защищённый импорт — мёртвая ловушка. Валидация голосов теперь идёт по "
        "latched-кэшу /voice/tts/voices (см. streams.voice_picker.pick_voice, "
        "issue #2138 fix). Если ты вернул этот импорт — остановись и проверь "
        "issue #2138, прежде чем мёржить."
    )


def test_quest_node_does_not_define_voices_for_fallback():
    """Source-level регресс #2138: ``quest_node.py`` НЕ должен содержать
    собственный fallback ``_voices_for``.

    До фикса в файле был блок
    ``try: from rob_box_dialog_host.tts_voice_registry import voices_for as _voices_for
    except ImportError: def _voices_for(provider): return []``.
    Этот блок — корень #2138: на роботе fallback всегда возвращал ``[]``,
    и ``set_voice`` не пропускал ни одного голоса. После фикса валидация
    идёт через ``pick_voice`` (cache), и модуль ``quest_node`` ничем
    подобным не занимается.
    """
    import ast
    from pathlib import Path

    repo_root = Path(__file__).resolve().parents[4]
    quest_node_path = repo_root / "src" / "rob_box_quest" / "rob_box_quest" / "quest_node.py"
    source = quest_node_path.read_text(encoding="utf-8")
    tree = ast.parse(source)

    # Ищем любую ``def _voices_for(...)`` внутри модуля. Если она
    # появится — это регресс #2138.
    fallback_defs = []
    for node in ast.walk(tree):
        if (
            isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
            and node.name == "_voices_for"
        ):
            fallback_defs.append(ast.dump(node))

    assert not fallback_defs, (
        "quest_node.py не должен определять локальный fallback _voices_for — "
        "это путь к регрессу issue #2138. Валидация голоса теперь — "
        "streams.voice_picker.pick_voice по latched-кэшу /voice/tts/voices."
    )


def test_quest_node_uses_pick_voice_from_voice_picker_module():
    """Source-level регресс #2138: ``QuestBridge.set_voice`` обязан вызывать
    ``pick_voice`` из ``streams.voice_picker``.

    Без этого вызова нет фикса #2138 — кто-то может случайно откатить
    bridge на старый путь через ``_voices_for(provider)``. Тест находит
    метод ``set_voice`` и проверяет, что его тело содержит обращение к
    ``pick_voice``.
    """
    import ast
    from pathlib import Path

    repo_root = Path(__file__).resolve().parents[4]
    quest_node_path = repo_root / "src" / "rob_box_quest" / "rob_box_quest" / "quest_node.py"
    tree = ast.parse(quest_node_path.read_text(encoding="utf-8"))

    # Найти класс QuestBridge → метод set_voice → имена в его теле.
    set_voice_found = False
    uses_pick_voice = False
    for node in ast.walk(tree):
        if not isinstance(node, ast.ClassDef):
            continue
        if node.name != "QuestBridge":
            continue
        for item in node.body:
            if (
                isinstance(item, ast.FunctionDef)
                and item.name == "set_voice"
            ):
                set_voice_found = True
                for sub in ast.walk(item):
                    if isinstance(sub, ast.Name) and sub.id == "pick_voice":
                        uses_pick_voice = True
                    if isinstance(sub, ast.Attribute) and sub.attr == "pick_voice":
                        uses_pick_voice = True

    assert set_voice_found, "QuestBridge.set_voice не найден — структура файла изменилась?"
    assert uses_pick_voice, (
        "QuestBridge.set_voice обязан вызывать pick_voice (issue #2138 fix). "
        "Если ты это убрал — это регресс: set_voice снова ходит через "
        "реестр/кэш неверным путём и ломает выбор голоса на роботе."
    )


# ---------------------------------------------------------------------------
# relay_teleop_heartbeat — IDL-типизация (issue #2189, ADR-0028 §4.4 S10)
# ---------------------------------------------------------------------------
#
# До #2189 relay_teleop_heartbeat публиковал ``std_msgs/String`` с JSON-payload,
# а супервизор-арбитр был подписан на ``rob_box_supervisor_msgs/msg/
# TeleopHeartbeat`` — разные типы не соединяются, поэтому
# LockManager.heartbeat() ни разу не вызывался и dead-man 500 мс был
# фактически выключен. Эти тесты фиксируют, что:
# 1) relay шлёт объект-сообщение с полями ``client_id/ts_ms/seq`` (а не JSON
#    в ``.data`` как было);
# 2) тип соответствует IDL ``TeleopHeartbeat`` из rob_box_supervisor_msgs;
# 3) ``_heartbeat_pub=None`` — no-op (monitor-safe, ADR-0028 §4.5).


class _FakeTeleopHeartbeatMsg:
    """Минимальный fake IDL-объекта ``TeleopHeartbeat``.

    Поля ровно как в ``src/rob_box_supervisor_msgs/msg/TeleopHeartbeat.msg``
    (string client_id, uint64 ts_ms, uint32 seq) — этого достаточно для
    unit-теста моста, который формирует сообщение и публикует его.
    IDL-класс из ``rob_box_supervisor_msgs`` НЕ нужен: тест работает
    даже на dev-env без colcon build (тот же fail-safe, что и
    ``relay_teleop_heartbeat``).
    """

    def __init__(self) -> None:
        self.client_id: str = ""
        self.ts_ms: int = 0
        self.seq: int = 0


def _install_fake_teleop_heartbeat_module():
    """Подменить ``rob_box_supervisor_msgs.msg.TeleopHeartbeat`` на fake.

    Используется только в этом файле: возвращает модуль-fake, чтобы
    ``from rob_box_supervisor_msgs.msg import TeleopHeartbeat`` внутри
    ``relay_teleop_heartbeat`` отрезолвился в наш _FakeTeleopHeartbeatMsg.
    Возвращает модуль, чтобы тест мог его потом снять через ``sys.modules.pop``.
    """
    import sys as _sys

    fake_mod = type(_sys)("rob_box_supervisor_msgs.msg")
    fake_mod.TeleopHeartbeat = _FakeTeleopHeartbeatMsg
    _sys.modules["rob_box_supervisor_msgs.msg"] = fake_mod
    return fake_mod


def _make_bridge_with_heartbeat_pub():
    """Сконструировать QuestBridge + отдельный ``heartbeat_pub``.

    Возвращает ``(bridge, heartbeat_pub)``, где ``heartbeat_pub`` —
    переданный в конструктор mock (НЕ ``bridge._heartbeat_pub``, потому
    что он всегда равен переданному, но в тесте мы хотим ссылку).
    """
    pytest.importorskip(
        "geometry_msgs",
        reason="QuestBridge требует rclpy/geometry_msgs (только в Docker image)",
    )
    from rob_box_quest.quest_node import QuestBridge

    node = _MockNode()
    hb_pub = _MockPublisher()
    bridge = QuestBridge(
        node=node,
        cmd_vel_quest_pub=_MockPublisher(),
        cmd_vel_emergency_pub=_MockPublisher(),
        heartbeat_pub=hb_pub,
    )
    return bridge, hb_pub


def test_relay_teleop_heartbeat_publishes_idl_message_not_json_string():
    """Relay публикует объект-IDL с полями, а не JSON в std_msgs/String.

    Это корень issue #2189: до фикса шлёл ``std_msgs/String`` с
    ``data=json.dumps({...})``. В ROS2 подписчик на ``TeleopHeartbeat``
    такое сообщение не примет — типы не совпадают, поэтому
    LockManager.heartbeat не вызывался и dead-man 500 мс был выключен.
    """
    fake_mod = _install_fake_teleop_heartbeat_module()
    try:
        bridge, hb_pub = _make_bridge_with_heartbeat_pub()
        bridge.relay_teleop_heartbeat(client_id="quest:abc-uuid", ts_ms=12345, seq=7)

        assert len(hb_pub.published) == 1, "relay должен опубликовать ровно 1 сообщение"
        msg = hb_pub.published[0]

        # 1. НЕ std_msgs/String с JSON-строкой в .data — это была старая
        #    (сломанная) ветка до issue #2189.
        assert not hasattr(msg, "data") or not isinstance(
            getattr(msg, "data", None), str
        ), (
            "relay_teleop_heartbeat вернул std_msgs.String/.data=JSON — это "
            "старая (сломанная) ветка до issue #2189. ROS2-подписчик на "
            "TeleopHeartbeat не получит такое сообщение и dead-man 500 мс "
            "останется выключенным."
        )

        # 2. Поля соответствуют IDL TeleopHeartbeat (.msg):
        #    string client_id / uint64 ts_ms / uint32 seq.
        assert getattr(msg, "client_id", None) == "quest:abc-uuid", (
            f"client_id в сообщении = {getattr(msg, 'client_id', None)!r}, "
            "ожидалось 'quest:abc-uuid'"
        )
        assert int(getattr(msg, "ts_ms", -1)) == 12345
        assert int(getattr(msg, "seq", -1)) == 7
    finally:
        import sys as _sys

        _sys.modules.pop("rob_box_supervisor_msgs.msg", None)


def test_relay_teleop_heartbeat_none_publisher_is_noop():
    """``_heartbeat_pub=None`` → relay no-op (monitor-safe, ADR-0028 §4.5)."""
    pytest.importorskip(
        "geometry_msgs",
        reason="QuestBridge требует rclpy/geometry_msgs (только в Docker image)",
    )
    from rob_box_quest.quest_node import QuestBridge

    bridge = QuestBridge(
        node=_MockNode(),
        cmd_vel_quest_pub=_MockPublisher(),
        cmd_vel_emergency_pub=_MockPublisher(),
        heartbeat_pub=None,  # IDL не собран / тест без rclpy
    )
    # Не должно быть исключений и предупреждений.
    bridge.relay_teleop_heartbeat(client_id="quest:x", ts_ms=0, seq=1)


def test_relay_teleop_heartbeat_publishes_one_message_per_call():
    """Каждый вызов relay → ровно 1 publish (без спама, как publish_emergency)."""
    fake_mod = _install_fake_teleop_heartbeat_module()
    try:
        bridge, hb_pub = _make_bridge_with_heartbeat_pub()
        for i in range(20):
            bridge.relay_teleop_heartbeat(client_id="quest:uuid", ts_ms=i, seq=i)
        assert len(hb_pub.published) == 20, (
            f"Ожидалось 20 публикаций (по одной на вызов), получили {len(hb_pub.published)} — "
            "есть антиспам-логика, которой быть не должно (ADR-0028 §4.4: 'Не слать heartbeat на автомате' "
            "регулируется на стороне ws_server, а НЕ relay-а)."
        )
        # seq монотонный, ts_ms — клиентские метки.
        seqs = [m.seq for m in hb_pub.published]
        assert seqs == list(range(20)), "seq должно расти на 1 каждый вызов"
    finally:
        import sys as _sys

        _sys.modules.pop("rob_box_supervisor_msgs.msg", None)


# issue #5827 (ядро 0.7.84): голос ТАРС и голос личности раздельно — голос ТАРС из provider_state, агент в запросе.
_VOICES_5827 = {
    "provider": "yandex",
    "voice": "alena",
    "default_voice": "anton",
    "voices": [{"voice_id": "alena"}, {"voice_id": "filipp"}],
    "ts": 1.0,
}


def test_bridge_takes_operator_voice_from_provider_state_and_sends_agent() -> None:
    bridge, svp, _ = _make_voice_picker_bridge()
    bridge.on_provider_state_message(_string_msg(json.dumps({"provider": "yandex", "voice": "alena"})))
    bridge.on_voices_message(_string_msg(json.dumps(_VOICES_5827)))
    assert "operator_voice" not in bridge.list_voices_snapshot()
    bridge.on_provider_state_message(
        _string_msg(json.dumps({"provider": "yandex", "voice": "alena", "operator_voice": None}))
    )
    assert bridge.list_voices_snapshot()["operator_voice"] == ""
    bridge.on_provider_state_message(
        _string_msg(json.dumps({"provider": "yandex", "voice": "alena", "operator_voice": "filipp"}))
    )
    assert bridge.list_voices_snapshot()["operator_voice"] == "filipp"
    ok, applied, reason, _ = bridge.set_voice("filipp", None, "operator")
    assert (ok, applied, reason) == (True, "filipp", None)
    assert json.loads(svp.published[-1])["agent"] == "operator"
    bridge.set_voice("alena", None)
    assert "agent" not in json.loads(svp.published[-1])


def test_bridge_active_voice_is_robot_voice_after_tars_reply() -> None:
    """После реплики ТАРС своим голосом ``provider_state.voice`` — голос ТАРС: личности консоль берёт ``robot_voice``."""
    bridge, _svp, _ = _make_voice_picker_bridge()
    bridge.on_voices_message(_string_msg(json.dumps(_VOICES_5827)))
    bridge.on_provider_state_message(
        _string_msg(
            json.dumps(
                {
                    "provider": "yandex",
                    "voice": "filipp",
                    "robot_voice": "alena",
                    "operator_voice": "filipp",
                    "reason": "synthesis_ok",
                }
            )
        )
    )
    snapshot = bridge.list_voices_snapshot()
    assert snapshot["active_voice"] == "alena"
    assert snapshot["operator_voice"] == "filipp"


def test_bridge_knows_agent_voices_from_latched_voices_after_restart() -> None:
    """Перезапуск консоли: ``provider_state`` не защёлкнута, голоса агентов — из защёлкнутой ``/voice/tts/voices``."""
    bridge, _svp, _ = _make_voice_picker_bridge()
    bridge.on_voices_message(
        _string_msg(json.dumps({**_VOICES_5827, "robot_voice": "alena", "operator_voice": "filipp", "voice": "filipp"}))
    )
    snapshot = bridge.list_voices_snapshot()
    assert snapshot["active_voice"] == "alena"
    assert snapshot["operator_voice"] == "filipp"
    # Старый робот: в списке ключа нет — знание из provider_state не стирается.
    bridge.on_voices_message(_string_msg(json.dumps(_VOICES_5827)))
    assert bridge.list_voices_snapshot()["operator_voice"] == "filipp"
