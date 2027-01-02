"""face_node — the robot's procedural LED face in real time (ADR-0150 §5.5, PR-3a #3689).

Runs in the ``led-matrix`` container on Vision Pi next to the compositor
(decision В14): frames never cross Zenoh. A 25 Hz timer asks ``FaceDirector``
for a frame and publishes the panels that changed to ``/panel_image`` as ONE
``sensor_msgs/Image`` per frame (rgb8, ``frame_id`` = logical groups joined by comma), one publisher.

Inputs: ``/voice/speech/envelope`` (mouth by the real voice) + ``/voice/speech/event``
(«speaking» while a reply sounds; ``cancelled`` shuts the mouth), ``/audio/direction`` +
``/audio/vad`` (look at the speaker), ``/vision/hailo/events`` (a face in front of the camera: look at it),
``/avatar/head_pose`` (the operator's head in the helmet leads the eyes),
``/voice/music/state`` (music scenes by tempo), ``/voice/music/levels`` (bars of the equaliser: eight bands of the sound),
``/voice/expression/request`` (``ExpressionRequest``; answered with ``ExpressionEvent{executor=face}``),
``/cmd_vel`` (turn signals / brake light; topic = parameter ``cmd_vel_topic``), ``/battery_state``
(low battery / charging), ``~/scene`` (debug: ``name`` or ``name:seconds``). No voice owner for
``voice_timeout_s`` (no messages, no voice publishers in
the graph) -> ``sleep``; it is back -> ``wakeup`` -> idle. Nobody in a real frame and no utterance for
``SOCIAL_SLEEP_AFTER_S`` (10 min, #3780 C), and the music is off -> the same ``sleep``; a face in two frames in a
row or an utterance -> a short ``wakeup``, then the ordinary face. Waking does not speak.
"""
from __future__ import annotations

import math
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rob_box_dialog_msgs.msg import (
    ExpressionEvent, ExpressionRequest, SessionState, SpeechEnvelope, SpeechEvent, Utterance,
)
try:
    from rob_box_perception_msgs.msg import VisionEvent
except ImportError:  # образ без сообщений зрения: лицо в кадре не будит, пустой кадр (String) всё ещё спит
    VisionEvent = None
from geometry_msgs.msg import Twist, Vector3
from sensor_msgs.msg import BatteryState, Image
from std_msgs.msg import Bool, Int32, String, UInt8MultiArray

from rob_box_dialog import expression, face_scene
from rob_box_dialog.knowledge import FACE_SCENE_CANCEL_SCENES as CANCEL_SCENES

from .face.face import FPS, IDLE_MA, SCENE_LIT_LIMIT_MA, to_wire, wire_ma
from .face.layout import GROUP_OF, GROUP_SIZE
from .outside import battery_percent
from .face_director import FaceDirector, GazeTrack, parse_animation_request
from .face_watch import FRONT_CAMERA, left_of_nose

VOICE_OWNER_TOPIC = '/voice/speech/event'
#: Реплика человека (не чат): «кто-то обратился». Чат робота не будит.
UTTERANCE_TOPIC = '/voice/stt/utterance'
#: Кадр зрения (#3780 C). Детекции будят; «пусто» — отдельный топик, не контекст Личности.
FRAME_TOPIC = '/vision/hailo/events'
FRAME_CLEAR_TOPIC = '/vision/frame_clear'
#: Кто в кадре считается человеком. Выдумка заглушки (``stub``) — не человек.
PRESENCE_TYPES = ('person', 'face')
#: Publishers in the graph that mean «voice-assistant is up» (tts_node, audio_node).
VOICE_PRESENCE_TOPICS = (VOICE_OWNER_TOPIC, '/audio/direction')
#: Азимут собеседника из ``/dialog/session`` (ADR-0150 §7.5, #3695) держит взгляд столько секунд: сырой DOA
#: (``/audio/direction``) в это время взгляд не уводит — собеседник важнее последнего звука в комнате.
SPEAKER_GAZE_HOLD_S = 4.0
#: Голова оператора в шлеме от консоли: углы вокруг осей корпуса, рад (REP-103: ``z`` — влево, ``y`` — вниз).
HEAD_TOPIC = '/avatar/head_pose'
#: ``ExpressionEvent.reason``, когда лицо в тишине не принимает рефлекс стадии (как у кольца и звука).
SILENCED_REASON = 'silenced'


#: Раз в столько секунд кадр уходит целиком, даже если не менялся: композитор мог перезапуститься (#3733).
FULL_REFRESH_S = 1.0


class PanelPublisher:
    """Frame -> ONE ``Image`` per frame holding the panels that changed (all of them once a second).

    ``frame_id`` = logical groups joined by comma, ``data`` = their images back to back, ``width`` = pixel count,
    ``height`` = 1 (ros2leds compositor multi-group frame). Nothing changed -> nothing published (#3733)."""

    def __init__(self, node: Node, full_refresh_s: float = FULL_REFRESH_S) -> None:
        self._node = node
        self._pub = node.create_publisher(Image, '/panel_image', 10)
        self._last: dict = {}
        self._full_refresh_s = full_refresh_s
        self._full_at = 0.0
        #: panels sent / messages published (a frame is one message)
        self.sent = 0
        self.messages = 0
        #: strip current of the last frame (``wire_ma``); recounted only when a panel changed (#3733)
        self.ma = IDLE_MA

    def publish(self, frame, now: float) -> float:
        """Publish the changed panels as one message; returns the strip current of the frame (mA)."""
        full = now - self._full_at >= self._full_refresh_s
        if full:
            self._full_at = now
        wires, changed = [], False
        groups, chunks, pixels = [], [], 0
        for panel, arr in frame.panels().items():
            group = GROUP_OF[panel]
            wire = to_wire(arr)
            wires.append(wire)
            data = wire.tobytes()
            same = self._last.get(group) == data
            changed = changed or not same
            if not full and same:
                continue
            self._last[group] = data
            w, h = GROUP_SIZE[group]
            groups.append(group)
            chunks.append(data)
            pixels += w * h
        if groups:
            msg = Image()
            msg.header.stamp, msg.header.frame_id = self._node.get_clock().now().to_msg(), ','.join(groups)
            # One group: no comma in frame_id, so the compositor takes its per-group path and wants the group's own
            # width x height (a 125x1 / 64x1 strip is dropped there with «Image size ... doesn't match group», #4584).
            # Several groups: ``width`` = pixel count, ``height`` = 1 (multi-group frame).
            width, height = GROUP_SIZE[groups[0]] if len(groups) == 1 else (pixels, 1)
            msg.width, msg.height, msg.encoding, msg.is_bigendian, msg.step = width, height, 'rgb8', 0, width * 3
            msg.data = b''.join(chunks)
            self._pub.publish(msg)
            self.sent += len(groups)
            self.messages += 1
        if changed:
            self.ma = wire_ma(wires)
        return self.ma


class FaceNode(Node):
    def __init__(self) -> None:
        super().__init__('face_node')
        p = {
            'fps': float(FPS), 'voice_fps': 2.0 * FPS, 'lead_ms': 60.0, 'thinking_design': 'thinking_teeth',
            'idle_bored_every_s': 60.0, 'voice_timeout_s': 7.0, 'test_pattern': False,
            'doa_front_deg': 0.0, 'doa_ccw': True, 'rear_theme': 'default', 'metrics_period_s': 10.0,
            'cmd_vel_topic': '/cmd_vel', 'battery_topic': '/battery_state', 'battery_percent_scale': 100.0,
            'tz_offset_h': 3.0,
            # Темы вайба от обстановки (#6099): ночь, сезон, компания, разговор, музыка; false — лицо без них.
            'vibe_themes': True,
        }
        for name, default in p.items():
            self.declare_parameter(name, default)
        g = {name: self.get_parameter(name).value for name in p}
        self.director = FaceDirector(
            time.time(), thinking_design=g['thinking_design'],
            idle_bored_every_s=g['idle_bored_every_s'], voice_timeout_s=g['voice_timeout_s'],
            rear_theme=g['rear_theme'], test_pattern=g['test_pattern'],
            gaze=GazeTrack(front_deg=g['doa_front_deg'], ccw=g['doa_ccw']), tz_offset_h=g['tz_offset_h'],
            themes=bool(g['vibe_themes']), lead_s=g['lead_ms'] / 1000.0)
        self._battery_scale = g['battery_percent_scale']
        self.panels = PanelPublisher(self)
        self._event_pub = self.create_publisher(ExpressionEvent, '/voice/expression/event', 10)
        self._graph_present: Optional[bool] = None
        #: слот оттенка, уже показанный в строке смены ключа; повтор строку не плодит (#5143)
        self._logged_tint: Optional[str] = None
        #: Кадр зрения, чьих людей сейчас считаем (метка времени детекций), и сколько их в нём (#6099: компания).
        self._people_stamp: Optional[tuple] = None
        self._people_count = 0
        self._subscribe(g['cmd_vel_topic'], g['battery_topic'])
        self._metrics_period = g['metrics_period_s']
        self._reset_metrics(time.time())
        #: спокойному лицу — каждый такой тик таймера, голосу — все
        self._calm_every = max(1, round(g['voice_fps'] / g['fps']))
        self._ticks = 0
        self.create_timer(1.0 / (g['fps'] * self._calm_every), self._on_tick)
        self.create_timer(1.0, self._check_voice_owner)
        self.get_logger().info(
            f"face_node: {g['fps']:.0f} fps, {g['fps'] * self._calm_every:.0f} with a voice, "
            f"{g['lead_ms']:.0f} ms ahead of the sound, thinking={g['thinking_design']}, "
            f"test_pattern={g['test_pattern']}, voice_timeout={g['voice_timeout_s']:.0f}s")

    def _subscribe(self, cmd_vel_topic: str, battery_topic: str) -> None:
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(SpeechEnvelope, '/voice/speech/envelope', self._on_envelope, 10)
        self.create_subscription(SpeechEvent, VOICE_OWNER_TOPIC, self._on_speech_event, 10)
        self.create_subscription(Int32, '/audio/direction', self._on_direction, 10)
        self.create_subscription(SessionState, '/dialog/session', self._on_session, latched)
        self.create_subscription(Vector3, HEAD_TOPIC, self._on_head,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Bool, '/audio/vad', self._on_vad, 10)
        self.create_subscription(String, '/voice/music/state', self._on_music_state, latched)
        self.create_subscription(UInt8MultiArray, '/voice/music/levels', self._on_music_levels, 10)
        self.create_subscription(ExpressionRequest, '/voice/expression/request', self._on_expression, 10)
        self.create_subscription(String, '~/scene', self._on_scene_debug, 10)
        self.create_subscription(Twist, cmd_vel_topic, self._on_cmd_vel, 10)
        self.create_subscription(BatteryState, battery_topic, self._on_battery, 10)
        self.create_subscription(Utterance, UTTERANCE_TOPIC, self._on_utterance, 10)
        self.create_subscription(String, FRAME_CLEAR_TOPIC, self._on_frame_clear, 10)
        if VisionEvent is not None:
            self.create_subscription(VisionEvent, FRAME_TOPIC, self._on_frame_event, 10)

    # -- inputs ---------------------------------------------------------------
    def _on_envelope(self, msg) -> None:
        t0 = msg.t0.sec + msg.t0.nanosec * 1e-9
        self.director.on_envelope(msg.speech_id, t0, msg.frame_ms, msg.levels, msg.vowel_hint, time.time())

    def _on_speech_event(self, msg) -> None:
        self.director.on_speech_event(msg, time.time())

    def _on_direction(self, msg) -> None:
        now = time.time()
        self.director.voice_seen(now)
        if now - getattr(self, '_speaker_gaze_at', -math.inf) >= SPEAKER_GAZE_HOLD_S:
            self.director.gaze.on_direction(float(msg.data), now)

    def _on_session(self, msg) -> None:
        """Собеседник хода с азимутом его фразы (``SessionState.speaker_azimuth_deg``) — взгляд на него."""
        silenced = expression.session_silence(msg)
        if silenced is not None and self.director.set_silenced(silenced):
            self.get_logger().info(f'тишина: {"рот заклеен" if silenced else "лицо снова живое"}')
        azimuth = float(msg.speaker_azimuth_deg)
        if math.isfinite(azimuth):
            now = time.time()
            self._speaker_gaze_at = now
            self.director.gaze.look_at(azimuth, now)

    def _on_head(self, msg) -> None:
        left, down = math.degrees(msg.z), math.degrees(msg.y)
        if math.isfinite(left) and math.isfinite(down):
            self.director.on_head(left, -down, time.time())

    def _on_vad(self, msg) -> None:
        self.director.gaze.on_vad(bool(msg.data), time.time())

    def _on_utterance(self, msg) -> None:
        """Реплика с микрофона — кто-то обратился (и ход разговора для темы). Чат и пустой текст не будят."""
        if msg.source == Utterance.SOURCE_RESPEAKER and (msg.text or '').strip():
            self.director.note_utterance(time.time())

    def _on_frame_clear(self, msg) -> None:
        """Факт «кадр пуст» (/vision/frame_clear). Не детекция и не выдумка."""
        self.director.note_frame(True, time.time())

    def _on_frame_event(self, msg) -> None:
        """Лицо или человек в кадре будит. Выдумка заглушки кадр не заполняет. На лицо робот и смотрит (:mod:`.face_watch`).

        Людей одного кадра (одна метка времени детекций ``person``) считаем для темы компании (#6099)."""
        if msg.event_type in PRESENCE_TYPES and msg.source_camera != 'stub' and msg.event_type != 'stub':
            now = time.time()
            self.director.note_frame(False, now)
            stamp = (getattr(msg.stamp, 'sec', 0), getattr(msg.stamp, 'nanosec', 0))
            if msg.event_type == 'face' and msg.source_camera == FRONT_CAMERA and msg.bbox_w > 0.0:
                self.director.gaze.faces.see(left_of_nose(msg.bbox_cx), msg.bbox_w, stamp, now)
            if msg.event_type == 'person':
                if stamp != self._people_stamp:
                    self._people_stamp, self._people_count = stamp, 0
                self._people_count += 1
                self.director.note_people(self._people_count, now)

    def _on_music_state(self, msg) -> None:
        if not self.director.on_music_state(msg.data, time.time()):
            self.get_logger().warning(f'/voice/music/state: не JSON-снимок плеера: {msg.data[:120]!r}')

    def _on_music_levels(self, msg) -> None:
        self.director.on_music_levels(msg.data, time.time())

    def _on_cmd_vel(self, msg) -> None:
        self.director.on_cmd_vel(msg.linear.x, msg.angular.z, time.time())

    def _on_battery(self, msg) -> None:
        pct = battery_percent(float(msg.percentage), self._battery_scale)
        self.director.on_battery(pct, int(msg.power_supply_status), time.time())

    def _on_scene_debug(self, msg) -> None:
        name, seconds = parse_animation_request(msg.data)
        self._show(name, seconds)

    def _on_expression(self, msg) -> None:
        """ExpressionRequest -> scene; the answer is an ``ExpressionEvent`` (started | skipped{reason}).

        ``face_json`` (LLM scene, §5.5.9): valid -> overlay over the reflex for ``duration_s``; invalid -> dropped,
        the rest of the request still runs, ``skipped{invalid_face}``. A failed/silenced reflex takes the overlay off.
        """
        if self.director.silenced and (msg.emotion or msg.gesture or msg.face_json):
            # #3984: в тишине рефлекс стадии не меняет лицо - рот заклеен; честный ответ, а не молчаливый пропуск
            self._answer(msg.turn_id, False, SILENCED_REASON)
            return
        if msg.emotion in CANCEL_SCENES and self.director.clear_face():
            self.get_logger().info(f'сцена LLM снята рефлексом «{msg.emotion}»')
        name = msg.gesture or msg.emotion
        if msg.face_json:
            self._face_scene(msg, answer=not name)
        if name:
            scene = self._show(name, msg.ttl_ms / 1000.0 if msg.ttl_ms else None)
            self._answer(msg.turn_id, scene is not None, '' if scene else 'unknown_scene')

    def _face_scene(self, msg, answer: bool) -> None:
        """Start the LLM scene of a request; invalid -> ``skipped{invalid_face}``; ``answer``: report ``started`` too."""
        face, why = face_scene.validate(msg.face_json)
        if face is None:
            self.get_logger().warning(f'face_json отброшен ({why}): {msg.face_json[:160]!r}')
            self._answer(msg.turn_id, False, face_scene.INVALID_REASON)
            return
        seconds = expression.show_seconds() if face.duration_s is None else face.duration_s  # без времени - умолчание #4089
        self.director.apply_face(face.slots(), seconds, time.time())
        self.get_logger().info(f'сцена LLM: {face.slots()} на {seconds:g} с')
        if answer:
            self._answer(msg.turn_id, True, '')

    def _answer(self, turn_id: str, started: bool, reason: str) -> None:
        ev = ExpressionEvent()
        ev.executor, ev.turn_id, ev.reason = 'face', turn_id, reason
        ev.kind = ExpressionEvent.KIND_STARTED if started else ExpressionEvent.KIND_SKIPPED
        self._event_pub.publish(ev)

    def _show(self, name: str, seconds) -> Optional[str]:
        scene = self.director.request(name, seconds, time.time())
        if scene is None:
            self.get_logger().warning(f'сцены «{name}» нет — запрос не исполнен')
        else:
            self.get_logger().info(f'сцена по запросу: {name} -> {scene} ({seconds or "по умолчанию"} с)')
        return scene

    def _check_voice_owner(self) -> None:
        counts = {t: self.count_publishers(t) for t in VOICE_PRESENCE_TOPICS}
        present = any(counts.values())
        if present:
            self.director.voice_seen(time.time())
        if present != self._graph_present:
            self._graph_present = present
            self.get_logger().info(f'голосовой стек в графе: {"есть" if present else "нет"} {counts}')

    # -- output ---------------------------------------------------------------
    def _on_tick(self) -> None:
        """Губы быстрее всего остального на лице: пока звучит голос, кадр на каждый тик, иначе — реже."""
        self._ticks += 1
        if self.director.voiced or self._ticks % self._calm_every == 0:
            self._on_frame()

    def _on_frame(self) -> None:
        now = time.time()
        t0 = time.perf_counter()
        prev = self.director.key
        frame = self.director.tick(now)
        ma = self.panels.publish(frame, now)
        ms = (time.perf_counter() - t0) * 1000.0
        if self.director.key != prev:
            self._log_face(prev)
        self._frames += 1
        self._render_ms = max(self._render_ms, ms)
        self._render_sum += ms
        self._peak_ma = max(self._peak_ma, ma)
        if now - self._metrics_at >= self._metrics_period:
            self._log_metrics(now)

    def _log_face(self, prev: str) -> None:
        """Смена ключа. Оттенок — слот из ``choose()``, только если он сам изменился; импульс — если он пошёл."""
        cur = self.director._cur
        slot = cur[2].tint_slot if cur is not None else None
        line = f'лицо: {prev or "—"} -> {self.director.key}'
        if slot != self._logged_tint:
            self._logged_tint = slot
            if slot:
                line += f', оттенок: {slot}'
        if self.director._pulse:
            line += f', импульс: {self.director._pulse}'
        self.get_logger().info(line)

    def _reset_metrics(self, now: float) -> None:
        self._metrics_at, self._frames, self._render_ms, self._render_sum, self._peak_ma = now, 0, 0.0, 0.0, 0.0
        self._sent_at, self._msgs_at = self.panels.sent, self.panels.messages

    def _log_metrics(self, now: float) -> None:
        dt = now - self._metrics_at
        n = max(1, self._frames)
        line = (f'face.metrics scene={self.director.key} fps={self._frames / dt:.1f} '
                f'render_ms_avg={self._render_sum / n:.2f} render_ms_max={self._render_ms:.2f} '
                f'panels_per_s={(self.panels.sent - self._sent_at) / dt:.1f} '
                f'msgs_per_s={(self.panels.messages - self._msgs_at) / dt:.1f} face.peak_ma={self._peak_ma:.0f}')
        # Важность — двумя строками вызова: rclpy помнит её за местом вызова и на смену бросает ValueError.
        if self._peak_ma - IDLE_MA > SCENE_LIT_LIMIT_MA:
            self.get_logger().warning(line)
        else:
            self.get_logger().info(line)
        self._reset_metrics(now)


#: Причина отказа rcl, когда контекст уже закрыл обработчик SIGINT (``RCL_RET_ALREADY_SHUTDOWN``) - как в
#: ``rob_box_mcp_tools.ros_exit`` (в образе led-matrix пакета инструментов нет).
ALREADY_SHUT_DOWN = "rcl_shutdown already called"


def shutdown_rclpy(ros=rclpy) -> None:
    """Закрыть контекст rclpy, если его ещё не закрыл обработчик SIGINT. ``if rclpy.ok(): rclpy.shutdown()`` гонку не
    закрывает: на ``ok()`` контекст жив, к ``shutdown()`` его закрыл поток обработчика (rmw_zenoh закрывает сессию не
    мгновенно) - журнал робота на каждой выкатке, 16.12.2026 22:18Z и 17.12 00:34:49Z: ``RCLError: failed to shutdown:
    rcl_shutdown already called``, «process has died … exit code 1» (тот же разбег, что у голоса, #6050)."""
    try:
        ros.try_shutdown()
    except Exception as exc:  # noqa: BLE001 - тип RCLError лежит в приватном rclpy._rclpy_pybind11
        if ALREADY_SHUT_DOWN not in str(exc):
            raise


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FaceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy()


if __name__ == '__main__':
    main()
