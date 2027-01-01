"""face_node: panels on /panel_image (one publisher, one Image per frame, frame_id = changed groups)."""

from __future__ import annotations

import types

import pytest

from rob_box_animations.face.layout import GROUP_SIZE
from rob_box_animations.face.scene import FaceContext, Scene
from rob_box_animations.face.states import SCENES
from rob_box_animations.face_node import FULL_REFRESH_S, PanelPublisher


class _FakeNode:
    def __init__(self):
        self.pubs = []

    def create_publisher(self, msg_type, topic, qos):
        pub = types.SimpleNamespace(topic=topic, sent=[])
        pub.publish = pub.sent.append
        self.pubs.append(pub)
        return pub

    def get_clock(self):
        try:    # real sensor_msgs/Image (CI) insists on builtin_interfaces/Time
            from builtin_interfaces.msg import Time
        except ImportError:
            Time = type(None)
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=Time))


def _groups_of(msg):
    return msg.header.frame_id.split(',')


def test_one_publisher_one_message_per_frame_then_only_changes():
    node = _FakeNode()
    panels = PanelPublisher(node, full_refresh_s=1.0)
    scene = Scene(SCENES['sleep'])
    panels.publish(scene.frame(0.0), 100.0)
    assert [p.topic for p in node.pubs] == ['/panel_image']
    sent = node.pubs[0].sent
    assert len(sent) == 1                                # the whole first frame is ONE message
    (m,) = sent
    assert sorted(_groups_of(m)) == sorted(GROUP_SIZE)
    pixels = sum(w * h for w, h in GROUP_SIZE.values())
    assert (m.width, m.height, m.encoding, m.step, len(m.data)) == (pixels, 1, 'rgb8', pixels * 3, pixels * 3)
    panels.publish(scene.frame(0.0), 100.04)            # same picture -> nothing sent
    assert len(sent) == 1
    panels.publish(scene.frame(0.0), 101.1)             # once a second everything again
    assert len(sent) == 2 and sorted(_groups_of(sent[1])) == sorted(GROUP_SIZE)


def test_single_group_frame_keeps_the_groups_own_shape_for_the_compositor_per_group_path():
    """#4584: frame_id without a comma is read by the compositor as ONE group of its own width x height.
    A 125x1 strip for main_display or 64x1 for a wheel was dropped with «Image size ... doesn't match group»
    (20236 times in 3 h on the Vision Pi)."""
    frame = Scene(SCENES['music_shades']).frame(0.3, FaceContext(bpm=118))
    for panel, arr in frame.panels().items():
        node = _FakeNode()
        panels = PanelPublisher(node)
        panels.publish(types.SimpleNamespace(panels=lambda panel=panel, arr=arr: {panel: arr}), 100.0)
        (m,) = node.pubs[0].sent
        (group,) = _groups_of(m)
        w, h = GROUP_SIZE[group]
        assert (m.width, m.height, m.step, len(m.data)) == (w, h, w * 3, w * h * 3), group


def test_message_data_is_the_groups_wire_images_back_to_back():
    from rob_box_animations.face.face import to_wire
    from rob_box_animations.face.layout import GROUP_OF
    node = _FakeNode()
    panels = PanelPublisher(node)
    frame = Scene(SCENES['music_shades']).frame(0.3, FaceContext(bpm=118))
    panels.publish(frame, 100.0)
    (m,) = node.pubs[0].sent
    want = {GROUP_OF[p]: to_wire(a).tobytes() for p, a in frame.panels().items()}
    off = 0
    for g in _groups_of(m):
        n = GROUP_SIZE[g][0] * GROUP_SIZE[g][1] * 3
        assert bytes(m.data[off:off + n]) == want[g], g
        off += n
    assert off == len(m.data)


def test_static_scene_publishes_nothing_after_the_first_frame():
    """#3733: a still face costs only the first frame and the slow pulse; 10 s at 25 fps."""
    node = _FakeNode()
    panels = PanelPublisher(node)
    frame = Scene(SCENES['sleep']).frame(0.0)
    for i in range(250):
        panels.publish(frame, 100.0 + i / 25.0)
    seconds = 250 / 25.0
    assert len(node.pubs[0].sent) <= 1 + seconds / FULL_REFRESH_S     # first frame + one pulse per period


def test_animated_scene_is_one_message_per_frame():
    node = _FakeNode()
    panels = PanelPublisher(node, full_refresh_s=1e9)
    scene = Scene(SCENES['music_shades'])
    ctx = FaceContext(bpm=118)
    first = scene.frame(0.0, ctx)
    panels.publish(first, 100.0)
    before = len(node.pubs[0].sent)
    changed, prev = 0, first
    for i in range(1, 51):
        f = scene.frame(i / 25.0, ctx)
        panels.publish(f, 100.0 + i / 25.0)
        changed += any(a.tobytes() != b.tobytes() for a, b in zip(f.panels().values(), prev.panels().values()))
        prev = f
    assert changed > 0
    assert len(node.pubs[0].sent) - before == changed    # one message per changed frame, none for a repeat
    assert panels.messages == len(node.pubs[0].sent)


def test_node_wires_inputs_and_timers():
    from rclpy.node import Node
    if Node.__name__ != '_Node':
        pytest.skip('real rclpy installed: node wiring needs a ROS context')
    from rob_box_animations.face_node import FaceNode
    node = FaceNode()
    topics = {t for t, _ in node.subscriptions}
    assert {'/voice/speech/envelope', '/voice/speech/event', '/audio/direction',
            '/audio/vad', '/voice/music/state', '/voice/expression/request',
            '~/scene', '/voice/stt/utterance', '/vision/hailo/events', '/vision/frame_clear'} <= topics
    assert '/voice/animation/request' not in topics     # ADR-0150 PR-3b: v1-топик снят, лицо слушает ExpressionRequest
    assert '/voice/tts/state' not in topics             # PR-15 15-0b: «говорит» — по SpeechEvent
    assert sorted(p for p, _ in node.timers) == [0.02, 1.0]


def test_speech_event_through_the_subscription_makes_the_face_talk_and_cancel_shuts_it():
    """PR-15 15-0b (#3711): лицо говорит, пока звучит реплика (SpeechEvent started ... finished); cancelled — рот
    закрыт сразу. Событие идёт через ту же подписку /voice/speech/event, что на роботе."""
    import time

    from rob_box_core.msg_stub import build_dialog_msgs_module

    speech_event = build_dialog_msgs_module().SpeechEvent
    node = _face_node()
    on_event = dict(node.subscriptions)['/voice/speech/event']
    now = time.time()
    node.director.voice_seen(now)
    node.director._wake_until = now                      # wakeup start-up scene is over
    on_event(speech_event(kind=speech_event.KIND_STARTED, speech_id='s1', agent='personality'))
    assert node.director.choose(time.time())[0] == 'talk'
    on_event(speech_event(kind=speech_event.KIND_CANCELLED, speech_id='s1', agent='personality'))
    assert not node.director.speaking(time.time())


def _expression(**fields):
    base = dict(turn_id='t1', epoch=1, agent='personality', emotion='', gesture='', earcon='', ttl_ms=0, face_json='')
    return types.SimpleNamespace(**{**base, **fields})


def _face_node():
    from rclpy.node import Node
    if Node.__name__ != '_Node':
        pytest.skip('real rclpy installed: node wiring needs a ROS context')
    from rob_box_animations.face_node import FaceNode
    return FaceNode()


def test_a_voice_gets_every_tick_of_the_timer_and_a_calm_face_every_other():
    """29.12.2026: губы на 25 к/с — ступенька в 40 мс, это целый звук; покою хватает прежнего."""
    import time

    node = _face_node()
    ticks = dict((round(period, 3), callback) for period, callback in node.timers)[0.02]
    now = time.time()
    node.director.voice_seen(now)
    node.director._wake_until = now
    drawn = []
    node.panels.publish = lambda frame, at: drawn.append(at) or 0.0
    for _ in range(20):
        ticks()
    assert len(drawn) == 10 and node.director.key == 'idle_stare'
    node.director.on_envelope('s1', time.time(), 40, [0.5] * 250, [1] * 250, time.time())
    ticks()
    ticks()                                              # первый кадр речи ещё в общем шаге, дальше — на каждый тик
    drawn.clear()
    for _ in range(20):
        ticks()
    assert len(drawn) == 20 and node.director.key == 'talk'


def test_the_node_reads_the_voice_ahead_of_the_clock_by_the_way_of_a_frame_to_the_leds():
    assert _face_node().director.lead_s == pytest.approx(0.06)


def test_an_utterance_or_a_face_wakes_and_waking_does_not_speak():
    """#3780 C: реплика микрофона и лицо в кадре будят; чат и выдумка — нет. Проснувшись, молчит."""
    import time

    from rob_box_dialog.knowledge import SOCIAL_SLEEP_AFTER_S

    node = _face_node()
    subs = dict(node.subscriptions)
    now = time.time()
    node.director.voice_seen(now)
    node.director._wake_until = now
    subs['/vision/frame_clear'](types.SimpleNamespace(data='{}'))
    assert node.director.choose(now + SOCIAL_SLEEP_AFTER_S)[0] == 'sleep'
    subs['/voice/stt/utterance'](types.SimpleNamespace(source='telegram', text='проснись'))
    assert node.director.choose(time.time() + SOCIAL_SLEEP_AFTER_S)[0] == 'sleep'
    subs['/vision/hailo/events'](types.SimpleNamespace(event_type='stub', source_camera='stub'))
    assert node.director._frame_clear is True
    before = len(node._event_pub.sent)
    subs['/voice/stt/utterance'](types.SimpleNamespace(source='respeaker', text='робот'))
    assert node.director.choose(time.time())[0] == 'wakeup'
    assert node._event_pub.sent[before:] == []


def test_people_of_one_frame_are_counted_by_its_stamp():
    """#6955: ``vision_hailo`` ставит событиям кадра один ``stamp`` — трое в кадре дают компанию (#6099)."""
    node = _face_node()
    on_event = dict(node.subscriptions)['/vision/hailo/events']

    def person(nanosec):
        return types.SimpleNamespace(
            event_type='person', source_camera='oak_d', stamp=types.SimpleNamespace(sec=7, nanosec=nanosec),
        )

    for nanosec in (1, 2, 3):                            # один и тот же человек на трёх кадрах подряд
        on_event(person(nanosec))
    assert 'party' not in node.director.theme._facts
    for _ in range(3):
        on_event(person(4))
    assert 'party' in node.director.theme._facts


def test_a_face_in_front_of_the_camera_draws_the_eyes():
    """Человек слева в кадре - глаза влево; камера под потолком и выдумка заглушки взгляда не ведут."""
    import time

    node = _face_node()
    on_event = dict(node.subscriptions)['/vision/hailo/events']

    def face(cx, camera='camera_color_optical_frame'):
        return types.SimpleNamespace(event_type='face', source_camera=camera, bbox_cx=cx, bbox_w=0.1,
                                     stamp=types.SimpleNamespace(sec=7, nanosec=int(cx * 1000)))

    on_event(face(0.9, 'ceiling-camera'))
    on_event(face(0.9, 'stub'))
    assert node.director.gaze.gaze(time.time()) is None
    on_event(face(0.25))
    assert node.director.gaze.gaze(time.time()) == pytest.approx(19.0, abs=0.5)


def test_node_listens_to_the_levels_of_the_music():
    """``/voice/music/levels`` (#7274): восемь полос звука доходят до эквалайзера лица как есть."""
    node = _face_node()
    heard = []
    node.director.on_music_levels = lambda values, now: heard.append(list(values))
    dict(node.subscriptions)['/voice/music/levels'](types.SimpleNamespace(data=[1, 2, 3, 4, 5, 6, 7, 8]))
    assert heard == [[1, 2, 3, 4, 5, 6, 7, 8]]


def test_expression_request_is_answered_with_started_for_a_known_scene():
    node = _face_node()
    node._on_expression(_expression(emotion='listening', ttl_ms=8000))
    (ev,) = node._event_pub.sent
    assert (ev.executor, ev.turn_id, ev.kind, ev.reason) == ('face', 't1', 0, '')
    assert node.director._request[0] == 'listening'


def test_unknown_scene_is_answered_with_skipped_and_reason_not_with_silence():
    node = _face_node()
    node._on_expression(_expression(emotion='moonwalk'))
    (ev,) = node._event_pub.sent
    assert (ev.kind, ev.reason) == (1, 'unknown_scene')


def test_gesture_wins_over_emotion_and_earcon_only_request_gets_no_face_answer():
    node = _face_node()
    node._on_expression(_expression(emotion='happy', gesture='wink'))
    assert node.director._request[0] == 'wink'
    node._on_expression(_expression(earcon='heard'))
    assert len(node._event_pub.sent) == 1


def test_session_speaker_azimuth_holds_the_gaze_over_raw_doa():
    """#3695: собеседник из /dialog/session (азимут его фразы) держит взгляд; сырой DOA в это время его не уводит."""
    import math

    node = _face_node()
    assert '/dialog/session' in {t for t, _ in node.subscriptions}
    node._on_session(types.SimpleNamespace(speaker_azimuth_deg=90.0))
    looked = node.director.gaze._speaker
    node._on_direction(types.SimpleNamespace(data=270))
    assert node.director.gaze._speaker == looked
    node._on_session(types.SimpleNamespace(speaker_azimuth_deg=math.nan))  # собеседник без азимута — взгляд не трогаем
    assert node.director.gaze._speaker == looked


def test_operator_head_comes_in_radians_about_the_body_axes_and_turns_the_eyes():
    import math
    import time

    node = _face_node()
    assert '/avatar/head_pose' in {t for t, _ in node.subscriptions}
    node._on_head(types.SimpleNamespace(x=0.0, y=math.radians(-10.0), z=math.radians(30.0)))
    assert node.director.gaze.led(time.time()) == pytest.approx((30.0, 10.0))
    node._on_head(types.SimpleNamespace(x=0.0, y=math.nan, z=0.0))
    assert node.director.gaze.led(time.time()) == pytest.approx((30.0, 10.0))


def test_tint_is_logged_on_a_key_change_and_not_repeated_while_it_holds():
    """#5143: оттенок вайба — в строке смены ключа, и только когда слот сам изменился.

    Источник — ``FaceContext.tint_slot`` из ``choose()`` (директор уже посчитал).
    Повтор того же слота на следующей смене ключа строку с оттенком не плодит.
    """
    import time

    node = _face_node()
    logged = []
    node.get_logger = lambda: types.SimpleNamespace(info=logged.append, warning=lambda *a, **k: None)
    now = time.time()
    node.director.voice_seen(now)
    node.director._wake_until = now
    node.director._asleep = False
    node._on_frame()                                   # первый ключ: старт, оттенка ещё нет
    assert logged == ['лицо: — -> idle_stare']
    logged.clear()

    def paint(key, slot):
        node.director.choose = lambda now, key=key, slot=slot: (
            key, FaceContext(tint_slot=slot, tint=(1.0, 0.8, 0.5) if slot else None))

    paint('music_shades', 'warm')
    node._on_frame()
    assert logged == ['лицо: idle_stare -> music_shades, оттенок: warm, импульс: shockwave']
    logged.clear()
    node._on_frame()                                   # ключ тот же — строки нет вообще
    assert logged == []
    paint('music_vibe', 'warm')                               # сцена сменилась, оттенок нет
    node._on_frame()
    assert logged == ['лицо: music_shades -> music_vibe']     # та же волна раньше 16 с не повторяется (#6099)
    paint('music_groove', None)                               # оттенок ушёл
    node._on_frame()
    assert logged == ['лицо: music_shades -> music_vibe', 'лицо: music_vibe -> music_groove']


def test_silence_scene_of_the_session_holds_the_taped_mouth_and_reflexes_are_answered_skipped():
    """#3984: сцена Silence в /dialog/session -> рот заклеен; рефлекс стадии (listening) лицо не меняет; снятие - покой."""
    node = _face_node()
    node._on_expression(_expression(emotion='listening', ttl_ms=8000))
    assert node.director._request[0] == 'listening'
    ns = types.SimpleNamespace
    nan = float('nan')
    node._on_session(ns(agent='personality', scenes=[ns(kind='Silence')], speaker_azimuth_deg=nan))
    assert node.director.silenced and node.director._request is None
    node._event_pub.sent.clear()
    node._on_expression(_expression(emotion='listening', ttl_ms=8000, turn_id='t2'))
    (ev,) = node._event_pub.sent
    assert (ev.turn_id, ev.kind, ev.reason) == ('t2', 1, 'silenced')
    assert node.director._request is None
    node._on_session(ns(agent='telegram', scenes=[], speaker_azimuth_deg=nan))   # чужой агент тишину не снимает
    assert node.director.silenced
    node._on_session(ns(agent='personality', scenes=[], speaker_azimuth_deg=nan))
    assert not node.director.silenced
    node._on_expression(_expression(emotion='listening', ttl_ms=8000))
    assert node.director._request[0] == 'listening'              # обычные рефлексы вернулись
