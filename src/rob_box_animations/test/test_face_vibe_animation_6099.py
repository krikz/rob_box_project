"""Анимация вайбом (#6099): «гипножабу на постоянку» держится минуты, «обычное лицо» снимает сразу.

Шифу 17.12: «я ожидал что когда я скажу это то вайб его переключится на гипножабу и он будет её какое-то время
крутить». 16.12 четыре такие просьбы отыграли по 30 с — потолок сцены ``FACE_SCENE_MAX_S``: шар держал только очки.
Диалог шлёт сцену по запросу (``emotion``) на время показа и слот ``vibe`` в сцене LLM (``face_json``).
"""

from rob_box_animations.face.states import resolve
from rob_box_animations.face_director import FaceDirector
from rob_box_animations.face_vibe import animation_of, held_animation

from rob_box_dialog.knowledge import FACE_SCENE_MAX_S, VIBE_ANIMATIONS, VIBE_DECAY_S, VIBE_OFF
from rob_box_dialog.vibe import NEUTRAL

T0 = 1_800_000_000.0
AWAKE = T0 + 8.0
MUSIC = '{"state": "playing", "track_id": "t1", "dj": {"bpm": 90, "started_at": %s}}'


def awake() -> FaceDirector:
    """Директор после стартового пробуждения, голосовой стек на месте."""
    d = FaceDirector(T0, voice_timeout_s=3 * VIBE_DECAY_S)
    d.voice_seen(AWAKE)
    d._wake_until = AWAKE
    assert d.choose(AWAKE)[0] == "idle_stare"
    return d


def ask(d: FaceDirector, now: float, animation: str = "hypnotoad") -> None:
    """Как его шлёт диалог: слот vibe в сцене LLM и сама сцена по запросу на время показа."""
    d.apply_face({"vibe": animation}, 8.0, now)
    d.request(animation, 8.0, now)


def test_on_permanent_runs_far_past_the_scene_cap():
    d = awake()
    ask(d, AWAKE)
    assert d.choose(AWAKE + 1.0)[0] == "hypnotoad"  # сцена по запросу
    for later in (AWAKE + 120.0, AWAKE + 5 * 60.0):
        assert later - AWAKE > FACE_SCENE_MAX_S
        assert d.choose(later)[0] == "hypnotoad"  # дальше — вайб


def test_without_events_it_fades_to_the_ordinary_face():
    d = awake()
    ask(d, AWAKE)
    assert d.choose(AWAKE + VIBE_DECAY_S)[0] == "idle_stare"
    assert d.vibe.at(AWAKE + VIBE_DECAY_S).neutral()


def test_off_drops_it_at_once():
    d = awake()
    ask(d, AWAKE)
    off = AWAKE + 60.0
    d.apply_face({"vibe": VIBE_OFF}, 8.0, off)
    assert d.choose(off)[0] == "idle_stare"
    assert d.choose(off + 120.0)[0] == "idle_stare"


def test_off_takes_off_the_animation_not_the_shades():
    d = awake()
    d.apply_face({"eyes": "shades"}, 3.0, AWAKE)
    d.apply_face({"vibe": VIBE_OFF}, 3.0, AWAKE + 1.0)
    assert d.vibe.at(AWAKE + 2.0).style == "shades"


def test_another_animation_replaces_the_held_one():
    d = awake()
    ask(d, AWAKE)
    ask(d, AWAKE + 60.0, "police_lights")
    assert d.choose(AWAKE + 120.0)[0] == "police_lights"


def test_vibe_slot_is_a_request_to_the_ball_not_an_overlay():
    d = awake()
    d.apply_face({"vibe": "hypnotoad"}, 8.0, AWAKE)
    assert d._overlay is None
    d.apply_face({"vibe": "hypnotoad", "bg": "stars"}, 8.0, AWAKE + 1.0)
    assert d._overlay[0] == {"bg": "stars"}


def test_music_stays_above_and_does_not_knock_the_ask_off():
    d = awake()
    ask(d, AWAKE)
    assert d.on_music_state(MUSIC % (AWAKE + 60.0), AWAKE + 60.0)
    assert d.choose(AWAKE + 61.0)[0].startswith("music_")
    assert d.vibe.at(AWAKE + 61.0).style == "hypnotoad"


def test_praise_and_blame_do_not_knock_the_ask_off():
    d = awake()
    ask(d, AWAKE)
    d.note_praise(AWAKE + 30.0)
    d.note_blame(AWAKE + 40.0)
    assert d.vibe.at(AWAKE + 50.0).style == "hypnotoad"
    assert d.choose(AWAKE + 50.0)[0] == "hypnotoad"


def test_ambient_fact_pushes_again_once_the_ask_let_go():
    d = awake()
    ask(d, AWAKE)
    released = AWAKE + VIBE_DECAY_S
    assert d.vibe.at(released).neutral()
    assert d.on_music_state(MUSIC % released, released)
    assert d.vibe.at(released + 1.0).style not in (NEUTRAL, "hypnotoad")


def test_every_vibe_animation_is_a_scene_of_the_face():
    for name in VIBE_ANIMATIONS:
        assert resolve(name) is not None, name


def test_ask_rules():
    assert animation_of({"vibe": "hypnotoad"}) == "hypnotoad"
    assert animation_of({"vibe": VIBE_OFF}) is None  # нечего снимать
    assert animation_of({"vibe": VIBE_OFF}, holding=True) == NEUTRAL
    assert animation_of({"vibe": "sleep"}) is None
    assert animation_of({"eyes": "shades"}) is None
    d = awake()
    assert held_animation(d.vibe.at(AWAKE)) is None
    d.apply_face({"eyes": "shades"}, 3.0, AWAKE)
    assert held_animation(d.vibe.at(AWAKE + 1.0)) is None  # очки — не анимация
