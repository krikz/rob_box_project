"""Темы вайба от обстановки (#6099, шаг 2): уровень, а не толчок.

Замер 17.12: подсказки окружения толкали шар на 0,25 — тема была видна ~5 с. Теперь тема держится, пока держится факт
(музыка играет, ночь, декабрь, компания в кадре, живой разговор), и плавно уходит, когда факт кончился. Просьба
(шар) — выше темы.
"""

import datetime as dt
import math

from rob_box_animations.face_director import FaceDirector, _faded
from rob_box_animations.face_theme import (ALONE_AFTER_S, FALL_S, LEVEL_REST, MORNING_GAP_S, PRIORITY, RISE_S,
                                           WAVE_FLOOR, WAVE_PERIOD_S, ThemeTrack, is_night, wave)
from rob_box_animations.face_vibe import STYLE_SLOTS

from rob_box_dialog.knowledge import FACE_SCENE_SLOTS, VIBE_DECAY_S

MSK = dt.timezone(dt.timedelta(hours=3))


def at(year: int, month: int, day: int, hour: int, minute: int = 0) -> float:
    return dt.datetime(year, month, day, hour, minute, tzinfo=MSK).timestamp()


JULY_NOON = at(2027, 7, 14, 12)       # ни ночи, ни снега
DEC_NOON = at(2026, 12, 17, 12)
JULY_NIGHT = at(2027, 7, 14, 1)
MUSIC = '{"state": "playing", "track_id": "t1", "dj": {"bpm": %s, "started_at": %s}}'
STOPPED = '{"state": "idle"}'


def seen(d: FaceDirector, now: float) -> None:
    """Кто-то в кадре: одинокий кадр директор за человека не считает."""
    d.note_frame(False, now - 0.5)
    d.note_frame(False, now)


def awake(t0: float, **kw) -> FaceDirector:
    d = FaceDirector(t0 - 8.0, voice_timeout_s=3 * VIBE_DECAY_S, **kw)
    d.voice_seen(t0)
    d._wake_until = t0
    seen(d, t0)  # не «никого»
    d.theme_at(t0)  # первый кадр: дальше уровень считается от него (у робота — 25 раз в секунду)
    return d


def theme(d: FaceDirector, now: float):
    """(стиль темы, уровень) после того, как директор посмотрел на обстановку."""
    d.voice_seen(now)
    seen(d, now)
    return d.theme_at(now)


def test_theme_styles_use_only_existing_slots():
    for style in ("snow", "stars", "aurora", "heartbeat", "rainbow", "plasma", "fire", "rain"):
        assert style in STYLE_SLOTS, style
        for slot, value in STYLE_SLOTS[style].items():
            assert value in FACE_SCENE_SLOTS[slot], (style, slot, value)


def test_no_facts_in_july_noon_means_no_theme():
    d = awake(JULY_NOON)
    assert theme(d, JULY_NOON + 60.0) == ("", 0.0)
    _, ctx = d.choose(JULY_NOON + 61.0)
    assert ctx.face is None and ctx.tint is None


def test_december_idle_face_gets_snow_and_holds_it():
    d = awake(DEC_NOON)
    for later in (30.0, 600.0, 3600.0):
        style, level = theme(d, DEC_NOON + later)
        assert style == "snow" and level > 0.9, later
    _, ctx = d.choose(DEC_NOON + 3601.0)
    assert ctx.face == {"bg": "snow"} and ctx.tint_slot == "cold"


def test_night_is_stars_and_beats_the_season():
    assert is_night(dt.datetime(2026, 12, 17, 23, 30)) and is_night(dt.datetime(2026, 12, 18, 4, 59))
    assert not is_night(dt.datetime(2026, 12, 18, 5, 0))
    d = awake(at(2026, 12, 17, 23, 30))
    assert theme(d, at(2026, 12, 17, 23, 31))[0] == "stars"


def test_music_theme_holds_while_it_plays_far_past_the_old_five_seconds():
    d = awake(JULY_NOON)
    assert d.on_music_state(MUSIC % (140, JULY_NOON), JULY_NOON)
    for later in (5.0, 60.0, 600.0):
        style, level = theme(d, JULY_NOON + later)
        assert style == "fire", later
    assert level > 0.9
    assert d.on_music_state(STOPPED, JULY_NOON + 600.0)
    style, level = theme(d, JULY_NOON + 600.0 + FALL_S)
    assert level < 0.5  # факт ушёл — плавный спад, не обрыв
    assert theme(d, JULY_NOON + 600.0 + 10 * FALL_S) == ("", 0.0)


def test_three_people_in_one_frame_is_a_party():
    d = awake(JULY_NOON)
    for count in (1, 2, 3):
        d.note_people(count, JULY_NOON + 1.0)
    assert theme(d, JULY_NOON + 30.0)[0] == "rainbow"
    assert theme(d, JULY_NOON + 30.0 + 60.0 + 10 * FALL_S) == ("", 0.0)  # компания разошлась


def test_two_people_are_not_a_party():
    d = awake(JULY_NOON)
    d.note_people(1, JULY_NOON + 1.0)
    d.note_people(2, JULY_NOON + 1.0)
    assert theme(d, JULY_NOON + 30.0) == ("", 0.0)


def test_lively_talk_turns_into_heartbeat():
    d = awake(JULY_NOON)

    class Started:
        kind, speech_id, agent, reason = 1, "s1", "personality", ""

    d.note_utterance(JULY_NOON + 1.0)
    d.theme.note_voice("robot", JULY_NOON + 3.0)
    d.note_utterance(JULY_NOON + 8.0)
    assert theme(d, JULY_NOON + 20.0)[0] == "heartbeat"


def test_morning_first_meeting_after_a_quiet_night_is_aurora():
    morning = at(2027, 7, 14, 8)
    d = awake(morning - MORNING_GAP_S - 60.0)
    d._frame_clear = True
    d.note_someone(morning)
    assert theme(d, morning + 20.0)[0] == "aurora"


def test_nobody_for_five_minutes_is_plasma_and_sleep_still_wins_later():
    d = awake(JULY_NOON)
    d.note_frame(True, JULY_NOON + 1.0)
    d._someone_at = JULY_NOON
    d.voice_seen(JULY_NOON + ALONE_AFTER_S + 30.0)
    assert d.theme_at(JULY_NOON + ALONE_AFTER_S + 30.0)[0] == "plasma"
    d.voice_seen(JULY_NOON + 11 * 60.0)
    assert d.choose(JULY_NOON + 11 * 60.0)[0] == "sleep"


def test_praise_and_blame_are_short_themes_above_music():
    d = awake(JULY_NOON)
    d.on_music_state(MUSIC % (90, JULY_NOON), JULY_NOON)
    d.note_blame(JULY_NOON + 10.0)
    assert theme(d, JULY_NOON + 25.0)[0] == "rain"
    assert theme(d, JULY_NOON + 10.0 + 30.0 + 60.0)[0] == "plasma"  # музыка 90 BPM вернулась


def test_ask_beats_the_theme():
    d = awake(DEC_NOON)
    d.apply_face({"eyes": "shades"}, 3.0, DEC_NOON)
    _, ctx = d.choose(DEC_NOON + 60.0)
    assert ctx.face == {"eyes": "shades"} or (ctx.face or {}).get("eyes") == "shades"


def test_themes_off_keeps_the_ordinary_face():
    d = awake(DEC_NOON, themes=False)
    _, ctx = d.choose(DEC_NOON + 600.0)
    assert ctx.face is None and ctx.tint is None


def test_palette_and_background_grow_with_the_level():
    assert _faded((1.0, 0.8, 0.5), 0.0) == (1.0, 1.0, 1.0)
    assert _faded((1.0, 0.8, 0.5), 1.0) == (1.0, 0.8, 0.5)
    assert _faded((1.0, 0.6, 0.2), 0.5) == (1.0, 0.8, 0.6)
    d = awake(DEC_NOON)
    for later in (6.0, 120.0):  # первые ~5 с — толчок «человек пришёл» шара (boot), дальше тема
        now = DEC_NOON + later
        _, ctx = d.choose(now)
        assert ctx.face == {"bg": "snow"}
        # фон — в доле уровня темы и волны: накатывает с уровнем, а не включается разом
        assert abs(ctx.bg_gain - d.theme._level * wave(now)) < 1e-9


def test_background_breathes_with_the_wave():
    """Шаг 3 («шёл по синусоиде»): фон темы от WAVE_FLOOR до полного уровня и обратно за WAVE_PERIOD_S."""
    crest = WAVE_PERIOD_S / 4
    trough = 3 * WAVE_PERIOD_S / 4
    assert abs(wave(crest) - 1.0) < 1e-9 and abs(wave(trough) - WAVE_FLOOR) < 1e-9
    assert all(WAVE_FLOOR - 1e-9 <= wave(t / 10.0) <= 1.0 + 1e-9 for t in range(0, int(WAVE_PERIOD_S * 10)))
    base = math.floor(DEC_NOON / WAVE_PERIOD_S) * WAVE_PERIOD_S + 10 * WAVE_PERIOD_S
    d = awake(base - 600.0)
    gains = [d.choose(base + crest + k * WAVE_PERIOD_S)[1].bg_gain for k in range(2)]
    lows = [d.choose(base + trough + k * WAVE_PERIOD_S)[1].bg_gain for k in range(2)]
    assert min(gains) > 0.95 and max(lows) < WAVE_FLOOR + 0.05


def test_gain_dims_the_background_and_none_is_full():
    from rob_box_animations.face import effects as E
    from rob_box_animations.face.face import Frame

    def lit(gain):
        frame = E.layers(Frame(), 3.0, {"bg": "snow"}, gain=gain)
        return sum(float(panel.sum()) for panel in frame.panels().values())

    assert lit(None) == lit(1.0) > lit(WAVE_FLOOR) > lit(0.1) > 0.0
    assert lit(0.0) == 0.0


def test_ask_keeps_its_background_at_full_level():
    d = awake(JULY_NOON)
    d.apply_face({"vibe": "hypnotoad"}, 8.0, JULY_NOON)
    d.apply_face({"eyes": "shades"}, 3.0, JULY_NOON + 1.0)
    _, ctx = d.choose(JULY_NOON + 60.0)
    assert ctx.bg_gain is None


def test_track_rises_switches_through_zero_and_falls():
    track = ThemeTrack()
    track.hold("music", "fire", 0.0)
    assert track.at(0.0) == ("", 0.0)
    style, level = track.at(RISE_S)
    assert style == "fire" and abs(level - (1 - math.exp(-1))) < 1e-9
    track.hold("feedback", "rain", RISE_S)
    style, level = track.at(RISE_S + 0.5)
    assert style == "fire" and level < 0.632  # сначала гаснет прежняя
    style, level = track.at(RISE_S + 30.0)
    assert style == "rain"
    assert list(PRIORITY).index("feedback") < list(PRIORITY).index("music") < list(PRIORITY).index("season")
    assert 0.0 < LEVEL_REST < 0.5
