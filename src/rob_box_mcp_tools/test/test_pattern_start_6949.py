"""Рисунки плееров начинаются с начала своего трека, где бы он ни встал (rob_box_project#6949).

Renardo считает номер события плеера от нулевой доли клока (``Player.count``). Секции трека (``var(start=…)``) идут от
его первой доли, а ноты второго и следующих треков сета начинались с того места рисунка, на которое пришёлся клок: форма
160 тактов, стык на доле 1696 — с 104-го такта. По 144 таким трекам бас молчал в 35 % тактов, где должен играть, тема — в
28 % (найдено 26.12 при проверке «следующего трека»).

Плеер здесь считает события так же, как ``renardo_lib`` 0.9.13 (``Players.py:702``); сет, владелец плеера, адаптер и
компоновка — настоящие.
"""

from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.engine.renardo_adapter import PATTERN_STARTS, count_from_start
from rob_box_music import knowledge as kn
from rob_box_music.render.renardo import ROLE_SLOT

from .test_engine_session import V2_SYNTHS, _rig, _started

pytestmark = pytest.mark.unit

STEP = 0.25


class Call:
    """Правая часть ``p1 >> synth([...], dur=…, amp=var(…))``: рисунок и секции."""

    def __init__(self, pattern, dur=1, amp=None, **_options):
        self.pattern, self.amp = pattern, amp
        self.durs = [float(d) for d in dur] if isinstance(dur, (list, tuple)) else [float(dur)]


class Sections:
    """``var([уровни], [доли], start=доля)``."""

    def __init__(self, values, beats, start=0):
        self.values, self.beats, self.start = values, beats, float(start)

    def at(self, beat):
        place = (beat - self.start) % sum(self.beats)
        for value, length in zip(self.values, self.beats):
            if place < length:
                return value
            place -= length
        return self.values[-1]


def _player_class():
    """Плеер Renardo: старт на ближайшем такте, место в рисунке — ``count``. Свой класс на тест: его правят."""

    class Player:
        def __init__(self, clock, name):
            self.metro, self.id, self.call, self.event_n, self.event_index, self.playing = clock, name, None, 0, 0.0, False

        def __rshift__(self, call):
            self.call = call
            if not self.playing:  # играющий меняет атрибуты и идёт дальше
                self.playing = True
                self.event_n, self.event_index = self.count(self.metro.next_bar(), event_after=True)
            return self

        def count(self, time=None, event_after=False):
            now = self.metro.now() if time is None else time
            total = sum(self.call.durs)
            beat = now - now % total
            number = int(len(self.call.durs) * (beat / total))
            while beat < now:
                length = self.call.durs[number % len(self.call.durs)]
                if beat + length > now and not event_after:
                    break
                beat, number = beat + length, number + 1
            return number, beat

        def place(self, beat):
            """Место рисунка на доле ``beat``: какой его шаг звучит."""
            return self.count(beat)[0] % len(self.call.pattern)

        def stop(self):
            self.playing = False

    return Player


@pytest.fixture(params=[True, False], ids=["от начала трека", "от нулевой доли"])
def deck(request):
    """Сет из трёх живых треков. Плееры считают от начала трека (``fixed``) или как у самого Renardo: на нём видно, что
    тест ловит."""
    rig, player = _rig(tracks=3), _player_class()
    names = [slot for slots in kn.DECK_SLOTS.values() for slot in slots]
    rig.ns.update({name: player(rig.clock, name) for name in names})
    rig.ns.update({synth: lambda notes, **options: Call(notes, **options) for synth in V2_SYNTHS})
    rig.ns.update(play=lambda text, **options: Call(list(text), **options),
                  loop=lambda path, *_pos, **options: Call([path], **options), var=Sections)
    rig.fixed = request.param
    if rig.fixed:
        rig.ns[PATTERN_STARTS] = count_from_start(player)
    return rig


def _play(rig, track):
    """Клок — до первой доли трека ``track`` сета; его ``started`` и плееры."""
    if not _started(rig):
        rig.session.start()
    while len(_started(rig)) < track:
        rig.clock.run_until(rig.clock.beat + 1)
    started = _started(rig)[track - 1]
    return started, [rig.ns[name] for name in rig.adapter._live_slots]


@pytest.mark.parametrize("track", [1, 2, 3])
def test_every_track_of_a_set_starts_its_patterns_with_the_first_note(deck, track):
    started, players = _play(deck, track)
    places = {player.id: player.place(started["start_beat"]) for player in players}
    late = {player.id for player in players if player.event_index != started["start_beat"]}
    if deck.fixed or track == 1:  # первый встаёт на долю, кратную своей форме: он и раньше начинал с начала
        assert set(places.values()) == {0} and not late, places
        assert started["players_aligned"]
    else:
        assert any(places.values()), "сам Renardo тоже начал с начала: тест ничего не ловит"


def test_the_parts_sound_where_the_form_opens_them(deck):
    """Нота модели звучит на своём месте: где секция открыта, рисунок даёт ту же ноту, что записана в форме."""
    _play(deck, 1)
    started, _players = _play(deck, 2)
    model, slots = deck.session._models[started["track_id"]], kn.DECK_SLOTS[started["deck"]]
    lost = 0
    for role in kn.TONAL_ROLES:
        part, player = model.parts.get(role), deck.ns[slots[ROLE_SLOT[role]]]
        for event in part.pitches if part is not None else ():
            beat = started["start_beat"] + event.beat
            note = player.call.pattern[player.place(beat)]
            chord = note if isinstance(note, tuple) else (note,)
            lost += bool(player.call.amp.at(beat)) and event.midi not in chord
    assert lost == 0 if deck.fixed else lost > 100, lost


def test_an_edit_of_the_playing_track_keeps_its_place(deck):
    """Правка на ходу (``retune``) меняет атрибуты играющих плееров: место в рисунке — от начала того же трека."""
    if not deck.fixed:
        pytest.skip("место считает Renardo сам")
    _play(deck, 1)
    started, players = _play(deck, 2)
    deck.clock.run_until(started["start_beat"] + 20)
    program = SimpleNamespace(code=f"{players[0].id} >> play('x.o.', dur=1/4)\n", bar_beats=4)
    done = []
    at = deck.adapter.retune(program, started["start_beat"], None, lambda: True, done.append)
    deck.clock.run_until(at + 1)
    assert done[0]["ok"] and players[0].count(at)[0] == (at - started["start_beat"]) / STEP


def test_a_pattern_of_eight_bars_does_not_wait_for_its_own_grid():
    """Удар раз в восемь тактов (``fx``) вставал на долю, кратную своей длине: трек с доли 1232 ждал его до 1248."""
    player = _player_class()
    starts = count_from_start(player)
    clock = SimpleNamespace(next_bar=lambda: 1232.0, now=lambda: 1230.0)
    shot = player(clock, "a2")
    shot >> Call(["удар"], dur=32)
    assert (shot.event_n, shot.event_index) == (39, 1248.0)  # начала трека не сказали — как у самого Renardo
    shot.stop()
    starts["a2"] = 1232.0
    shot >> Call(["удар"], dur=32)
    assert (shot.event_n, shot.event_index) == (0, 1232.0)
