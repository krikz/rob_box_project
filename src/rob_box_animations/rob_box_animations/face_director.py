"""What the face shows (ADR-0150 §5.5.2–5.5.5): owners' inputs -> scene + its live values.

Pure Python, no ROS: ``face_node`` turns messages into ``on_*`` calls and asks
``tick(now)`` once a frame. Time is epoch seconds — the same clock as the
envelope's ``t0`` and the player snapshot's ``started_at`` (Sound and Vision
clocks are kept in sync by chrony).

Priority, highest first: side test frame > ``sleep`` (no voice owner for
``voice_timeout_s``, or nobody in frame and no utterance for ``SOCIAL_SLEEP_AFTER_S``
while music is off, #3780 C) > ``wakeup`` (start / voice is back / a face or a voice)
> LLM face scene (``apply_face``, slots of
``rob_box_dialog.face_scene``; ``clear_face`` on failed/silenced) > talking (``SpeechEvent`` / envelope) >
requested scene (``play_animation`` / ``ExpressionRequest``) > driving (turn signal / brake light by
``/cmd_vel``) > midnight of 31.12 > battery (charging / low) > silence (taped mouth, #3984) > music >
vibe accessory (#3780 B, holds for the ball curve, not ``FACE_SCENE_MAX_S``) > idle. A palette vibe tints the
scene already chosen; it does not replace it. Effects of what the robot does (a pulse on waking up or on a music
scene, the loading face of a long thinking) lie over the chosen scene: ``face_events`` (#6099). Rear lights
outside the scenes that draw their own: manual ``set_rear`` (for ``duration_s``) > ``rear_theme`` parameter >
holiday calendar.
"""
from __future__ import annotations

import json
import math
from dataclasses import replace
from typing import Mapping, Optional, Sequence, Tuple

import numpy as np

from rob_box_core.speech_client import ANY_AGENT, SpeakingWatch, event_outcome
from rob_box_dialog import expression as _expression
from rob_box_dialog.knowledge import (FACE_SCENE_MAX_S, FACE_SHOW_DEFAULT_S, MUSIC_DEFAULT_BPM,
                                      MUSIC_SCENE_BPM, MUSIC_SCENE_HOLD_S, MUSIC_SCENE_MIN_S, SOCIAL_SLEEP_AFTER_S,
                                      VIBE_HINT_STRENGTH)
from rob_box_dialog.vibe import NEUTRAL, VibeBall

from led_matrix_effects import lamps as R

from .face.dsl import DSL_KEY, DSL_SPEC, REAR_OF_SLOT
from .face.face import Frame, tint_of
from .face.scene import FaceContext, Scene
from .face.sides import sides_frame
from .face.states import LISTENING_PERK_S, SCENES, resolve
from .face.voice import REST_WIDE, VoiceLine, VoiceNow
from .face_events import EntryPulses, dressed, entry_duration
from .face_sound import BeatClock, MouthTrack, MusicLevels
from .face_theme import ALONE_AFTER_S, ThemeTrack, wave
from .face_watch import FaceWatch
from .face_vibe import ACCESSORY, ASK, VIBE_SLOT, accessory_of, animation_of, held_animation, slots_of, worn
from .outside import BatteryWatch, DriveTracker, calendar_rear, calendar_scene, local_datetime

#: A requested emotion while the robot speaks becomes the tone of the talking
#: face (``talk.TONE_EYES``, ``talk.PICTURE_EYES``; the mouth keeps following the voice).
MOOD_OF = {'happy': 'happy', 'victory': 'happy', 'wink': 'happy', 'talk_happy': 'happy', 'surprised': 'excited',
           'in_love': 'love', 'blooming': 'bloom', 'sad': 'sad', 'crying': 'cry', 'angry': 'angry', 'sleepy': 'sleepy'}
#: Scenes of a conversation keep the colour of the vibe; True — its background too. A thinking face has a background
#: of its own (``face_events.LONG_THINKING``).
VIBE_IN_TALK = {'listening': True, 'thinking': False}
#: Requested scene without ``ttl_ms``: the same default as a show asked by a person in the dialogue (#4083).
REQUEST_DEFAULT_S = FACE_SHOW_DEFAULT_S
REQUEST_MAX_S = 60.0
#: Человек в кадре — это два кадра подряд; зрение отдаёт их раз в 0,5 с. Одинокий кадр — ложное лицо в темноте: ночью
#: 26.12.2026 оно мелькало раз в десять минут, и робот спал по 1–3 минуты в час. Лицо и человек приходят от двух узлов,
#: ближе ``SEEN_APART_S`` — один и тот же кадр.
SEEN_APART_S = 0.3
SEEN_AGAIN_S = 1.5
#: Начало ``SpeechEnvelope.speech_id``, когда динамиком робота говорит человек: рация из шлема или Telegram
#: (``rob_box_voice.core.radio_mouth.SPEECH_ID``).
RADIO_SPEECH = 'radio'


def parse_animation_request(text: str) -> Tuple[str, Optional[float]]:
    """Debug ``~/scene`` (and the removed v1 ``/voice/animation/request``): ``"name"`` or ``"name:seconds"``."""
    name, _, dur = str(text or '').strip().partition(':')
    try:
        seconds = float(dur) if dur.strip() else None
    except ValueError:
        seconds = None
    return name.strip(), seconds


def blend(a: Frame, b: Frame, k: float) -> Frame:
    out = Frame()
    for name, arr in b.panels().items():
        setattr(out, name, getattr(a, name) * (1.0 - k) + arr * k)
    return out


class MusicTrack:
    """The player owner's snapshot ``/voice/music/state`` (ADR-0141): playing, tempo, start.

    The music scene (§5.5.5, #4010) is chosen by ``expression.music_scene`` - the one table of knowledge in
    ``rob_box_dialog.knowledge`` (the tempo picks the first scene of a track, then the face walks the circle whatever the
    tempo is). This class only knows what the code of the face must keep: which track this is (``track_no`` - how many
    times the track changed since the music began), how long it plays, and the floor ``MUSIC_SCENE_MIN_S`` a scene is held."""

    def __init__(self) -> None:
        self.playing = False
        self.beat = BeatClock()
        self.started_at: Optional[float] = None
        self.stops_at: Optional[float] = None
        self._expected_end: Optional[float] = None
        self.track_id: Optional[str] = None
        self._choir: Optional[Tuple[float, str, str]] = None
        self._song = _song_line(None)
        self.track_no = 0
        self._seen_at: Optional[float] = None
        self._scene: Optional[Tuple[str, float]] = None   # (scene, since) shown now

    def on_state(self, raw: str, now: Optional[float] = None) -> bool:
        try:
            snap = json.loads(raw)
        except (TypeError, ValueError):
            return False
        if not isinstance(snap, dict):
            return False
        dj = snap.get('dj') if isinstance(snap.get('dj'), dict) else {}
        self.playing = snap.get('state') == 'playing'
        self.beat = BeatClock(dj)
        self.started_at, self.stops_at = _num(dj.get('started_at')), _num(snap.get('stops_at'))
        # A finite form's length predicts the last frames, but only the owner stops the track.
        self._expected_end = self.stops_at
        length = _num(dj.get('length_s')) or 0.0
        if self._expected_end is None and self.started_at is not None and length > 0:
            self._expected_end = self.started_at + length
        choir = self._choir_envelope(dj) if self.playing else None
        if choir != self._choir:                  # снимок приходит раз в секунды, песня в нём та же
            self._choir, self._song = choir, _song_line(choir)
        self._follow_track((snap.get('track_id') or '') if self.playing else None, now)
        return True

    @staticmethod
    def _choir_envelope(dj: dict) -> Optional[Tuple[float, str, str]]:
        """(начало, громкость, гласные) — строки цифр по одной на 40 мс; гласных у старой записи нет."""
        at, levels, vowels = _num(dj.get('choir_at')), dj.get('choir_levels'), dj.get('choir_vowels')
        if at is None or not math.isfinite(at) or at <= 0 or not _digits(levels):
            return None
        return at, levels, vowels if _digits(vowels) else ''

    @property
    def is_song(self) -> bool:
        """Играет песня с голосом, у которой есть огибающая для губ."""
        return self._choir is not None

    @staticmethod
    def _sings(vowels: str, index: int) -> bool:
        """Голос в песне звучит, только что звучал или вот-вот вступит; длинный проигрыш — дело эквалайзера. Без гласных
        (старая запись) проигрыш от голоса не отличить: рот поёт всю песню."""
        return not vowels or bool(vowels[max(0, index - 20):max(0, index + 10)].strip('0'))

    def choir_pose(self, now: float) -> Optional[Tuple[float, float, float]]:
        """Раскрытие и ширина губ, прищур — по часам хора. Вне огибающей рот закрыт. Нет огибающей или в песне
        проигрыш (:meth:`_sings`) — ``None``: играет обычная музыка."""
        if self._choir is None:
            return None
        at, levels, vowels = self._choir
        # Шаг снимка 40 мс. Разность двух epoch на границе кадра может терять долю микросекунды.
        index = round((now - at) * 1_000_000) // 40_000
        if not self._sings(vowels, index):
            return None
        lips = self._song.lips(now)
        if index < 0:
            return *lips, 0.0
        # Форте от 320 мс. Среднее за 200 мс плавно поднимает и отпускает веки даже при пропуске кадров.
        hold, fade = 8, 5
        ends = range(max(hold, index - fade + 1), min(index, len(levels)) + 1)
        squint = sum(min(levels[i - hold:i]) >= '7' for i in ends) / fade
        return *lips, squint

    def choir_voice(self, now: float) -> VoiceNow:
        """Фраза и ударение песни в этот момент — для глаз."""
        return self._song.moment(now)

    def _follow_track(self, track_id: Optional[str], now: Optional[float]) -> None:
        """A new track id while the music plays is the next track (the circle steps); silence forgets the set."""
        if track_id is None:
            self.track_id, self.track_no, self._seen_at, self._scene = None, 0, None, None
        elif track_id != self.track_id:
            self.track_no = self.track_no + 1 if self.track_id is not None else 0
            self.track_id, self._seen_at = track_id, now

    def scene(self, now: float) -> Optional[Tuple[str, float, Optional[float]]]:
        """(scene, bpm, beats since start) while a track plays, else None."""
        if not self.playing or (self.stops_at is not None and now > self.stops_at + 1.0):
            return None
        bpm = self.beat.bpm if self.beat.bpm and self.beat.bpm > 0 else MUSIC_DEFAULT_BPM
        beats = self.beat.beats(now, bpm)
        if self._choir is not None:
            # Следующий трек наследует выдержку певца с начала хора, без скрытой ротации сцен.
            self._scene = ('music_groove', self._seen_at if self._seen_at is not None else self._choir[0])
            return self._scene[0], bpm, beats
        began = self.started_at if self.started_at is not None else self._seen_at
        elapsed = now - began if began is not None else 0.0
        wanted = _expression.music_scene(self.beat.bpm, self.track_no, elapsed)
        return self._held(wanted, now, elapsed), bpm, beats

    def _held(self, wanted: str, now: float, elapsed: float) -> str:
        """Hold the scene for its minimum and skip a rotation too late for its entry pulse."""
        if self._scene is not None:
            current, since = self._scene
            if wanted == current or now - since < MUSIC_SCENE_MIN_S:
                return current
            if (elapsed >= MUSIC_SCENE_HOLD_S and self._expected_end is not None
                    and now + entry_duration(wanted) > self._expected_end):
                return current
        self._scene = (wanted, now)
        return wanted


def _song_line(choir: Optional[Tuple[float, str, str]]) -> VoiceLine:
    """Голос песни целиком: губы знают каждую ноту заранее. Громкость — цифра 0..9, одна на 40 мс."""
    at, levels, vowels = choir or (0.0, '', '')
    middles = at + (np.arange(len(levels)) + 0.5) * 0.04
    hints = vowels[:len(levels)].ljust(len(levels), '0')
    return VoiceLine(middles, [int(level) / 9.0 for level in levels], [int(hint) for hint in hints], gate=0.1)


def _num(v) -> Optional[float]:
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else None


def _digits(v) -> bool:
    return isinstance(v, str) and v.isascii() and v.isdigit()


def _faded(tint: Optional[Tuple[float, float, float]], level: float) -> Optional[Tuple[float, float, float]]:
    """Множитель палитры на долю ``level``: 0 — без оттенка (1, 1, 1), 1 — полный."""
    if tint is None or level >= 1.0:
        return tint
    return tuple(1.0 + (channel - 1.0) * max(0.0, level) for channel in tint)


#: Стиль вайба по первым границам ``MUSIC_SCENE_BPM`` (последняя — ``inf``, не порог).
_VIBE_STYLE = ('plasma', 'rainbow', 'fire')


def _music_style(bpm: Optional[float]) -> str:
    """Темп → стиль вайба. Пороги — первые границы MUSIC_SCENE_BPM, не свои числа. Темпа нет — середина."""
    tempo = bpm if bpm and bpm > 0 else MUSIC_DEFAULT_BPM
    limits = [limit for limit, _ in MUSIC_SCENE_BPM[:-1]]
    return next((style for limit, style in zip(limits, _VIBE_STYLE) if tempo < limit), _VIBE_STYLE[-1])


#: Поворот головы оператора приходит несколько раз в секунду: старше этого — шлем сняли или связь пропала, и глаза
#: снова живут сами. Между приходами глаза доезжают до места плавно.
LEAD_FRESH_S = 1.5
LEAD_EASE_S = 0.12


class GazeTrack:
    """Where to look. The operator's head in the helmet leads while it is fresh; without it - the face in front of the camera
    (``faces``); nobody is seen - the speaker: DOA counts only while VAD says someone speaks (TV noise has a DOA too)."""

    def __init__(self, front_deg: float = 0.0, ccw: bool = True, hold_s: float = 8.0, fresh_s: float = 1.5) -> None:
        self.front_deg, self.ccw, self.hold_s, self.fresh_s = front_deg, ccw, hold_s, fresh_s
        self._doa: Optional[Tuple[float, float]] = None
        self._vad = False
        self._speaker: Optional[Tuple[float, float]] = None
        #: (откуда, куда, когда пришло): градусы влево от носа и вверх
        self._lead: Optional[Tuple[Tuple[float, float], Tuple[float, float], float]] = None
        self.faces = FaceWatch()

    def lead(self, left_deg: float, up_deg: float, now: float) -> None:
        """Голова оператора: градусы от носа робота, влево и вверх — плюс."""
        target = (float(left_deg), float(up_deg))
        self._lead = (self.led(now) or target, target, now)

    def led(self, now: float) -> Optional[Tuple[float, float]]:
        """Куда смотрит оператор (влево, вверх); ``None`` — шлема нет."""
        if self._lead is None or now - self._lead[2] > LEAD_FRESH_S:
            return None
        start, target, at = self._lead
        k = min(1.0, max(0.0, now - at) / LEAD_EASE_S)
        return start[0] + (target[0] - start[0]) * k, start[1] + (target[1] - start[1]) * k

    def _relative(self, deg: float) -> float:
        rel = (deg - self.front_deg + 180.0) % 360.0 - 180.0
        return rel if self.ccw else -rel

    def on_direction(self, deg: float, now: float) -> None:
        self._doa = (self._relative(deg), now)
        if self._vad:
            self._speaker = self._doa

    def look_at(self, deg: float, now: float) -> None:
        """Собеседник известен (азимут его фразы из ``/dialog/session``, #3695) — смотреть на него и без VAD."""
        self._speaker = (self._relative(deg), now)

    def on_vad(self, active: bool, now: float) -> None:
        self._vad = bool(active)
        if self._vad and self._doa and now - self._doa[1] <= self.fresh_s:
            self._speaker = (self._doa[0], now)

    def gaze(self, now: float, speaking: bool = False) -> Optional[float]:
        """Degrees off the nose, + = left; nobody to look at - ``None``. ``speaking`` - the robot itself is talking."""
        led = self.led(now)
        if led is not None:
            return led[0]
        heard = self._heard(now)
        face = self.faces.where(now)
        talk = speaking or self._vad or heard is not None
        return face if face is not None and (talk or self.faces.glances(now)) else heard

    def _heard(self, now: float) -> Optional[float]:
        """Where the speaker is by the sound, a while after the last word too."""
        if self._speaker is None:
            return None
        rel, at = self._speaker
        return rel if (self._vad or now - at <= self.hold_s) else None


class FaceDirector:
    """Chooses the scene and renders it with a crossfade between scenes."""

    def __init__(self, now: float, *, thinking_design: str = 'thinking_teeth',
                 idle_bored_every_s: float = 60.0, voice_timeout_s: float = 10.0, crossfade_s: float = 0.12,
                 speaking_hang_s: float = 0.6, rear_theme: str = 'default', test_pattern: bool = False,
                 gaze: Optional[GazeTrack] = None, tz_offset_h: float = 3.0, themes: bool = True,
                 lead_s: float = 0.0) -> None:
        self.thinking_design = thinking_design
        self.idle_bored_every_s, self.voice_timeout_s = idle_bored_every_s, voice_timeout_s
        self.crossfade_s, self.speaking_hang_s = crossfade_s, speaking_hang_s
        self.rear_theme, self.test_pattern = rear_theme, test_pattern
        self.mouth, self.music, self.gaze = MouthTrack(), MusicTrack(), gaze or GazeTrack()
        self.levels = MusicLevels()
        # Кадр доходит до светодиодов не сразу: голос и такт читаются на столько вперёд, чтобы увиделись вместе со звуком
        self.lead_s = lead_s
        self.drive, self.battery, self.tz_offset_h = DriveTracker(), BatteryWatch(), tz_offset_h
        self._rear: Optional[Tuple[str, float]] = None
        # «говорит» — пока звучит реплика любого агента (SpeechEvent started ... finished|cancelled|rejected);
        # часы наблюдателя — время директора (epoch, как у огибающей), ими отсекается потерянный конец реплики
        self._now = now
        self.vibe = VibeBall(clock=lambda: self._now)
        # Темы обстановки (#6099 шаг 2): уровень от фактов, которые держатся; шар — для просьб. ``themes=False`` —
        # без тем (параметр узла ``vibe_themes``): лицо без событий обычное, как до шага 2.
        self.theme = ThemeTrack()
        self.themes = themes
        self._vibe_facts: dict = {}
        self._feedback_at: dict = {}
        self._speech = SpeakingWatch(ANY_AGENT, clock=lambda: self._now)
        self._speech_hang_until = -math.inf
        self._voice_seen = now          # grace: the voice owner has voice_timeout_s to show up
        self._asleep = False
        self.social_sleep_after_s = SOCIAL_SLEEP_AFTER_S
        self._frame_clear = False       # no successful empty frame yet: absence is not "nobody"
        self._someone_at = now          # a face in frame or an utterance; the 10 min count from here
        self._radio = ''                # the last session of the radio: a person speaks through the robot
        self._glimpse_at = -math.inf    # the last frame with a person, trusted or not yet
        self._wake_until = now + SCENES['wakeup'].period
        self._request: Optional[Tuple[str, float]] = None
        self._perk_until = -math.inf
        self._overlay: Optional[Tuple[Mapping[str, str], float]] = None
        self._replay = False
        self._silenced = False
        self._idle_since = now
        self.key = ''
        self._cur: Optional[Tuple[Scene, float, FaceContext]] = None
        self._prev: Optional[Tuple[Scene, float, FaceContext]] = None
        self._fade_at = -math.inf
        # Эффекты по событиям (#6099 шаг 4): импульс на входе в сцену, загрузка на долгом раздумье
        self._entries, self._pulse = EntryPulses(), ''

    # -- inputs ---------------------------------------------------------------
    def voice_seen(self, now: float) -> None:
        """Any sign of the voice owner (a message, a publisher in the graph)."""
        self._voice_seen = now

    def note_someone(self, now: float) -> None:
        """A face in the frame or an utterance: the quiet count starts over. Wakes a social sleep."""
        self.theme.note_arrival(now, local_datetime(now, self.tz_offset_h), now - self._someone_at)
        self._someone_at = now
        self._vibe_fact('present', 'boot', now)

    def note_utterance(self, now: float) -> None:
        """Человек сказал реплику в микрофон: кто-то есть, и это ход разговора (тема «живой разговор»)."""
        self.note_someone(now)
        self.theme.note_voice('human', now)

    def note_people(self, count: int, now: float) -> None:
        """Сколько людей в одном кадре зрения: компания — тема вечеринки."""
        self.theme.note_people(count, now)

    def note_frame(self, clear: bool, now: float) -> None:
        """One camera frame ran. ``clear`` — nobody in it (not «the camera is down»). A person is there when two frames
        in a row show one: a lone frame is a false face in the dark (:data:`SEEN_AGAIN_S`)."""
        if clear:
            self._frame_clear = True
            return
        since = now - self._glimpse_at
        if since < SEEN_APART_S:
            return
        self._glimpse_at = now
        if since <= SEEN_AGAIN_S:
            self._frame_clear = False
            self.note_someone(now)

    def on_speech_event(self, event, now: float) -> None:
        """``SpeechEvent`` of the speech owner: the face talks while a reply of any agent sounds
        (``SpeakingWatch``: ``started`` ... ``finished|cancelled|rejected``).

        The end of the last reply keeps the face talking for ``speaking_hang_s``: replies of one answer come one after
        another, without the hang the face flickers to idle at every boundary. ``cancelled`` drops that reply's
        envelope and, if nothing else sounds, shuts the mouth at once (≤ 80 ms, A25).
        """
        self.voice_seen(now)
        self._now = now
        edge = self._speech.on_event(event)
        if edge is True:
            self.theme.note_voice('robot', now)
        if event_outcome(event)[0] == 'cancelled':
            self.mouth.cancel(str(getattr(event, 'speech_id', '') or ''))
            if not self._speech.speaking:
                self._speech_hang_until = now
        elif edge is False:
            self._speech_hang_until = now + self.speaking_hang_s

    def on_envelope(self, speech_id: str, t0: float, frame_ms: int, levels, vowels, now: float) -> None:
        """Windows of a voice. On the radio it is a person far away: the face wakes as if spoken to, and at once,
        without the scene of waking up — the words are already sounding."""
        self.voice_seen(now)
        if speech_id.startswith(RADIO_SPEECH) and speech_id != self._radio:
            self._radio, self._asleep = speech_id, False
            self.note_utterance(now)
        self.mouth.add(speech_id, t0, frame_ms, levels, vowels, now)

    def on_music_state(self, raw: str, now: float) -> bool:
        ok = self.music.on_state(raw, now)
        if ok and self.music.playing:
            self._vibe_fact('music', _music_style(self.music.beat.bpm), now)
            self.theme.hold('music', _music_style(self.music.beat.bpm), now)
        elif ok:
            self._vibe_facts.pop('music', None)
            self.theme.drop('music')
        return ok

    def on_music_levels(self, values: Sequence[int], now: float) -> None:
        """Уровни играющей музыки по полосам (``/voice/music/levels``) — для эквалайзера."""
        self.levels.on_levels(values, now)

    def on_cmd_vel(self, linear_x: float, angular_z: float, now: float) -> None:
        self.drive.on_cmd(linear_x, angular_z, now)

    def on_battery(self, percent: Optional[float], status: int, now: float) -> None:
        self.battery.on_battery(percent, status, now)

    def set_rear(self, theme: str, seconds: float, now: float) -> bool:
        """Manual rear-light theme for ``seconds`` (FaceScene.rear, PR-3c); beats the calendar."""
        if theme not in R.THEMES:
            return False
        self._rear = (theme, now + min(max(seconds, 0.0), REQUEST_MAX_S))
        return True

    def rear_theme_at(self, now: float) -> str:
        if self._rear and now < self._rear[1]:
            return self._rear[0]
        if self.rear_theme != 'default':
            return self.rear_theme
        return calendar_rear(now, self.tz_offset_h) or 'default'

    def apply_face(self, slots: Mapping[str, str], seconds: float, now: float) -> None:
        """LLM face scene (§5.5.9) over the reflex for ``seconds`` (≤ 30); its ``rear`` slot sets the rear theme too.

        An accessory ask («надень очки» → ``eyes=shades``, «сними» → ``eyes=open``) is a strong push of the vibe
        ball, not a 30 s scene: the accessory then stays for the ball's curve (minutes), and a take-off drops it
        at once. The overlay itself still expires by ``FACE_SCENE_MAX_S``. An animation ask («гипножабу на постоянку» →
        ``vibe=hypnotoad``, #6099) is the same strong push: the animation then runs as the idle face for the ball's
        curve; ``vibe=off`` drops it at once.
        """
        seconds = min(max(float(seconds), 0.0), FACE_SCENE_MAX_S)
        slots = self._feedback(slots, now)
        asked = self._ask_accessory(slots, now)
        self._ask_animation(slots, now)
        # Аксессуар живёт на шаре. Сцена LLM с тем же слотом глаз перекрыла бы и «сними», и минуты после 30 с.
        # Слот vibe — просьба шару, не рисунок: оверлеем не показывается.
        # Пустая сцена (нет слотов) — по-прежнему оверлей: её ждут тесты DSL как «сцену покоя».
        shown = {k: v for k, v in slots.items() if not (asked and k == ACCESSORY) and k != VIBE_SLOT}
        self._overlay = (shown, now + seconds) if shown or not slots else None
        self._replay = True                 # a new scene replays from its start (a wink, the sunglasses drop)
        if slots.get('rear'):
            self.set_rear(REAR_OF_SLOT[slots['rear']], seconds, now)

    def clear_face(self) -> bool:
        """failed / silenced take the LLM scene (and its rear theme) off the face; True if there was one."""
        had = self._overlay is not None
        self._overlay, self._rear = None, None
        return had

    @property
    def silenced(self) -> bool:
        return self._silenced

    def _feedback(self, slots: Mapping[str, str], now: float) -> Mapping[str, str]:
        """React once on receipt. An explicit pulse from the caller always wins."""
        reactions = {'praise': (self.note_praise, 'sparkle'), 'blame': (self.note_blame, 'glitch')}
        response = reactions.get(slots.get('feedback', ''))
        if response is None:
            return slots
        note, pulse = response
        note(now)
        return {'fx': pulse, **slots}

    def note_praise(self, now: float) -> None:
        """Похвала — структурный факт, не разбор текста. Толчок разогрева, один раз за приход; тема — огонь на 30 с."""
        self.theme.note_feedback(True, now)
        if not self._ask_holds(now):
            self.vibe.hint('fire', now, self._feedback_at)

    def note_blame(self, now: float) -> None:
        """Ругань — структурный факт. Толчок сбоя, один раз за приход; тема — дождь на 30 с."""
        self.theme.note_feedback(False, now)
        if not self._ask_holds(now):
            self.vibe.hint('glitch', now, self._feedback_at)

    def on_head(self, left_deg: float, up_deg: float, now: float) -> None:
        """Голова оператора в шлеме: глаза идут за ней. За роботом есть человек — лицо не спит и не скучает."""
        self.gaze.lead(left_deg, up_deg, now)
        self._someone_at = now

    def set_silenced(self, silenced: bool) -> bool:
        """Silence scene is on the session stack (#3984): the face is the taped mouth until it ends; entering it takes
        the LLM scene and the requested reflex scene off. True if the state changed."""
        if silenced == self._silenced:
            return False
        self._silenced = silenced
        if silenced:
            self.clear_face()
            self._request = None
            self._perk_until = -math.inf
        return True

    def request(self, name: str, seconds: Optional[float], now: float) -> Optional[str]:
        """Show scene ``name`` (scene or v1 animation name) for ``seconds``; None if unknown."""
        scene = resolve(name, self.thinking_design)
        if scene is None:
            return None
        dur = REQUEST_DEFAULT_S if not seconds or seconds <= 0 else min(float(seconds), REQUEST_MAX_S)
        self._request = (scene, now + dur)
        # «Думаю» может прийти до первого кадра «слушаю». Только оно даёт векам закончить подъём.
        if scene == 'listening':
            self._perk_until = now + min(dur, LISTENING_PERK_S)
        elif SCENES[scene].group == 'thinking':
            self._perk_until = min(self._perk_until, now + dur)
        else:
            self._perk_until = -math.inf
        return scene

    @property
    def voiced(self) -> bool:
        """The last frame moved its lips by a voice: a reply or a song."""
        return self._cur is not None and self._cur[2].mouth_level is not None

    # -- choice ---------------------------------------------------------------
    def speaking(self, now: float) -> bool:
        self._now = now
        if self._speech.speaking or now < self._speech_hang_until:
            return True
        return now < self.mouth.until() + self.speaking_hang_s

    def _voice_alive(self, now: float) -> bool:
        return now - self._voice_seen < self.voice_timeout_s

    def _social_asleep(self, now: float) -> bool:
        """Nobody addressed it and the frame is empty for ``social_sleep_after_s``, and the music is off."""
        if self.music.scene(now) or not self._frame_clear:
            return False
        return now - self._someone_at >= self.social_sleep_after_s

    def _asleep_now(self, now: float) -> bool:
        asleep = not self._voice_alive(now) or self._social_asleep(now)
        if not asleep and self._asleep:
            self._wake_until = now + SCENES['wakeup'].period
        self._asleep = asleep
        return asleep

    def choose(self, now: float) -> Tuple[str, FaceContext]:
        rear = self.rear_theme_at(now)
        base = FaceContext(rear_theme=rear)
        if self._asleep_now(now):
            return 'sleep', base
        if now < self._wake_until:
            return 'wakeup', base
        gaze = self.gaze.gaze(now, self.speaking(now))
        if self._overlay and now >= self._overlay[1]:
            self._overlay = None
        if self._overlay:
            self._perk_until = -math.inf
            return DSL_KEY, self._dsl_context(self._overlay[0], gaze, rear, now)
        req = self._request[0] if self._request and now < self._request[1] else None
        if self.speaking(now):
            self._perk_until = -math.inf
            return 'talk', self._talking(gaze, rear, MOOD_OF.get(req, 'neutral'), now)
        if req:
            scene = 'listening' if now < self._perk_until else req
            ctx, backdrop = FaceContext(gaze_deg=gaze, rear_theme=rear), VIBE_IN_TALK.get(SCENES[scene].group)
            return scene, ctx if backdrop is None else self._with_vibe(ctx, now, backdrop)
        outside = self.drive.scene(now) or calendar_scene(now, self.tz_offset_h) or self.battery.scene(now)
        if outside:
            return outside, base
        if self._silenced:
            return _expression.silent_face(), FaceContext(gaze_deg=gaze, rear_theme=rear)
        return self._below_silence(gaze, rear, now)

    def _talking(self, gaze: Optional[float], rear: str, mood: str, now: float) -> FaceContext:
        """A reply: lips and eyes by the voice. A tone has colours of its own; a plain voice speaks in the colour of the
        vibe the face had a moment before."""
        heard = now + self.lead_s
        level, wide = self.mouth.pose(heard)
        ctx = FaceContext(gaze_deg=gaze, mouth_level=level, mouth_wide=wide, voice=self.mouth.voice(heard), mood=mood,
                          rear_theme=rear, clear_mouth=True)
        return self._with_vibe(ctx, now) if mood == 'neutral' else ctx

    def _below_silence(self, gaze: Optional[float], rear: str, now: float) -> Tuple[str, FaceContext]:
        """Музыка, аксессуар вайба, обычное лицо. Палитра вайба красится поверх, сцену не подменяет."""
        music = self.music.scene(now + self.lead_s)
        if music:
            name, bpm, beats = music
            ctx = FaceContext(bpm=bpm, beat_phase=beats, bands=self.levels.at(now), rear_theme=rear)
            if self.music.is_song:
                # Фон скрывает артикуляцию, а в проигрыше вспыхивал бы на каждой паузе; цвет вайба губам не мешает.
                return name, self._with_vibe(self._singing(ctx, now + self.lead_s), now, backdrop=False)
        else:
            accessory = self._vibe_accessory(gaze, rear, now) or self._vibe_animation(gaze, rear, now)
            if accessory is not None:
                return accessory
            ctx = FaceContext(gaze_deg=gaze, rear_theme=rear)
            name = self._idle(now)
        return name, self._with_vibe(ctx, now)

    def _singing(self, ctx: FaceContext, heard: float) -> FaceContext:
        """Губы и глаза по голосу песни; в проигрыше голоса нет - рот остаётся эквалайзеру."""
        pose = self.music.choir_pose(heard)
        if pose is None:
            return ctx
        level, wide, squint = pose
        return replace(ctx, mouth_level=level, mouth_wide=wide, choir_squint=squint, voice=self.music.choir_voice(heard))

    def _vibe_animation(self, gaze: Optional[float], rear: str, now: float) -> Optional[Tuple[str, FaceContext]]:
        """Анимация, которую шар держит вайбом (#6099), — сцена покоя, пока шар не вернётся к нейтрали."""
        held = held_animation(self.vibe.at(now))
        scene = resolve(held, self.thinking_design) if held else None
        return (scene, FaceContext(gaze_deg=gaze, rear_theme=rear)) if scene else None

    def _vibe_accessory(self, gaze: Optional[float], rear: str, now: float) -> Optional[Tuple[str, FaceContext]]:
        """Аксессуар шара — своя сцена DSL. Палитра и темп сцену не подменяют: их кладёт ``_with_vibe``."""
        slots = worn(self.vibe.at(now))
        if ACCESSORY not in slots:
            return None
        return DSL_KEY, self._dsl_context(slots, gaze, rear, now)

    def _with_vibe(self, ctx: FaceContext, now: float, backdrop: bool = True) -> FaceContext:
        """Colour of the vibe and, with ``backdrop``, its background: on music, on idle and through a conversation — a
        face that turned white at every word and blue after it did not look like one robot (29.12.2026). An explicit rear
        theme keeps its own lights.

        Шар (просьба) — полный стиль; нет его — тема обстановки (#6099): палитра растёт с уровнем темы, фон дышит
        волной (``face_theme.wave``) в доле уровня — накатывает и отпускает, а не горит ровно."""
        if ctx.tint is not None:
            return ctx
        style, level, gain = worn(self.vibe.at(now)), 1.0, None
        if not style.get('tint') and self.themes:
            theme, level = self.theme_at(now)
            style = slots_of(theme)
            gain = level * wave(now)
        tint = style.get('tint')
        if not tint:
            return ctx
        face = ctx.face
        if backdrop and 'bg' in style and ctx.rear_theme == 'default' and face is None:
            face = {'bg': style['bg']}
        return replace(ctx, tint=_faded(tint_of(tint, now), level), tint_slot=tint, face=face, bg_gain=gain)

    def theme_at(self, now: float) -> Tuple[str, float]:
        """Тема обстановки сейчас: пересчитать ночь, сезон и «никого», потом уровень."""
        alone = self._frame_clear and now - self._someone_at >= ALONE_AFTER_S
        self.theme.ambient(now, local_datetime(now, self.tz_offset_h), alone)
        return self.theme.at(now)

    def _vibe_fact(self, kind: str, style: str, now: float) -> None:
        """Один толчок на приход факта. Повтор того же факта шар не дёргает (кадр музыки — не новое событие)."""
        self._now = now
        if self._vibe_facts.get(kind) == style or self._ask_holds(now):
            return
        self._vibe_facts[kind] = style
        self.vibe.push(style, VIBE_HINT_STRENGTH, now)

    def _ask_holds(self, now: float) -> bool:
        """Явная просьба (очки, анимация вайбом) ещё держит шар: подсказки окружения её не перебивают — просьба
        сильнее подсказки. Факт, пропущенный так, не запоминается: следующий снимок толкнёт, когда просьба отпустит."""
        asked = self._vibe_facts.get('ask')
        vibe = self.vibe.at(now)
        return bool(asked) and asked != NEUTRAL and vibe.style == asked and not vibe.neutral()

    def _ask_accessory(self, slots: Mapping[str, str], now: float) -> bool:
        """Явная просьба про аксессуар — сильный толчок. Снять — стиль домой, слот уходит сразу.

        True — слот глаз был просьбой (надеть или снять), сцена LLM его не держит.
        """
        asked = accessory_of(slots, wearing=ACCESSORY in worn(self.vibe.at(now)))
        if asked is None:
            return False
        self._now = now
        self._vibe_facts['ask'] = asked
        self.vibe.push(NEUTRAL if asked == NEUTRAL else asked, ASK, now)
        return True

    def _ask_animation(self, slots: Mapping[str, str], now: float) -> bool:
        """«Гипножабу на постоянку» (слот ``vibe``) — сильный толчок шара к анимации; ``off`` — домой, сразу."""
        asked = animation_of(slots, holding=held_animation(self.vibe.at(now)) is not None)
        if asked is None:
            return False
        self._now = now
        self._vibe_facts['ask'] = asked
        self.vibe.push(asked, ASK, now)
        return True

    def _dsl_context(self, slots: Mapping[str, str], gaze: Optional[float], rear: str, now: float) -> FaceContext:
        heard = now + self.lead_s
        level, wide = self.mouth.pose(heard) if self.speaking(now) else (None, REST_WIDE)
        voice = VoiceNow() if level is None else self.mouth.voice(heard)
        slot = slots.get('tint')
        music = self.music.scene(heard)
        _, bpm, beats = music or (None, None, None)
        return FaceContext(gaze_deg=gaze, mouth_level=level, mouth_wide=wide, voice=voice, tint=tint_of(slot, now),
                           tint_slot=slot, rear_theme=rear, face=slots, bpm=bpm, beat_phase=beats,
                           bands=self.levels.at(now) if music else None, clear_mouth=level is not None)

    def _idle(self, now: float) -> str:
        if not self.key.startswith('idle_') or self.gaze.led(now) is not None:
            self._idle_since = now
        bored_for = SCENES['idle_bored'].period
        since = now - self._idle_since
        if since >= self.idle_bored_every_s + bored_for:
            self._idle_since = now
            return 'idle_stare'
        return 'idle_bored' if since >= self.idle_bored_every_s else 'idle_stare'

    # -- output ---------------------------------------------------------------
    def tick(self, now: float) -> Frame:
        if self.test_pattern:
            self.key = 'test_pattern'
            return sides_frame()
        key, ctx = self.choose(now)
        led = self.gaze.led(now)
        if led is not None and ctx.gaze_deg is not None:
            ctx = replace(ctx, gaze_up_deg=led[1])
        if key != self.key or self._cur is None or self._replay:
            self._replay = False
            self._prev = self._cur
            self._fade_at = now
            self._cur = (Scene(DSL_SPEC if key == DSL_KEY else SCENES[key]), now, ctx)
            self.key = key
            self._pulse = self._entries.enter(key, now)
        scene, start, _ = self._cur
        ctx = dressed(key, ctx, now - start, self._pulse)
        self._cur = (scene, start, ctx)
        frame = scene.frame(now - start, ctx)
        k = (now - self._fade_at) / self.crossfade_s if self.crossfade_s > 0 else 1.0
        if self._prev is not None and k < 1.0:
            p_scene, p_start, p_ctx = self._prev
            frame = blend(p_scene.frame(now - p_start, p_ctx), frame, float(np.clip(k, 0.0, 1.0)))
        elif k >= 1.0:
            self._prev = None
        return frame
