"""Адаптер Химеры на ``BaseTTSProvider`` (#5492): текст → фразы IPA → закреплённый CLI → звук.

Движка в тестах нет: запуск CLI подменён - слоги фронт-энда ответом, речь отсчётами в stdout. Слоги в подмене -
настоящий вывод ``chimera syllables`` закреплённого SHA (снят 11.12.2026).
"""

from __future__ import annotations

import io
import json
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

from rob_box_dialog_host import tts_voice_registry as registry
from rob_box_mcp_tools.chimera_host.invoke import FAST, TIMBRES
from rob_box_voice.core.tts_pieces import START_AFTER_S
from rob_box_voice.tts_providers import ChimeraTTSProvider
from rob_box_voice.tts_providers.chimera import (ACUTE, SAMPLE_RATE, SPEECH_RATE, ChimeraError, body_of, ipa_of,
                                                 own_stressed, sentences, stressed)
from rob_box_voice.tts_providers.chimera_sound import GAIN, PIECES_S


def _syllable(text, onset, nucleus, stress=0, coda=(), word_end=False, phrase_end=False):
    def segments(items):
        return [{"ipa": item} if isinstance(item, str) else {"ipa": item[0], "dur": item[1]} for item in items]

    return {"text": text, "onset": segments(onset), "nucleus": {"ipa": nucleus, "stress": stress},
            "coda": segments(coda), "wordEnd": word_end, "phraseEnd": phrase_end}


SOFT = ("j", 0.025)  # мягкость согласного: короткий «j» после него

#: ``chimera syllables "Приве́т, я ро́бот"``
PRIVET = [
    _syllable("При", ["p", "ɾ", SOFT], "i"),
    _syllable("ве́т", ["v", SOFT], "e", stress=1, coda=["t"], word_end=True, phrase_end=True),
    _syllable("я", ["j"], "a", stress=1, word_end=True),
    _syllable("ро́", ["ɾ"], "o", stress=1),
    _syllable("бот", ["b"], "o", coda=["t"], word_end=True, phrase_end=True),
]
#: ``chimera syllables "Батаре́я во́семьдесят семь проце́нтов"``
BATTERY = [
    _syllable("Ба", ["b"], "a"), _syllable("та", ["t"], "a"), _syllable("ре́", ["ɾ", SOFT], "e", stress=1),
    _syllable("я", ["j"], "a", word_end=True),
    _syllable("во́", ["v"], "o", stress=1), _syllable("семь", ["s", SOFT], "e", coda=["m", SOFT]),
    _syllable("де", ["d", SOFT], "e"), _syllable("сят", ["s", SOFT], "a", coda=["t"], word_end=True),
    _syllable("семь", ["s", SOFT], "e", stress=1, coda=["m", SOFT], word_end=True),
    _syllable("про", ["p", "ɾ"], "o"), _syllable("це́н", ["ts"], "e", stress=1, coda=["n"]),
    _syllable("тов", ["t"], "o", coda=["f"], word_end=True, phrase_end=True),
]
#: ``chimera syllables "ва́нна"`` и ``"щё"``: долгие согласные фронт-энд отдаёт длительностью
LONG = [_syllable("ва́н", ["v"], "a", stress=1), _syllable("на", [("n", 0.105)], "a", word_end=True)]


# ── текст и IPA ────────────────────────────────────────────────────────────────────────────────────────────────────


def test_ipa_keeps_stress_softness_words_and_phrase_pauses():
    assert ipa_of(PRIVET) == "prʲivʲˈet, jˈa rˈobot"
    assert ipa_of(BATTERY) == "batarʲˈeja vˈosʲemʲdʲesʲat sʲˈemʲ protsˈentof"


def test_long_consonant_is_marked_long_and_a_real_yot_stays_a_yot():
    assert ipa_of(LONG) == "vˈanːa"
    assert ipa_of([_syllable("я", ["j"], "a", stress=1, word_end=True)]) == "jˈa"


def test_russian_r_is_a_trill():
    """Фронт-энд отдаёт «р» одним ударом языка (25 мс), и в речи он пропадает: «построил карту» — «поставил четыре»."""
    assert ipa_of([_syllable("рак", ["ɾ"], "a", stress=1, coda=["k"], word_end=True)]) == "rˈak"
    assert "ɾ" not in ipa_of(PRIVET + BATTERY)


def test_ipa_of_nothing_is_empty():
    assert ipa_of([]) == ""


@pytest.mark.parametrize("text, expected", [
    ("Привет! Я робот. Чем помочь?", ["Привет", "Я робот", "Чем помочь"]),
    ("Сегодня холодно — оденься теплее.", ["Сегодня холодно, оденься теплее"]),
    ("Раз, два; три: четыре", ["Раз, два, три, четыре"]),
    ("Он сказал «привет» (тихо)", ["Он сказал, привет, тихо"]),
    ("первая строка\nвторая строка", ["первая строка", "вторая строка"]),
    ("...", []),
    ("", []),
])
def test_sentences_become_phrases_of_the_engine(text, expected):
    assert sentences(text) == expected


def test_every_catalog_voice_is_a_body_of_the_engine():
    assert [body_of(voice) for voice in registry.voices_for("chimera")] == list(TIMBRES)
    assert body_of(registry.default_voice_for("chimera")) == "male"
    assert body_of("child") == "child"
    with pytest.raises(ChimeraError) as failure:
        body_of("Russian_ReliableMan")
    assert failure.value.reason == "unsupported_voice"


# ── ударения ───────────────────────────────────────────────────────────────────────────────────────────────────────


def _silero_like(text):
    """Расстановщик как у Silero: ``+`` перед ударной гласной, в том числе в словах из одной гласной."""
    table = {"Привет": "Прив+ет", "я": "+я", "робот": "р+обот", "говорю": "говор+ю", "голосом": "г+олосом",
             "химеры": "хим+еры", "на": "н+а", "ещё": "ещ+ё"}
    return " ".join(table.get(word.strip(",."), word) + word[len(word.rstrip(",.")):] for word in text.split())


def test_accent_marks_become_the_engine_stress_mark_after_the_vowel():
    text = stressed("Привет, я робот, говорю голосом химеры на ещё", _silero_like)
    assert text == f"Приве{ACUTE}т, я ро{ACUTE}бот, говорю{ACUTE} го{ACUTE}лосом химе{ACUTE}ры на ещё{ACUTE}"


def test_a_stress_mark_in_the_text_wins_over_the_accent():
    marked = f"молоко{ACUTE} и хлеб"
    assert stressed(marked, lambda text: pytest.fail("расстановщик не должен читать текст с ударениями")) == marked


def test_no_accent_or_a_failing_accent_leaves_the_text_alone():
    def broken(_text):
        raise RuntimeError("модель не загружена")

    assert stressed("Привет, робот", None) == "Привет, робот"
    assert stressed("Привет, робот", broken) == "Привет, робот"


@pytest.mark.parametrize("text, expected", [
    ("Говорю голосом Химера.", f"Говорю голосом Химе{ACUTE}ра."),
    ("говори химерой детским", f"говори химе{ACUTE}рой детским"),
    ("у химеры три тембра", f"у химе{ACUTE}ры три тембра"),
    ("Привет, я робот", "Привет, я робот"),  # частые слова движок знает сам
    (f"химе{ACUTE}ра и робот", f"химе{ACUTE}ра и робот"),  # ударения уже стоят: текст не трогается
])
def test_own_name_gets_its_stress_while_there_is_no_accent(text, expected):
    """Пока расстановщик не прогрет, движок читает «хИмера»: своё имя адаптер подсказывает сам."""
    assert own_stressed(text) == expected


# ── запуск движка ──────────────────────────────────────────────────────────────────────────────────────────────────


class _Running:
    """Запущенный движок: stdout отдаёт по кускам, как труба, и помнит, остановили ли его."""

    def __init__(self, sound: bytes, code: int, stderr: bytes):
        self.stdout, self.stderr = io.BytesIO(sound), io.BytesIO(stderr)
        self.code, self.killed, self.returncode = code, False, None

    def wait(self, timeout=None):
        self.returncode = self.code
        return self.code

    def kill(self):
        self.killed = self.killed or self.returncode is None

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.stdout.close()
        self.stderr.close()
        self.wait()


class _Engine:
    """Подмена CLI: слоги по тексту предложения; на речь — отсчёты в stdout, синус заданного пика."""

    def __init__(self, syllables=None, peak=0.35, fail=None, lead_s=0.0, tail_s=0.0, sound_s=0.1, stderr=b""):
        self.syllables = syllables or {}
        self.peak = peak
        self.fail = fail  # (команда, код) или исключение
        self.lead_s, self.tail_s = lead_s, tail_s  # нули по краям рендера, как у настоящего движка
        self.sound_s, self.stderr = sound_s, stderr
        self.calls, self.running = [], []

    def __call__(self, command, capture_output, timeout):
        self._asked(command)
        assert command[1] == "syllables", "речь адаптер слушает на ходу (popen)"
        if self.fail and self.fail[0] == "syllables":
            return SimpleNamespace(returncode=self.fail[1], stdout=b"", stderr=b"boom")
        said = json.dumps(self.syllables.get(command[2], []), ensure_ascii=False).encode()
        return SimpleNamespace(returncode=0, stderr=b"", stdout=said)

    def popen(self, command, stdout, stderr):
        self._asked(command)
        assert command[1:4] == ["render", "speech", "-"] and stdout == stderr == subprocess.PIPE
        if self.fail and self.fail[0] == "render":
            self.running.append(_Running(b"", self.fail[1], b"boom"))
        else:
            self.running.append(_Running(self.sound().tobytes(), 0, self.stderr))
        return self.running[-1]

    def _asked(self, command):
        self.calls.append(list(command[1:]))
        if isinstance(self.fail, BaseException):
            raise self.fail

    def sound(self):
        at = np.arange(int(self.sound_s * SAMPLE_RATE)) / SAMPLE_RATE
        tone = np.sin(2 * np.pi * 200 * at) * self.peak * 32767
        return np.concatenate([np.zeros(int(self.lead_s * SAMPLE_RATE)), tone,
                               np.zeros(int(self.tail_s * SAMPLE_RATE))]).astype("<i2")


class _Host:
    def __init__(self, refusal=""):
        self._refusal = refusal

    def refusal(self):
        return self._refusal

    def binary_path(self):
        return "/opt/chimera/chimera"


class _Log:
    def __init__(self):
        self.lines = []

    def info(self, line):
        self.lines.append(line)

    warning = info


def _provider(engine, host=None, accent=None, **kw):
    return ChimeraTTSProvider(logger=_Log(), host=host or _Host(), run=engine, popen=engine.popen, accent=accent,
                              **kw)


def test_synthesis_asks_syllables_per_sentence_and_renders_once_with_the_voice_body():
    engine = _Engine({"Привет, я робот": PRIVET, "Батарея восемьдесят семь процентов": BATTERY})
    audio = _provider(engine).synthesize_np("Привет, я робот. Батарея восемьдесят семь процентов!",
                                            voice="chimera_child")

    assert engine.calls[0] == ["syllables", "Привет, я робот"]
    assert engine.calls[1] == ["syllables", "Батарея восемьдесят семь процентов"]
    render = engine.calls[2]
    assert render[:2] == ["render", "speech"] and len(engine.calls) == 3
    assert render[3] == "prʲivʲˈet, jˈa rˈobot / batarʲˈeja vˈosʲemʲdʲesʲat sʲˈemʲ protsˈentof"
    assert render[4:] == ["child", FAST]
    assert audio.dtype == np.float32 and audio.ndim == 1 and len(audio) == pytest.approx(0.1 * SPEECH_RATE, abs=160)


def test_the_text_the_engine_got_is_in_the_log_with_its_stress_marks():
    """По строке лога видно, прогрет ли расстановщик: текст движку и число знаков ударения в нём."""
    marked = f"Приве{ACUTE}т, я ро{ACUTE}бот"
    with_marks = _provider(_Engine({marked: PRIVET}))
    with_marks.synthesize_np(marked)
    assert with_marks._logger.lines == [f"🦁 Химера читает (знаков ударения 2): «{marked}»"]

    plain = _provider(_Engine({"Привет": PRIVET[:2], "я робот": PRIVET[2:]}))
    plain.synthesize_np("Привет\n  я робот")  # перевод строки — граница фраз движка, в логе — пробел
    assert plain._logger.lines == ["🦁 Химера читает (знаков ударения 0): «Привет я робот»"]


def test_a_long_text_is_cut_in_the_log_and_read_whole():
    engine = _Engine({"Привет, я робот": PRIVET})
    provider = _provider(engine)
    text = "Привет, я робот. " * 20
    provider.synthesize_np(text)
    line = provider._logger.lines[0]
    assert line.endswith("…»") and len(line) < len(text)
    assert len([call for call in engine.calls if call[0] == "syllables"]) == 20


def test_a_text_the_engine_cannot_read_is_in_the_log_too():
    provider = _provider(_Engine())
    with pytest.raises(ChimeraError):
        provider.synthesize_np("?!")
    assert provider._logger.lines == ["🦁 Химера читает (знаков ударения 0): «?!»"]


@pytest.mark.parametrize("voice, body", [("chimera_male", "male"), ("chimera_child", "child")])
def test_the_voice_is_made_louder_by_its_own_steady_gain(voice, body):
    """Движок заметно тише облачных голосов. Усиление постоянное: до 27.12.2026 каждая фраза доводилась до пика 0,9, и
    один взрывной «п» делал всю фразу тише соседней."""
    quiet, loud = (
        _provider(_Engine({"Привет, я робот": PRIVET}, peak=peak)).synthesize_np("Привет, я робот", voice=voice)
        for peak in (0.05, 0.2))
    assert float(np.max(np.abs(quiet))) == pytest.approx(0.05 * GAIN[body], rel=0.02)
    assert float(np.max(np.abs(loud))) == pytest.approx(0.2 * GAIN[body], rel=0.02)


def test_default_voice_is_used_without_a_voice():
    engine = _Engine({"Привет, я робот": PRIVET})
    _provider(engine, default_voice="chimera_female").synthesize_np("Привет, я робот")
    assert engine.calls[-1][4] == "female"


def test_text_without_a_single_syllable_is_nothing_to_say():
    engine = _Engine()
    with pytest.raises(ChimeraError) as failure:
        _provider(engine).synthesize_np("?!")
    assert failure.value.reason == "nothing_to_say"
    assert not [call for call in engine.calls if call[0] == "render"]


@pytest.mark.parametrize("refusal", ["missing_binary", "sha_mismatch", "missing_data"])
def test_refusal_of_the_host_is_the_reason_and_nothing_is_launched(refusal):
    engine = _Engine({"Привет, я робот": PRIVET})
    provider = _provider(engine, host=_Host(refusal))
    assert provider.refusal() == refusal
    with pytest.raises(ChimeraError) as failure:
        provider.synthesize_np("Привет, я робот")
    assert failure.value.reason == refusal and engine.calls == []


def test_engine_failure_and_timeout_are_reasons_not_silence():
    failing = _provider(_Engine({"Привет, я робот": PRIVET}, fail=("render", 1)))
    with pytest.raises(ChimeraError) as failure:
        failing.synthesize_np("Привет, я робот")
    assert failure.value.reason == "engine_failed"

    slow = _provider(_Engine(fail=subprocess.TimeoutExpired("chimera", 60)))
    with pytest.raises(ChimeraError) as failure:
        slow.synthesize_np("Привет, я робот")
    assert failure.value.reason == "timeout"

    absent = _provider(_Engine(fail=FileNotFoundError("chimera")))
    with pytest.raises(ChimeraError) as failure:
        absent.synthesize_np("Привет, я робот")
    assert failure.value.reason == "launch_failed"


# ── звук по мере счёта ─────────────────────────────────────────────────────────────────────────────────────────────


TWO = {"Привет, я робот": PRIVET, "Батарея восемьдесят семь процентов": BATTERY}
LINE = "Привет, я робот. Батарея восемьдесят семь процентов!"


def test_the_first_piece_is_given_while_the_engine_still_counts_the_rest():
    """27.12.2026: первая фраза ждала полного счёта - 0,7 с в середине, 1,2 с у каждой десятой. Динамику есть что
    играть, когда движок отдал меньше полусекунды из трёх."""
    engine = _Engine(TWO, sound_s=3.0)
    pieces = _provider(engine).pieces(LINE, voice="chimera_child")
    assert engine.calls == []  # генератор: до первого запроса движок не запущен

    first = next(pieces)
    assert [call[0] for call in engine.calls] == ["syllables", "syllables", "render"]  # один рендер на реплику
    assert engine.calls[2][3:5] == ["prʲivʲˈet, jˈa rˈobot / batarʲˈeja vˈosʲemʲdʲesʲat sʲˈemʲ protsˈentof", "child"]
    assert first.dtype == np.float32 and PIECES_S[0] <= len(first) / SPEECH_RATE < PIECES_S[0] + 0.06
    heard = len(first) + sum(len(next(pieces)) for _ in range(2))
    assert heard >= START_AFTER_S * SPEECH_RATE
    assert engine.running[0].stdout.tell() < 0.5 * SAMPLE_RATE * 2, "первый звук ждал счёта всей реплики"
    assert heard + sum(map(len, pieces)) == pytest.approx(3.0 * SPEECH_RATE, abs=2 * 160)


def test_the_reply_in_pieces_is_the_same_sound_as_the_whole_one():
    provider = _provider(_Engine(TWO, sound_s=2.3, lead_s=0.05, tail_s=0.45))
    whole = provider.synthesize_np(LINE)
    assert np.array_equal(np.concatenate(list(provider.pieces(LINE))), whole)
    assert len(whole) == pytest.approx(2.3 * SPEECH_RATE, abs=2 * 160)  # нули движка по краям срезаны


def test_an_interrupted_reply_stops_the_engine():
    """Барж-ин: генератор закрыли - процесс движка остановлен, а не досчитывает реплику."""
    engine = _Engine(TWO, sound_s=3.0)
    pieces = _provider(engine).pieces(LINE)
    next(pieces)
    assert not engine.running[0].killed
    pieces.close()
    assert engine.running[0].killed and engine.running[0].stdout.closed


def test_a_finished_reply_is_not_killed_and_what_the_engine_did_not_say_is_in_the_log():
    engine = _Engine(TWO, stderr="warning: not said: 🙂".encode())
    provider = _provider(engine)
    list(provider.pieces(LINE))
    assert not engine.running[0].killed
    assert provider._logger.lines == [f"🦁 Химера читает (знаков ударения 0): «{LINE}»",
                                      "🦁 Химера: warning: not said: 🙂"]


def test_pieces_skip_a_sentence_without_syllables_and_refuse_a_text_without_any():
    engine = _Engine({"Привет, я робот": PRIVET})
    list(_provider(engine).pieces("Привет, я робот. 🙂. Привет, я робот."))
    assert engine.calls[-1][3] == "prʲivʲˈet, jˈa rˈobot / prʲivʲˈet, jˈa rˈobot"

    with pytest.raises(ChimeraError) as failure:
        next(_provider(_Engine()).pieces("?!"))
    assert failure.value.reason == "nothing_to_say"


def test_pieces_report_engine_failure_and_a_foreign_voice_as_reasons():
    with pytest.raises(ChimeraError) as failure:
        next(_provider(_Engine({"Привет, я робот": PRIVET}, fail=("render", 1))).pieces("Привет, я робот"))
    assert failure.value.reason == "engine_failed" and "boom" in str(failure.value)
    with pytest.raises(ChimeraError) as failure:
        next(_provider(_Engine(TWO)).pieces("Привет, я робот", voice="Russian_ReliableMan"))
    assert failure.value.reason == "unsupported_voice"


HUNG = """
import sys, time
open(sys.argv[1], "w").close()
sys.stdout.buffer.write(b"\\x10\\x20" * 14400)
sys.stdout.flush()
time.sleep(60)
"""


def test_an_engine_that_hangs_is_stopped_and_named(tmp_path):
    """Настоящий процесс вместо движка: пишет треть секунды звука и замолкает навсегда."""
    marker, started = tmp_path / "started", []

    def popen(command, stdout, stderr):
        started.append(subprocess.Popen([sys.executable, "-c", HUNG, str(marker)], stdout=stdout, stderr=stderr))
        while not marker.exists():
            time.sleep(0.01)
        return started[-1]

    provider = ChimeraTTSProvider(logger=_Log(), host=_Host(), run=_Engine(TWO), popen=popen, timeout_s=2.0)
    pieces = provider.pieces(LINE)
    assert len(next(pieces)) >= PIECES_S[0] * SPEECH_RATE
    with pytest.raises(ChimeraError) as failure:
        list(pieces)
    assert failure.value.reason == "timeout" and started[0].poll() is not None


def test_the_first_sound_is_not_awaited_for_minutes():
    """Движок завис - реплику через десять секунд читает следующий голос, а не через две минуты."""
    assert _provider(_Engine()).piece_timeout_s == 10.0


# ── подготовка текста ──────────────────────────────────────────────────────────────────────────────────────────────


def test_prepare_spells_numbers_and_puts_stress():
    provider = _provider(_Engine(), accent=lambda text: text.replace("процентов", "проц+ентов"))
    assert provider.prepare("Батарея 87%") == f"Батарея восемьдесят семь проце{ACUTE}нтов"


def test_prepare_without_accent_stresses_only_the_own_name():
    assert _provider(_Engine()).prepare("Говорю голосом Химера.") == f"Говорю голосом Химе{ACUTE}ра."


def test_prepare_with_accent_leaves_the_own_name_to_it():
    """Расстановщик ответил: своё имя ударяет он, вторым знаком адаптер слово не портит."""
    provider = _provider(_Engine(), accent=lambda text: text.replace("Химера", "Хим+ера").replace("голосом", "г+олосом"))
    assert provider.prepare("Говорю голосом Химера.") == f"Говорю го{ACUTE}лосом Химе{ACUTE}ра."


def test_chosen_voice_asks_to_warm_the_accent_and_the_parameter_turns_it_off():
    asked = []
    _provider(_Engine(), warm_accent=lambda: asked.append("warm")).chosen()
    assert asked == ["warm"]
    _provider(_Engine(), warm_accent=lambda: asked.append("off"), warm=False).chosen()
    _provider(_Engine()).chosen()  # прогревать нечем: просьба ничего не делает
    assert asked == ["warm"]


def test_prepare_leaves_the_beat_of_rap_to_the_verse():
    """#5542: такт в текст не пишется, строки куплета доходят до :meth:`verse_np` строками."""
    provider = _provider(_Engine())
    assert provider.prepare("раз два\nтри четыре", beat_s=0.5) == "раз два\nтри четыре"
    assert not provider._logger.lines


def test_capabilities_are_honest():
    capabilities = _provider(_Engine()).capabilities()
    assert capabilities.audio_format_pcm and capabilities.custom_endpoint
    assert not (capabilities.reads_digits or capabilities.sets_stress or capabilities.pause_markup
                or capabilities.streaming or capabilities.ssml)
