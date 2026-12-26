"""Адаптер Химеры на ``BaseTTSProvider`` (#5492): текст → фразы IPA → закреплённый CLI → звук.

Движка в тестах нет: запуск CLI подменён функцией, которая отвечает слогами фронт-энда и пишет WAV туда, куда
просил адаптер. Слоги в подмене — настоящий вывод ``chimera syllables`` закреплённого SHA (снят 11.12.2026).
"""

from __future__ import annotations

import json
import subprocess
import wave
from types import SimpleNamespace

import numpy as np
import pytest

from rob_box_dialog_host import tts_voice_registry as registry
from rob_box_mcp_tools.chimera_host.invoke import FAST, TIMBRES
from rob_box_voice.tts_providers import ChimeraTTSProvider
from rob_box_voice.tts_providers.chimera import (ACUTE, SAMPLE_RATE, SENTENCE_PAUSE_S, TARGET_PEAK, ChimeraError,
                                                 body_of, ipa_of, own_stressed, sentences, stressed,
                                                 without_edge_silence)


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


class _Engine:
    """Подмена CLI: слоги по тексту предложения, на рендер — WAV с синусом заданного пика."""

    def __init__(self, syllables=None, peak=0.35, fail=None, lead_s=0.0, tail_s=0.0):
        self.syllables = syllables or {}
        self.peak = peak
        self.fail = fail  # (команда, код) или исключение
        self.lead_s, self.tail_s = lead_s, tail_s  # нули по краям рендера, как у настоящего движка
        self.calls = []

    def __call__(self, command, capture_output, timeout):
        self.calls.append(list(command[1:]))
        kind = command[1]
        if isinstance(self.fail, BaseException):
            raise self.fail
        if self.fail and self.fail[0] == kind:
            return SimpleNamespace(returncode=self.fail[1], stdout=b"", stderr=b"boom")
        if kind == "syllables":
            return SimpleNamespace(returncode=0, stderr=b"",
                                   stdout=json.dumps(self.syllables.get(command[2], []), ensure_ascii=False).encode())
        stem = command[3]
        samples = (np.sin(np.linspace(0, 40 * np.pi, 4800)) * self.peak * 32767).astype("<i2")
        samples = np.concatenate([np.zeros(int(self.lead_s * SAMPLE_RATE), dtype="<i2"), samples,
                                  np.zeros(int(self.tail_s * SAMPLE_RATE), dtype="<i2")])
        with wave.open(f"{stem}.wav", "wb") as handle:
            handle.setnchannels(1)
            handle.setsampwidth(2)
            handle.setframerate(SAMPLE_RATE)
            handle.writeframes(samples.tobytes())
        return SimpleNamespace(returncode=0, stdout=b"wrote", stderr=b"")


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
    return ChimeraTTSProvider(logger=_Log(), host=host or _Host(), run=engine, accent=accent, **kw)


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
    assert audio.dtype == np.float32 and audio.ndim == 1 and len(audio) == 4800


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


def test_audio_is_brought_to_the_common_level():
    """Пик движка около 0,35: без выравнивания Химера заметно тише облачных голосов."""
    audio = _provider(_Engine({"Привет, я робот": PRIVET}, peak=0.35)).synthesize_np("Привет, я робот")
    assert float(np.max(np.abs(audio))) == pytest.approx(TARGET_PEAK, abs=1e-3)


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


# ── синтез по предложениям ─────────────────────────────────────────────────────────────────────────────────────────


TWO = {"Привет, я робот": PRIVET, "Батарея восемьдесят семь процентов": BATTERY}


def test_pieces_render_each_sentence_on_its_own_and_only_when_asked():
    """Первая фраза готова после двух запусков CLI: вторую движок читает, когда первую уже забрали играть."""
    engine = _Engine(TWO)
    pieces = _provider(engine).pieces("Привет, я робот. Батарея восемьдесят семь процентов!", voice="chimera_child")
    assert engine.calls == []  # генератор: до первого запроса движок не запущен

    first = next(pieces)
    assert [call[0] for call in engine.calls] == ["syllables", "render"]
    assert engine.calls[1][3:5] == ["prʲivʲˈet, jˈa rˈobot", "child"]
    assert first.dtype == np.float32 and len(first) == 4800

    second = next(pieces)
    assert engine.calls[2] == ["syllables", "Батарея восемьдесят семь процентов"]
    assert engine.calls[3][3:5] == ["batarʲˈeja vˈosʲemʲdʲesʲat sʲˈemʲ protsˈentof", "child"]
    assert len(second) == 4800 and next(pieces, None) is None and len(engine.calls) == 4


def test_pieces_bring_every_sentence_to_the_common_level_and_log_the_text_once():
    provider = _provider(_Engine(TWO, peak=0.35))
    text = "Привет, я робот. Батарея восемьдесят семь процентов"
    for piece in provider.pieces(text):
        assert float(np.max(np.abs(piece))) == pytest.approx(TARGET_PEAK, abs=1e-3)
    assert provider._logger.lines == [f"🦁 Химера читает (знаков ударения 0): «{text}»"]


def test_pieces_skip_a_sentence_without_syllables_and_refuse_a_text_without_any():
    engine = _Engine({"Привет, я робот": PRIVET})
    assert len(list(_provider(engine).pieces("Привет, я робот. 🙂. Привет, я робот."))) == 2

    with pytest.raises(ChimeraError) as failure:
        next(_provider(_Engine()).pieces("?!"))
    assert failure.value.reason == "nothing_to_say"


def test_pieces_report_engine_failure_and_a_foreign_voice_as_reasons():
    with pytest.raises(ChimeraError) as failure:
        next(_provider(_Engine({"Привет, я робот": PRIVET}, fail=("render", 1))).pieces("Привет, я робот"))
    assert failure.value.reason == "engine_failed"
    with pytest.raises(ChimeraError) as failure:
        next(_provider(_Engine(TWO)).pieces("Привет, я робот", voice="Russian_ReliableMan"))
    assert failure.value.reason == "unsupported_voice"


def test_pieces_come_without_the_silence_the_engine_puts_around_every_render():
    """Рендер движка: 0,05 с нулей, звук, 0,45 с нулей (замер 12.12.2026). Между кусками одной реплики эти нули
    сложились бы с паузой: её ставит тот, кто играет куски, а куски приходят без краёв."""
    engine = _Engine(TWO, lead_s=0.05, tail_s=0.45)
    whole = _provider(engine).synthesize_np("Привет, я робот")
    assert len(whole) == 4800 + int(0.5 * SAMPLE_RATE)  # одним рендером - как отдал движок
    for piece in _provider(engine).pieces("Привет, я робот. Батарея восемьдесят семь процентов"):
        assert len(piece) == 4800 and abs(float(piece[10])) > 0.0


def test_edge_silence_is_only_what_the_engine_added_not_a_quiet_sound():
    loud = np.full(4800, 0.5, dtype=np.float32)
    faint = np.full(480, 0.01, dtype=np.float32)  # вдох перед звуком и затухание после - звук, а не край
    padded = np.concatenate([np.zeros(2400, np.float32), faint, loud, faint, np.zeros(9600, np.float32)])
    assert len(without_edge_silence(padded)) == 480 + 4800 + 480
    silent = np.zeros(4800, dtype=np.float32)
    assert without_edge_silence(silent) is silent and len(without_edge_silence(silent[:100])) == 100


def test_the_first_piece_is_awaited_for_two_engine_launches():
    provider = _provider(_Engine(), timeout_s=7.0)
    assert provider.piece_timeout_s == pytest.approx(19.0)
    assert provider.sentence_pause_s == SENTENCE_PAUSE_S == 0.3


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
