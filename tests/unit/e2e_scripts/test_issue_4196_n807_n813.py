# -*- coding: utf-8 -*-
"""#4196 (марафон-5, run 40801693422): n807 и n813 судят по сути, а не по артефакту харнесса.

* n807: ``SpeechEvent cancelled ... spoken_chars=0`` у реплики без ``started`` -- выброшенный пред-синтез при правке,
  не обрыв речи. Обрыв звучащей реплики по-прежнему красный. Повтор счёта (#4207) ловит ``no_repeat_numbers``.
* n813: фраза шага -- вопрос словами; ответ-команда «Молчу» красит шаг.
"""
from __future__ import annotations

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "scripts" / "e2e"))
sys.path.insert(0, str(REPO_ROOT / "scripts" / "ci" / "e2e"))

import e2e_tool_match as etm  # noqa: E402
import gen_night_marathon as gen  # noqa: E402

P = "[tts_node-5] [INFO] [1790801815.0]: "


def ev(kind: str, sid: str, tail: str = "") -> str:
    return f"{P}🗣️ SpeechEvent {kind} speech_id={sid} agent=tars epoch=1 text_len=93 {tail}".rstrip()


def tts(sid: str, text: str) -> str:
    return f"{P}🔊 TTS: speech_id={sid}, dialogue_id=None, batch=None 1/1, voice=default, lang=default, text={text!r}"


def log(*lines: str) -> str:
    return "\n".join(["✅ ПРИНЯТО: робот и после каждого числа добавляй слово шаг", *lines])


N807 = {"expected_tool_calls": [], "must_not_call": ["🛑 [interrupt]", "SpeechEvent cancelled"], "no_repeat_numbers": True}


def test_unspoken_presynth_cancel_is_not_a_failure():
    text = log(ev("queued", "ae101af6"), ev("cancelled", "ae101af6", "spoken_chars=0 reason=cancelled"))
    verdict = etm.step_verdict(N807, text)
    assert verdict["pass"], verdict["reason"]
    assert verdict["forbidden_calls"] == []


def test_cancel_of_a_sounding_segment_stays_red():
    for tail in ("spoken_chars=44 reason=stopped", "spoken_chars=0 reason=stopped"):
        text = log(ev("started", "91b3cb4b"), ev("cancelled", "91b3cb4b", tail))
        verdict = etm.step_verdict(N807, text)
        assert not verdict["pass"], tail
        assert verdict["forbidden_calls"] == ["SpeechEvent cancelled"], tail


def test_interrupt_decision_stays_red_even_with_unspoken_cancel():
    text = log(ev("cancelled", "ae101af6", "spoken_chars=0"), "🛑 [interrupt] stop via=interrupt_request")
    assert etm.step_verdict(N807, text)["forbidden_calls"] == ["🛑 [interrupt]"]


def test_drop_unspoken_cancels_keeps_other_lines():
    text = "\n".join([ev("started", "aaaaaaaa"), ev("cancelled", "bbbbbbbb", "spoken_chars=0"),
                      ev("cancelled", "aaaaaaaa", "spoken_chars=0"), ev("cancelled", "cccccccc", "spoken_chars=7")])
    kept = etm.drop_unspoken_cancels(text).split("\n")
    assert len(kept) == 3 and not any("bbbbbbbb" in line for line in kept)


def test_count_restart_after_edit_is_red_m5_shape():
    """Лог М5: 14-19 прозвучали, затем правка пошла с «девять» -- числа 14-19 дважды."""
    text = log(
        ev("started", "s4"), tts("s4", "Четырнадцать, пятнадцать, шестнадцать,"),
        ev("started", "s5old"), tts("s5old", "Семнадцать, восемнадцать, девятнадцать"),
        tts("ae101af6", "Один шаг, два шага, три шага, четыре шага, пять шагов, шесть шагов, семь шагов, восемь шагов."),
        ev("cancelled", "ae101af6", "spoken_chars=0 reason=cancelled"),
        ev("started", "s6"), tts("s6", "Девять шагов, десять шагов, одиннадцать шагов, двенадцать шагов, "
                                       "тринадцать шагов, четырнадцать шагов, пятнадцать шагов, шестнадцать шагов."),
        ev("started", "s7"), tts("s7", "Семнадцать шагов, восемнадцать шагов, девятнадцать шагов, двадцать шагов."),
    )
    verdict = etm.step_verdict(N807, text)
    assert not verdict["pass"]
    assert verdict["forbidden_calls"] == []  # отмена несказанного не причина
    assert "14 x2" in verdict["repeated_numbers"] and "19 x2" in verdict["repeated_numbers"]
    assert "1 x2" not in verdict["repeated_numbers"]  # несказанный пред-синтез не считается


def test_correct_continuation_is_green():
    text = log(
        ev("started", "s4"), tts("s4", "Четырнадцать, пятнадцать, шестнадцать,"),
        ev("started", "s5"), tts("s5", "Семнадцать шагов, восемнадцать шагов, девятнадцать шагов, двадцать шагов."),
        ev("finished", "s5", "spoken_chars=93"),
    )
    verdict = etm.step_verdict(N807, text)
    assert verdict["pass"], verdict["reason"]


def test_no_started_events_falls_back_to_robot_speech():
    text = log("🔊 TTS: speech_id=a1, text='Девять, десять'", "🔊 TTS: speech_id=a2, text='Девять, десять'")
    # без SpeechEvent started (v1/сухой лог) -- общий канал речи, повтор виден
    assert etm.repeated_numerals(text) == ["9 x2", "10 x2"]


def test_flag_off_does_not_check_numbers():
    text = log(ev("started", "a"), tts("a", "Девять, девять"))
    acc = {"expected_tool_calls": [], "must_not_call": []}
    assert etm.step_verdict(acc, text)["pass"]


def test_numeral_word_boundaries():
    text = log(ev("started", "a"), tts("a", "Опять одиночка, пять раз. Пять!"))
    assert etm.repeated_numerals(text) == ["5 x2"]


def test_n813_command_ack_is_not_an_answer_about_music():
    acc = {"expected_tool_calls": [], "must_not_call": [], "expected_keywords": [gen.SILENCE_STATE_ANSWER],
           "must_not_say": [gen.FALSE_FAILURE_PHRASE, gen.SILENCE_COMMAND_ACK]}
    ack = log(tts("a", "Молчу, Саша. Тишина так тишина."))
    verdict = etm.step_verdict(acc, ack)
    assert not verdict["pass"] and verdict["forbidden_said"] == [gen.SILENCE_COMMAND_ACK]
    for answer in ("Сейчас ничего не играет, Саша.", "Нет, сейчас тихо: музыку я выключил."):  # вторая - 31.12, насухо
        assert etm.step_verdict(acc, log(tts("b", answer)))["pass"], answer
    assert not etm.step_verdict(acc, log(tts("d", "Выключил музыку.")))["pass"]  # команда вместо ответа
    command_tikho = log(tts("c", "Тихо, Саша. Молчу."))
    assert not etm.step_verdict(acc, command_tikho)["pass"]


N807_CONTINUES = {"expected_tool_calls": [], "must_not_call": [], "count_continues": True}


def test_count_continuation_mechanism_4207():
    """Решение Шифу 04.11: счёт - речь. Продолжение не с единицы, подряд, со словом «шаг» после правки."""
    ok = log(ev("started", "a"), tts("a", "Семь."), ev("started", "b"), tts("b", "Восемь шаг, девять шаг, десять шаг."))
    assert etm.count_continuation_failures(ok) == []
    assert etm.step_verdict(N807_CONTINUES, ok)["pass"]
    restart = log(ev("started", "a"), tts("a", "Семь. Один шаг, два шага."))
    assert "count restarted from one after the edit" in etm.count_continuation_failures(restart)
    assert not etm.step_verdict(N807_CONTINUES, restart)["pass"]
    gap = log(ev("started", "a"), tts("a", "Семь. Девять шаг."))
    assert any("not consecutive" in f for f in etm.count_continuation_failures(gap))
    no_step = log(ev("started", "a"), tts("a", "Семь. Восемь, девять."))
    assert any("шаг" in f for f in etm.count_continuation_failures(no_step))
    silent = log(ev("started", "a"), tts("a", "Хорошо."))
    assert etm.count_continuation_failures(silent) == ["no count heard in the window"]


def test_step_word_once_at_the_end_is_not_the_edit_4342():
    """Ложно зелёный n807 12.12.2026 (запуск 48921012113): правка «после каждого числа добавляй слово шаг» пришла, а
    робот досчитал голыми числами и сказал «шаг.» отдельной репликой в конце. Слово обязано идти с числами."""
    wrong = log(
        ev("started", "a"), tts("a", "Двадцать шесть. Двадцать семь. Двадцать восемь. Двадцать девять. Тридцать."),
        ev("started", "b"), tts("b", "Тридцать один. Тридцать два. Тридцать три. Тридцать четыре. Тридцать пять."),
        ev("started", "c"), tts("c", "Тридцать шесть. Тридцать семь. Тридцать восемь. Тридцать девять. Сорок."),
        ev("started", "d"), tts("d", "шаг."),
    )
    failures = etm.count_continuation_failures(wrong)
    assert failures == ["word 'шаг' is spoken apart from the numbers: no number is followed by it"]
    assert not etm.step_verdict(N807_CONTINUES, wrong)["pass"]


def test_step_word_with_every_number_passes_in_both_live_forms_4342():
    """Обе формы живого сеанса 12.12 на ядре 0.7.46: «шестнадцать шаг» и «шестнадцать шагов» - слово при каждом числе.
    Реплика, синтезированная до правки, звучит в прежнем виде (О7) и шаг не красит."""
    for word in ("шаг", "шагов"):
        right = log(
            ev("started", "a"), tts("a", "Одиннадцать. Двенадцать. Тринадцать. Четырнадцать. Пятнадцать."),
            ev("started", "b"), tts("b", f"Шестнадцать {word}. Семнадцать {word}. Восемнадцать {word}."),
            ev("started", "c"), tts("c", f"Девятнадцать {word}. Двадцать {word}."),
        )
        assert etm.count_continuation_failures(right) == [], word
        assert etm.step_verdict(N807_CONTINUES, right)["pass"], word


def test_step_word_must_stay_with_the_numbers_to_the_end_4342():
    """Слово появилось и пропало - правка не удержалась: числа после первого «шаг» без него красят шаг. Числа ДО
    первого «шаг» не судятся, в том числе в одной реплике с ним («Семь. Восемь шаг, девять шаг.»), и форма модели
    «Восемь, шаг. Девять, шаг.» - тоже число со словом."""
    lost = log(
        ev("started", "a"), tts("a", "Шестнадцать шаг. Семнадцать шаг."),
        ev("started", "b"), tts("b", "Восемнадцать. Девятнадцать. Двадцать."),
    )
    assert etm.count_continuation_failures(lost) == [
        "word 'шаг' does not stay with the numbers: 3 of 5 numbers after the first 'шаг' are bare"]
    joined_line = log(ev("started", "a"), tts("a", "Семь. Восемь шаг, девять шаг, десять шаг."))
    assert etm.count_continuation_failures(joined_line) == []
    by_comma = log(ev("started", "a"), tts("a", "Восемь, шаг. Девять, шаг. Десять, шаг."))
    assert etm.count_continuation_failures(by_comma) == []
    assert etm._numbers_with_step("семь. восемь шаг, девять.\nшаг.") == [False, True, False]
