"""Тесты scripts/dialog/turn_metrics.py на фрагменте реального лога 20.10 (ADR-0150 PR-0, #3684).

Фикстура ``fixtures/turns_2026-10-20.log`` — три куска лога voice-assistant (длинные строки обрезаны):
«покажи анимацию сон» (ход + вопрос «Как тебя зовут?»), «включи голос надежного мужика» (ложный отказ),
«робот» + бэклог (выдуманный отказ).
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "dialog"))

import logparse  # noqa: E402
import turn_metrics  # noqa: E402

FIXTURE = Path(__file__).resolve().parent / "fixtures" / "turns_2026-10-20.log"


@pytest.fixture(scope="module")
def turns():
    return logparse.load_turns(FIXTURE)


def test_three_turns_found(turns):
    assert [t.stt_text for t in turns] == [
        "робот покажи анимацию сон",
        "робот включи голос надежного мужика",
        "робот",
    ]


def test_llm_calls_counted_per_turn(turns):
    # по числу «🔎 LLM REQUEST START» между 🚀 и ✅ (сверено с grep по полному логу)
    assert [t.llm_calls for t in turns] == [3, 3, 3]


def test_tools_visible_taken_from_tools_line(turns):
    assert [t.tools_visible for t in turns] == [48, 48, 48]


def test_stt_to_first_tts_ms(turns):
    # 1792499884.657972345 - 1792499880.518573133
    assert turns[0].stt_to_first_tts_ms == pytest.approx(4139.4, abs=0.1)
    assert turns[1].stt_to_first_tts_ms == pytest.approx(4110.2, abs=0.1)
    assert turns[2].stt_to_first_tts_ms == pytest.approx(10161.4, abs=0.1)


def test_identity_question_counted_once_in_first_turn(turns):
    assert [len(turn_metrics.identity_questions(t)) for t in turns] == [1, 0, 0]


def test_backlog_entries_flushed_into_last_turn(turns):
    assert [t.backlog_entries for t in turns] == [0, 0, 1]


def test_tools_requested_parsed_from_turn_result(turns):
    assert turns[0].tools_requested == ["play_animation", "speak_text"]
    assert turns[1].tools_requested == ["set_voice"]
    assert turns[2].tools_requested == ["music_library"]


def test_percentile_linear_interpolation():
    assert turn_metrics.percentile([1, 2, 3, 4], 0.5) == 2.5
    assert turn_metrics.percentile([10], 0.95) == 10.0
    assert turn_metrics.percentile([], 0.5) is None
    assert turn_metrics.percentile([0, 100], 0.95) == pytest.approx(95.0)


def test_render_contains_a1_a2_a5_rows(turns):
    lines = logparse.read_lines(FIXTURE)
    text = turn_metrics.render(turns, lines)
    assert (
        "A1 `llm_calls`" in text
        and "A2 `stt_to_first_tts_ms`" in text
        and "A5 `prompt_tokens`" in text
    )
    assert "A5 `tools_visible`" in text
    assert "`identity_questions`" in text and "`backlog_entries`" in text


def test_retry_turn_inherits_stt_anchor(tmp_path):
    log = tmp_path / "retry.log"
    log.write_text(
        "\n".join(
            [
                "[command_node-8] [INFO] [100.000000000] [command_node]: 🎤 STT: робот включи свет",
                "[dialogue_node-4] [INFO] [100.100000000] [dialogue_node]: 🚀 [turn] calling process_input: user_input='a'",
                "[dialogue_node-4] 🔎 LLM REQUEST START provider=minimax",
                "[dialogue_node-4] [INFO] [101.000000000] [dialogue_node]: ✅ [turn] process_input returned: tools=[]",
                "[dialogue_node-4] [INFO] [101.100000000] [dialogue_node]: 🚀 [turn] calling process_input: user_input='b'",
                "[dialogue_node-4] 🔎 LLM REQUEST START provider=minimax",
                "[tts_node-5] [INFO] [103.000000000] [tts_node]: 🔊 TTS: speech_id=x, voice=default, text='Готово'",
            ]
        )
        + "\n",
        encoding="utf-8",
    )
    first, retry = logparse.load_turns(log)
    assert not first.retry and retry.retry
    assert first.stt_to_first_tts_ms is None
    assert retry.stt_to_first_tts_ms == pytest.approx(3000.0)


def _prompt_line(ts, tokens, over):
    return (
        f"[dialogue_node-4] [INFO] [{ts}] [dialogue_node]: 🧮 [prompt] tokens={tokens} estimated=False "
        f"provider=deepseek view=status system=3100 facts=0 window=400 snapshot=300 turn=20 tools=3500 over={over}"
    )


def test_prompt_tokens_per_llm_call_a5(tmp_path):
    """#3696: A5 — токены каждого вызова LLM хода из строки ``🧮 [prompt]`` и блоки сверх бюджета."""
    log = tmp_path / "a5.log"
    log.write_text(
        "\n".join(
            [
                "[command_node-8] [INFO] [100.0] [command_node]: 🎤 STT: робот который час",
                "[dialogue_node-4] [INFO] [100.1] [dialogue_node]: 🚀 [turn] calling process_input: user_input='a'",
                _prompt_line(100.2, 9000, "-"),
                _prompt_line(101.0, 13000, "system,tools"),
                "[dialogue_node-4] [INFO] [102.0] [dialogue_node]: ✅ [turn] process_input returned: tools=[]",
                "[command_node-8] [INFO] [110.0] [command_node]: 🎤 STT: робот привет",
                "[dialogue_node-4] [INFO] [110.1] [dialogue_node]: 🚀 [turn] calling process_input: user_input='b'",
                _prompt_line(110.2, 11000, "tools"),
                "[dialogue_node-4] [INFO] [111.0] [dialogue_node]: ✅ [turn] process_input returned: tools=[]",
            ]
        )
        + "\n",
        encoding="utf-8",
    )
    lines = logparse.read_lines(log)
    turns = logparse.split_turns(lines)
    assert [t.prompt_tokens for t in turns] == [[9000, 13000], [11000]]
    assert [t.prompt_over for t in turns] == [["system", "tools"], ["tools"]]
    text = turn_metrics.render(turns, lines)
    assert (
        "| A5 `prompt_tokens` на вызов LLM (порог p50 ≤ 12000, max ≤ 20000) | 3 | 11000 | 12800 | 13000 |"
        in text
    )
    assert "блоки сверх бюджета (`over=`, вызовов): system 1, tools 2." in text
    assert "9000,13000" in turn_metrics.render_per_turn(turns)


def test_prompt_mark_is_the_runtime_mark():
    """Маркер в скрипте — тот же, что пишет рантайм (``rob_box_dialog.context``): две копии строки сверены."""
    context = pytest.importorskip("rob_box_dialog.context")
    assert logparse.PROMPT_TOKENS_MARK == context.PROMPT_TOKENS_MARK


# -- v2-агрегат 📊 [turn] (#4354 / #4694): split_turns режет живой dialog_node без process_input -----------------

_V2_AGG = (
    "📊 [turn] turn_id=aa11bb22cc33 epoch=2 agent=personality stage=done status=ok "
    "latency_ms=5900 llm_calls=1 llm_provider=deepseek tokens=5200 reason=-"
)


def test_v2_aggregate_single_line_is_one_turn(tmp_path):
    """Одна строка ``📊 [turn]`` (формат turn_log.TurnAggregate) — один ход; process_input не нужен."""
    log = tmp_path / "v2_one.log"
    log.write_text(
        f"[dialog_node-3] [INFO] [1792750753.000000000] [dialog_node]: {_V2_AGG}\n",
        encoding="utf-8",
    )
    turns = logparse.split_turns(logparse.read_lines(log))
    assert len(turns) == 1
    assert turns[0].llm_calls == 1
    assert turns[0].agent == "personality"
    assert turns[0].start_line == turns[0].end_line == 1


def test_v2_aggregate_window_includes_stt_and_llm(tmp_path):
    """Окно v2: STT и LLM REQUEST до агрегата входят в ход; llm_calls берётся из строки 📊."""
    log = tmp_path / "v2_window.log"
    log.write_text(
        "\n".join(
            [
                "[stt_node-5] [INFO] [100.0] [stt_node]: 🎤 STT: робот который час",
                "[dialog_node-3] [INFO] [100.1] [dialog_node]: 🔎 LLM REQUEST START provider=deepseek",
                "[dialog_node-3] tools(12): get_current_time, say",
                "[dialog_node-3] [INFO] [100.2] [dialog_node]: Инструмент get_current_time выполнен успешно",
                f"[dialog_node-3] [INFO] [101.0] [dialog_node]: {_V2_AGG}",
                "[stt_node-5] [INFO] [110.0] [stt_node]: 🎤 STT: робот пока",
                "[dialog_node-3] [INFO] [110.1] [dialog_node]: 🔎 LLM REQUEST START provider=deepseek",
                (
                    "[dialog_node-3] [INFO] [111.0] [dialog_node]: 📊 [turn] turn_id=bb22cc33dd44 "
                    "epoch=2 agent=personality stage=done status=finished latency_ms=10 "
                    "llm_calls=2 llm_provider=deepseek tokens=100 reason=-"
                ),
            ]
        )
        + "\n",
        encoding="utf-8",
    )
    turns = logparse.split_turns(logparse.read_lines(log))
    assert len(turns) == 2
    assert turns[0].stt_text == "робот который час"
    assert (
        turns[0].llm_calls == 1
    )  # из агрегата, не «сколько REQUEST в окне после end-mark»
    assert turns[0].tools_visible == 12
    assert turns[0].tools_executed == ["get_current_time"]
    assert turns[1].stt_text == "робот пока"
    assert turns[1].llm_calls == 2


def test_v1_process_input_fixture_still_splits(turns):
    """Старая фикстура process_input по-прежнему даёт ходы (регрессия v1-пути)."""
    assert len(turns) == 3
    assert all(t.stt_text for t in turns)


def test_aggregate_mark_matches_runtime():
    """Копия маркера в logparse — та же строка, что turn_log.AGGREGATE_MARK."""
    turn_log = pytest.importorskip("rob_box_dialog.turn_log")
    assert logparse.TURN_AGGREGATE_MARK == turn_log.AGGREGATE_MARK


def test_v2_marks_match_runtime():
    """Строки, по которым режется ход v2, движок пишет такими же (``rob_box_dialog.turn``)."""
    turn = pytest.importorskip("rob_box_dialog.turn")
    source = Path(turn.__file__).read_text(encoding="utf-8")
    assert logparse.TURN_V2_MARK == turn.LOG_MARK
    assert turn.PICKUP_MARK.endswith(logparse.BACKLOG_FLUSH_MARKS[-1])
    for mark in (logparse.TURN_FORM_MARK, logparse.TIER1_MARK):
        assert mark.replace(turn.LOG_MARK, "{LOG_MARK}") in source


# -- границы хода v2: итог 📊 робот пишет раньше озвучки ---------------------------------------------------------------

#: Кусок ночного марафона 12.12 (голоса синтетические, длинные строки обрезаны): «удали эту песню» (вопрос тула),
#: «сыграй бит» (``🔊 TTS`` через 11 мс после ``📊``) и «заглуши» (команда кодом).
V2_FIXTURE = Path(__file__).resolve().parent / "fixtures" / "turns_v2_2026-12-12.log"


def _turns(tmp_path, *rows):
    """Ходы лога из строк ``(узел, время, текст)``."""
    log = tmp_path / "v2.log"
    log.write_text(
        "".join(f"[{node}-1] [INFO] [{ts:.3f}] [{node}]: {msg}\n" for node, ts, msg in rows),
        encoding="utf-8",
    )
    return logparse.load_turns(log)


def _said(text):
    return f"🔊 TTS: speech_id=x, voice=default, text='{text}'"


FORM = "🧭 [turn-v2] форма команды: закрыты=- пение=- тулы=- turn=a"
REQUEST = "🔎 LLM REQUEST START provider=deepseek"
END = "📊 [turn] turn_id=a epoch=1 agent=personality stage=done status=finished llm_calls=1 tokens=9"


def test_v2_reply_after_the_aggregate_belongs_to_its_turn():
    turns = logparse.load_turns(V2_FIXTURE)
    assert [t.stt_text for t in turns] == [
        "робот удали эту песню про енота из библиотеки",
        "а робот сыграй бит на синтезаторе коротко",
        "робот заглуши",
    ]
    assert [[text for _, text in t.tts_texts] for t in turns] == [
        ["Удалить «Енот-механик»? Скажи «да, удаляй»."],
        ["Включаю музыку."],
        ["Выключил музыку."],
    ]
    assert [t.tools_executed for t in turns] == [[], ["request_music"], ["stop_music"]]
    assert [t.stt_to_first_tts_ms for t in turns] == pytest.approx([1280.1, 2959.6, 241.0], abs=0.1)


def test_first_sound_is_the_reply_heard_not_the_tail_of_the_previous_turn(tmp_path):
    """A2 — до звука, а не до отправки в синтез. Живой прогон 52070446429 (27.12): 2871 мс до синтеза, 4064 до звука."""
    story, clock = _turns(
        tmp_path,
        ("dialog_node", 1, "🎤 STT: робот расскажи сказку"),
        ("dialog_node", 2, FORM),
        ("dialog_node", 3, END),
        ("tts_node", 4, "🔊 TTS: speech_id=aa1, voice=default, text='Жил-был енот.'"),
        ("tts_node", 4.1, "🔊 TTS: speech_id=aa2, voice=default, text='Конец.'"),
        ("tts_node", 5, "🗣️ SpeechEvent started speech_id=aa1 agent=personality"),
        ("dialog_node", 10, "🎤 STT: робот который час"),
        ("tts_node", 10.5, "🗣️ SpeechEvent started speech_id=aa2 agent=personality"),
        ("dialog_node", 11, FORM),
        ("dialog_node", 12, END),
        ("tts_node", 12.5, "🔊 TTS: speech_id=bb1, voice=default, text='Полдень.'"),
        ("tts_node", 14, "🗣️ SpeechEvent started speech_id=bb1 agent=personality"),
    )
    assert [story.stt_to_first_sound_ms, clock.stt_to_first_sound_ms] == pytest.approx([4000, 4000])
    assert "| A2 `stt_to_first_sound_ms`" in turn_metrics.render([story, clock], [])


def test_v2_tier1_commands_are_counted():
    lines = logparse.read_lines(V2_FIXTURE)
    assert "(команды кодом, 0 LLM): 1." in turn_metrics.render(logparse.split_turns(lines), lines)


def test_v2_someone_elses_phrase_is_not_a_turn(tmp_path):
    """Речь без обращения робот помечает строкой бэклога: ни якорь, ни граница хода."""
    first, second = _turns(
        tmp_path,
        ("dialog_node", 1, "🎤 STT: робот включи музыку"),
        ("dialog_node", 2, FORM),
        ("dialog_node", 3, END),
        ("dialog_node", 4, "🎤 STT: а он и правда умеет"),
        ("dialog_node", 4.01, "🗒️ [backlog] accumulated reason=no_wake entries=1"),
        ("mcp_server", 5, "✅ Инструмент request_music выполнен успешно"),
        ("tts_node", 6, _said("Включаю музыку.")),
        ("dialog_node", 7, "🎤 STT: робот потише"),
        ("dialog_node", 8, FORM),
        ("dialog_node", 9, END),
    )
    assert first.stt_text == "робот включи музыку"
    assert first.tools_executed == ["request_music"]
    assert first.stt_to_first_tts_ms == pytest.approx(5000)
    assert second.stt_text == "робот потише" and second.speeches == []


def test_v2_turn_by_occasion_has_no_phrase(tmp_path):
    """Встреча, приезд: фразы у хода нет — прошлую он не наследует, и времени ответа у него нет."""
    _, meeting = _turns(
        tmp_path,
        ("dialog_node", 1, "🎤 STT: робот привет"),
        ("dialog_node", 2, FORM),
        ("dialog_node", 3, END),
        ("tts_node", 4, _said("Привет!")),
        ("dialog_node", 60, FORM),
        ("dialog_node", 61, END),
        ("tts_node", 62, _said("О, новые лица.")),
    )
    assert (meeting.stt_text, meeting.retry, meeting.stt_to_first_tts_ms) == ("", False, None)
    assert [text for _, text in meeting.tts_texts] == ["О, новые лица."]


@pytest.mark.parametrize(
    "thinks", [FORM, "🧭 [turn-v2] tier1 kind=stop_all args={} turn=b"], ids=["llm", "tier1"]
)
def test_v2_phrase_said_during_the_previous_turn(tmp_path, thinks):
    """Человек заговорил, пока робот думал над прошлым: его фраза — якорь следующего хода, реплики не путаются."""
    story, stop = _turns(
        tmp_path,
        ("dialog_node", 1, "🎤 STT: робот расскажи сказку"),
        ("dialog_node", 2, FORM),
        ("dialog_node", 3, "🎤 STT: робот хватит"),
        ("dialog_node", 4, END),
        ("tts_node", 5, _said("Жил-был енот.")),
        ("dialog_node", 6, thinks),
        ("tts_node", 7, _said("Молчу.")),
        ("dialog_node", 8, END),
    )
    assert [story.stt_text, stop.stt_text] == ["робот расскажи сказку", "робот хватит"]
    assert [text for _, text in story.tts_texts] == ["Жил-был енот."]
    assert [text for _, text in stop.tts_texts] == ["Молчу."]
    assert stop.stt_to_first_tts_ms == pytest.approx(4000)


def test_v2_llm_of_another_node_is_not_a_turn(tmp_path):
    """Реплику диджея сочиняет ``mcp_server``: его вызов LLM окно хода не режет."""
    first, _ = _turns(
        tmp_path,
        ("dialog_node", 1, "🎤 STT: робот включи диджея"),
        ("dialog_node", 2, FORM),
        ("dialog_node", 3, END),
        ("mcp_server", 4, REQUEST),
        ("tts_node", 5, _said("Поехали!")),
        ("dialog_node", 6, REQUEST),
        ("dialog_node", 7, END),
    )
    assert [text for _, text in first.tts_texts] == ["Поехали!"]


def test_v2_backlog_pickup_is_given_to_the_llm(tmp_path):
    """Голое «робот» подхватывает сказанное раньше: ``n`` записей отдано LLM."""
    (turn,) = _turns(
        tmp_path,
        ("dialog_node", 1, "🎤 STT: робот"),
        ("dialog_node", 1.1, "🗒️ [backlog] pickup n=2 speakers=['0', '0'] turn=a"),
        ("dialog_node", 2, FORM),
        ("dialog_node", 3, END),
    )
    assert turn.backlog_entries == 2
