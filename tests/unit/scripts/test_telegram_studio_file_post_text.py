"""Пост по файлу Шифу: текст без оговорок о проверках, имён из кода и искажённых слов Шифу (разбор 20.12).

Ролик с рэпом: студия написала «химрой» вместо «химерой», «живую проверку на настоящем роботе пока не делали» под
видео с настоящим роботом и <code>chimera_perform</code>. Оговорку и имя модель взяла из справки по старой правке.
Сеть не нужна.
"""

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_draft as draft  # noqa: E402
import studio_file_post as file_post  # noqa: E402
import studio_jobs as jobs  # noqa: E402
import studio_text as st  # noqa: E402

NOTES = ["На видео робот исполняет рэп химерой"]  # пересказ, не слова Шифу
REFERENCE = {
    "kind": "merged_pr",
    "key": "pr:5100",
    "claim": "PR #5100 влит в develop: fix(dialog): «спой химерой» требует chimera_perform, не живое пение",
    "source": "PR #5100 (u)",
    "evidence": [
        "Живой прогон на роботе не делал.",
        "Фраза со стеблем «химер» идёт в отдельный инструмент пения.",
        "Семья формы: needs_tool=chimera_perform.",
    ],
}
OWN = {"kind": "shifu_file", "key": "file:351.mp4", "claim": "Товарищ Шифу прислал видео", "evidence": NOTES}
TAIL = "\n\n#роббокс #голос"
BAD = (
    "<b>Робот исполняет рэп химрой</b>\n\nВ ролике робот исполняет рэп химрой. Для этого есть отдельная функция "
    "<code>chimera_perform</code>.\n\nЖивую проверку на настоящем роботе пока не делали." + TAIL
)
GOOD = "<b>Робот исполняет рэп Химерой</b>\n\nВ ролике РОББОКС читает рэп голосом Химеры." + TAIL


def test_reference_keeps_what_the_function_is_and_drops_checks_and_code():
    reference = file_post.as_reference(REFERENCE)
    assert reference["claim"] == "Правка проекта: «спой химерой» требует, не живое пение"
    assert reference["evidence"] == ["Фраза со стеблем «химер» идёт в отдельный инструмент пения."]
    assert REFERENCE["evidence"][0] == "Живой прогон на роботе не делал.", "сам факт-событие не тронут"


def test_the_three_mistakes_of_the_rap_post_are_caught():
    problems = st.file_post_problems(BAD, NOTES, [OWN, file_post.as_reference(REFERENCE)])
    assert "слово «химрой» искажено — у Шифу «химерой»: напиши его, как у него" in problems
    checks = [problem for problem in problems if problem.startswith("про проверки в посте по присланному файлу")]
    assert len(checks) == 1 and "Живую проверку на настоящем роботе" in checks[0]
    assert "в посте по присланному файлу имён из кода нет совсем, даже в <code>: «chimera_perform»" in problems
    assert st.file_post_problems(GOOD, NOTES, [OWN]) == []


def test_word_forms_and_fixed_typos_are_not_distortions():
    assert st.distorted_words("Голос Химеры и рэп химерой", NOTES, []) == []
    assert st.distorted_words("Робота снимали, роботы молчали", ["робот говорит"], []) == []
    typo = ["Это демо гипрожабы"]  # Шифу опечатался, модель поправила по справке — это не искажение
    assert st.distorted_words("<b>Гипножаба на лице</b>", typo, [{"claim": "добавить «Гипножабу»"}]) == []
    assert st.distorted_words("<b>Гипнажаба на лице</b>", ["Это демо Гипножабы"], []) == [
        "слово «гипнажаба» искажено — у Шифу «гипножабы»: напиши его, как у него"
    ]


def test_checks_are_allowed_when_shifu_himself_talks_about_them():
    notes = ["Это проверка навигации в коридоре"]
    body = "<b>Проверка навигации в коридоре</b>\n\nРобот проходит коридор сам." + TAIL
    assert st.file_post_problems(body, notes, []) == []


def test_the_retry_gets_the_reason(monkeypatch):
    answers, prompts = [BAD, GOOD], []

    def model(prompt, **kwargs):
        prompts.append(prompt)
        return {"body_html": answers.pop(0), "tags": ["#роббокс", "#голос"]}

    monkeypatch.setattr(st, "call_minimax", model)
    idea = {"title": "t", "show": NOTES[0], "fact_keys": ["pr:5100"], "file_notes": NOTES}
    produced, attempts = draft.write_text(idea, [OWN, file_post.as_reference(REFERENCE)])
    assert attempts == 2 and produced["ok"] and produced["body_html"] == GOOD
    assert "слово «химрой» искажено — у Шифу «химерой»" in prompts[1]


def test_a_text_edit_keeps_the_file_checks(monkeypatch):
    monkeypatch.setattr(st, "call_minimax", lambda prompt, **kw: {"body_html": BAD, "tags": ["#роббокс", "#голос"]})
    record = {"title": "Рэп", "body_html": GOOD, "file_notes": NOTES, "media_choice": "inbox:351.mp4"}
    produced = jobs._produce(record, [OWN], "Сделай короче")
    assert any("искажено" in problem for problem in produced["problems"]) and not produced["ok"]


def test_compose_gives_the_model_a_clean_reference_and_keeps_the_words(monkeypatch):
    prompts = []

    def model(prompt, **kwargs):
        prompts.append(prompt)
        return {"body_html": GOOD, "tags": ["#роббокс", "#голос"]}

    monkeypatch.setattr(st, "call_minimax", model)
    intake = {"name": "351-file_16.mp4", "kind": "video", "notes": NOTES}
    post = file_post.compose(intake, [REFERENCE], [], {"seconds": 21, "sound": True})
    assert post["file_notes"] == NOTES and post["fact_dicts"] == [REFERENCE]
    prompt = prompts[0]
    assert "Правка проекта: «спой химерой» требует, не живое пение" in prompt
    assert "Живой прогон" not in prompt and "chimera_perform" not in prompt
    assert "О проверках (где проверено, где нет) не пиши вовсе" in prompt
