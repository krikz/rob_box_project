"""Имена из кода в тексте поста: читателю «find_person» ничего не говорит (заготовка дневника 20.12).

Сухая проба черновика на вторник дала тезис «Find_person v2: робот умеет подъехать к человеку…» — модель взяла
имя навыка из заголовка PR. Сеть не нужна.
"""

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_draft as draft  # noqa: E402
import studio_media as smedia  # noqa: E402
import studio_text as st  # noqa: E402

CLAIM = (
    "PR #6164 влит в develop: feat(nav): find_person v2 — "
    "подъехать к далёкому человеку и догнать по свежей встрече"
)
FACT = {"kind": "merged_pr", "key": "pr:6164", "claim": CLAIM, "source": "PR #6164 (u)"}
FACT["evidence"] = ["Подъезд до 2 м."]
TAIL = "\n\n#роббокс #навигация"
GOOD = "<b>Робот подъезжает к далёкому человеку</b>\n\nЕсли человек дальше, робот подъезжает ближе." + TAIL


def test_a_code_name_in_the_headline_is_a_problem_even_inside_code():
    plain = "<b>Find_person v2: робот умеет подъехать к человеку</b>\n\nРобот ищет человека по имени." + TAIL
    assert st.code_name_problems(plain) == ["в заголовке имя из кода «Find_person» — заголовок пишется словами"]
    coded = "<b><code>face_node</code> теперь спит</b>\n\nЛицо гаснет в тишине." + TAIL
    assert st.code_name_problems(coded) == ["в заголовке имя из кода «face_node» — заголовок пишется словами"]


def test_in_the_text_a_code_name_lives_only_inside_code():
    bare = "<b>Робот узнаёт людей</b>\n\nТема person_detections получила поле, и ROS_DOMAIN_ID тут ни при чём." + TAIL
    assert st.code_name_problems(bare) == [
        "в тексте имя из кода «ROS_DOMAIN_ID» — назови по-человечески или поставь в <code>",
        "в тексте имя из кода «person_detections» — назови по-человечески или поставь в <code>",
    ]
    coded = "<b>Робот узнаёт людей</b>\n\nТема <code>person_detections</code> получила поле." + TAIL
    assert st.code_name_problems(coded) == []
    block = "<b>Робот узнаёт людей</b>\n\n<pre>ros2 topic echo /person_detections</pre>" + TAIL
    assert st.code_name_problems(block) == []


def test_the_channel_handle_links_and_plain_words_are_not_code_names():
    body = (
        "<b>Робот едет сам</b>\n\nПодписывайтесь: @robbox_project. Код: github.com/krikz/rob_box_project, "
        '<a href="https://example.org/a_b_c">страница</a>. Режим «до-после» и слово_с_подчёркиванием — не код.' + TAIL
    )
    assert st.code_name_problems(body) == []
    assert st.code_name_problems("") == []


def test_the_post_check_carries_the_reason_to_the_retry(monkeypatch):
    """Текст с именем из кода не проходит проверку — модель получает причину и вторую попытку."""
    bad = "<b>Find_person v2: робот умеет подъехать к человеку</b>\n\nРобот ищет человека." + TAIL
    answers = [bad, GOOD]
    prompts = []

    def model(prompt, **kwargs):
        prompts.append(prompt)
        return {"body_html": answers.pop(0), "tags": ["#роббокс", "#навигация"]}

    monkeypatch.setattr(st, "call_minimax", model)
    assert "в заголовке имя из кода «Find_person» — заголовок пишется словами" in st.validate_post(
        bad, ["#роббокс", "#навигация"], [FACT], has_media=True, own_facts=[FACT]
    )
    produced, attempts = draft.write_text({"title": "t", "show": CLAIM, "fact_keys": ["pr:6164"]}, [FACT])
    assert attempts == 2 and produced["ok"] and produced["body_html"] == GOOD
    assert "Прошлая версия не прошла проверку кодом: в заголовке имя из кода «Find_person»" in prompts[1]


def test_reader_title_drops_a_leading_code_name():
    assert smedia.reader_title(CLAIM) == "Подъехать к далёкому человеку и догнать по свежей встрече"
    assert smedia.reader_title("PR #1 влит в develop: fix(face): face_node: лицо спит в тишине") == "Лицо спит в тишине"
    kept = "PR #2 влит в develop: feat(nav): робот объезжает человека — правило find_person не тронуто"
    assert smedia.reader_title(kept) == "Робот объезжает человека — правило find_person не тронуто", "только в начале"
    plain = "PR #3 влит в develop: feat(voice): голос-помощник — тише ночью"
    assert smedia.reader_title(plain) == "Голос-помощник — тише ночью", "дефис в слове — не имя из кода"
