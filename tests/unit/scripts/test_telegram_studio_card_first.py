"""Первая картинка черновика — карточка самого поста; на ней главная мысль и где проверено (20.12).

Черновик о карточке «кто перед роботом» дважды пришёл с таймлайном пяти правок мостика, и оба раза картинку
сменили кнопкой «Медиа» через 6 и 20 секунд. А на карточке поста стояло начало раскрывающейся цитаты —
«Проверили в VR-эмуляторе и на пульте», — что изменилось, оставалось в подписи.
"""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_media as smedia  # noqa: E402

POST = {
    "id": "p20261220-246",
    "fact_keys": ["pr:6166"],
    "tags": ["#роббокс", "#какэтоработает", "#честность"],
    "body_html": (
        "<b>Робот теперь показывает, кто перед ним</b>\n\n"
        "На экране мостика и цветной камеры пульта появилась карточка с фотографией, именем, кличкой и числом "
        "встреч. На «Потолке» и «Плане» карточки нет.\n\n"
        "Робот выбирает самого крупного узнанного человека. Через 3 секунды без узнанного лица карточка исчезает.\n\n"
        "<blockquote expandable>Проверили в VR-эмуляторе и на пульте. Например, карточка показывала «Вася · 3 "
        "встречи». В шлеме и на настоящем роботе пока не проверяли.</blockquote>\n\n"
        "#роббокс #какэтоработает #честность"
    ),
}


def merged(number, title, at):
    return {
        "kind": "merged_pr",
        "key": f"pr:{number}",
        "claim": f"PR #{number} влит в develop: {title}",
        "source": f"PR #{number} (https://github.com/krikz/rob_box_project/pull/{number})",
        "merged_at": at,
    }


FACTS = [
    merged(5583, "feat(quest): журнал сеанса — вход, закрытие с причиной", "2026-12-12T10:00:00Z"),
    merged(5584, "fix(quest): шейдер карты пола собирается до входа в консоль", "2026-12-12T11:00:00Z"),
    merged(6166, "feat(quest): карточка «кто перед роботом» на видео мостика и пульта (#5767)", "2026-12-17T21:47:43Z"),
]


def test_the_post_card_comes_first_and_the_timeline_waits_for_the_button():
    assert smedia.timeline_spec(POST, FACTS) is not None, "правки той же области есть — таймлайн собрать можно"
    assert smedia.options(POST, FACTS) == ["infographic:card", "infographic:timeline"]
    assert smedia.next_option(dict(POST, media_choice="infographic:card"), FACTS) == "infographic:timeline"


def test_the_card_says_what_changed_then_a_detail_then_where_it_was_checked():
    spec = smedia.card_spec(POST, FACTS)
    assert spec["headline"] == "Робот теперь показывает, кто перед ним" and spec["title"] == "Как это работает"
    assert [(line["text"], line.get("tone")) for line in spec["lines"]] == [
        ("На экране мостика и цветной камеры пульта появилась карточка с фотографией, именем, кличкой и числом встреч.", None),
        ("Робот выбирает самого крупного узнанного человека.", None),
        ("В шлеме и на настоящем роботе пока не проверяли.", "note"),
    ]  # fmt: skip
    assert all(smedia.is_public(text) for text in smedia.visible_text(spec))


def test_when_space_is_short_the_detail_goes_before_the_honest_note():
    two = smedia.card_spec(POST, FACTS, max_lines=2)["lines"]
    assert [line.get("tone") for line in two] == [None, "note"] and two[0]["text"].startswith("На экране мостика")
    one = smedia.card_spec(POST, FACTS, max_lines=1)["lines"]
    assert len(one) == 1 and one[0]["text"].startswith("На экране мостика")


def test_a_positive_check_is_shown_when_nothing_is_left_unchecked():
    body = "<b>Робот объезжает человека</b>\n\nТеперь он ждёт и едет дальше. Проверили на стенде и на роботе.\n\n#роббокс"
    lines = smedia.card_spec(dict(POST, body_html=body), FACTS)["lines"]
    assert [(line["text"], line.get("tone")) for line in lines] == [
        ("Теперь он ждёт и едет дальше.", None),
        ("Проверили на стенде и на роботе.", "note"),
    ]
    plain = "<b>Робот ждёт</b>\n\nОн стоит, пока не увидит человека.\n\n#роббокс"
    assert [line.get("tone") for line in smedia.card_spec(dict(POST, body_html=plain), FACTS)["lines"]] == [None]


def test_three_lines_render_and_a_fourth_is_refused(tmp_path):
    pytest.importorskip("PIL")
    import infographic

    path, reason = smedia.render_card(POST, FACTS, tmp_path)
    assert reason == "" and path.name == "p20261220-246-card.png"
    spec = smedia.card_spec(POST, FACTS)
    spec.pop("background")
    spec["lines"].append({"text": "Четвёртая строка.", "source": smedia.TIMELINE_SOURCE})
    with pytest.raises(infographic.SpecError):
        infographic.render(spec, "wide")


def test_a_crowded_card_drops_lines_until_it_fits():
    pytest.importorskip("PIL")
    import infographic

    long_sentence = "Очень длинная мысль про то, как робот выбирает человека перед собой, " * 2 + "и не прыгает между людьми."
    body = (
        "<b>" + "Робот теперь показывает на видео мостика и пульта, кто именно сейчас стоит перед ним в кадре" + "</b>\n\n"
        + long_sentence + "\n\n" + long_sentence.replace("Очень", "Ещё одна очень") + "\n\n"
        "<blockquote expandable>" + long_sentence.replace("Очень длинная мысль", "На роботе пока не проверяли длинную мысль")
        + "</blockquote>"
    )  # fmt: skip
    post = dict(POST, body_html=body)
    full = smedia.card_spec(post, FACTS)
    assert len(full["lines"]) == 3
    with pytest.raises(infographic.LayoutError):
        infographic.render({key: value for key, value in full.items() if key != "background"}, "wide")
    fitted = smedia.fitting_card_spec(post, FACTS)
    assert 1 <= len(fitted["lines"]) < 3
    infographic.render({key: value for key, value in fitted.items() if key != "background"}, "wide")


def test_the_robot_checking_a_point_is_not_a_note_about_testing():
    """20.12, пост о поиске человека: «За один поиск он проверяет точку не больше 2 раз» встало оговоркой о проверке,
    а «Проверяли на стенде HIL» — обычной мыслью. Оговорка — про испытание правки, а не про то, что проверяет робот."""
    body = (
        "<b>РОББОКС теперь умеет догонять человека по свежей встрече</b>\n\n"
        "Робот сначала ищет знакомого поблизости. Если во время поиска записали новую встречу, он едет к её точке.\n\n"
        "<blockquote expandable>Проверяли на стенде HIL 17.12. За один поиск он проверяет точку не больше 2 раз.</blockquote>\n\n"
        "#роббокс #навигация #дневник"
    )
    lines = smedia.card_spec(dict(POST, body_html=body), FACTS)["lines"]
    assert [(line["text"], line.get("tone")) for line in lines] == [
        ("Робот сначала ищет знакомого поблизости.", None),
        ("Если во время поиска записали новую встречу, он едет к её точке.", None),
        ("Проверяли на стенде HIL 17.12.", "note"),
    ], "один абзац — вторая мысль из его же второго предложения"
    for phrase in ("Робот проверяет точку дважды.", "Он проверит дверь и поедет дальше."):
        assert not smedia.CHECK_RE.search(phrase), phrase
    for phrase in ("Проверено на стенде.", "На роботе не испытывали.", "Проверка в симуляторе прошла.", "В шлеме не проверяли."):
        assert smedia.CHECK_RE.search(phrase), phrase
