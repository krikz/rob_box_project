"""Картинка черновика — про сам пост (20.12).

Сессия 20.12 прислала пост «Робот засыпает, когда кадр пустой и вокруг тихо» (PR #4802, «… (#3780 C)») с таймлайном
пяти чужих PR того же дня: свой PR в таймлайн не попал — номер карточки с буквой не срезался и считался кухней, —
и таймлайн собрался из «остальных». Теперь таймлайн — только PR поста и PR той же темы, а когда их не хватает —
карточка самого поста.
"""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_media as smedia  # noqa: E402

POST = {
    "id": "p20261220-200",
    "fact_keys": ["pr:4802"],
    "tags": ["#роббокс", "#какэтоработает", "#дневник"],
    "body_html": (
        "<b>Робот засыпает, когда кадр пустой и вокруг тихо</b>\n\n"
        "Пока камера не видит никого и тишина длится 10 минут, лицо робота уходит в сон. Ничего не мигает, никого "
        "не зовёт — просто тихо спит, пока вокруг пусто.\n\n"
        "<blockquote expandable>Условие сна: пустой кадр и 10 минут тишины.</blockquote>\n\n"
        "#роббокс #какэтоработает #дневник"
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


# Факты сессии 20.12 (заголовки из журнала): пост — #4802, остальное — PR того же дня и английские PR лица.
FACTS = [
    merged(6472, "feat(quest): мостик называет, почему Nav2 сдался, — причина из итога цели", "2026-12-20T01:10:00Z"),
    merged(6469, "feat(nav): planwatch разбирает оценки DWB и журнал дерева Nav2 1.5", "2026-12-20T00:50:00Z"),
    merged(6467, "fix(nav): оверлеи RPP / MPPI / Smac под Nav2 1.5.4", "2026-12-20T00:40:00Z"),
    merged(4800, "feat(face): plasma and rain backgrounds under the features", "2026-11-17T18:02:11Z"),
    merged(4802, "feat(face): сон лица по пустому кадру и тишине 10 минут (#3780 C)", "2026-11-17T19:39:38Z"),
]


def test_card_number_with_a_letter_is_cut_from_the_line():
    assert smedia._short("сон лица по пустому кадру и тишине 10 минут (#3780 C)") == "сон лица по пустому кадру и тишине 10 минут"
    assert smedia._short("сброс ICP-одометрии (#4495, шаг 2) после потери") == "сброс ICP-одометрии после потери"
    events = smedia.timeline_events(FACTS, focus_keys=["pr:4802"])
    assert events[0]["pr"] == "#4802" and events[0]["text"] == "Сон лица по пустому кадру и тишине 10 минут"


def test_the_post_of_20_12_gets_its_own_card_not_a_stranger_timeline():
    assert smedia.timeline_spec(POST, FACTS) is None, "своего PR темы одного не хватает на таймлайн, чужие не годятся"
    assert smedia.options(POST, FACTS) == ["infographic:card"]
    spec = smedia.card_spec(POST, FACTS)
    assert spec["title"] == "Как это работает" and spec["subtitle"] == "17.11 · что поменялось в роботе"
    assert spec["headline"] == "Робот засыпает, когда кадр пустой и вокруг тихо"
    assert [line["text"] for line in spec["lines"]] == [
        "Пока камера не видит никого и тишина длится 10 минут, лицо робота уходит в сон.",
        "Условие сна: пустой кадр и 10 минут тишины.",
    ], "главная мысль — первое предложение после заголовка, цитата — деталь"
    assert all(line["source"] == smedia.TIMELINE_SOURCE and "tone" not in line for line in spec["lines"])
    assert all(smedia.is_public(text) for text in smedia.visible_text(spec))
    shown = " ".join(smedia.visible_text(spec))
    assert "Nav2" not in shown and "#4802" not in shown and "3780" not in shown


def test_a_timeline_of_the_same_topic_is_kept_and_reads_by_date():
    facts = FACTS + [merged(4790, "feat(face): лицо щурится на ярком свете (#3780 B)", "2026-11-15T10:00:00Z")]
    spec = smedia.timeline_spec(POST, facts)
    assert spec is not None
    assert [event["pr"] for event in spec["events"]] == ["#4790", "#4802"], "та же карточка, от старого к новому"
    assert [event["date"] for event in spec["events"]] == ["15.11", "17.11"]
    assert smedia.options(POST, facts) == ["infographic:card", "infographic:timeline"], "таймлайн — по кнопке «Медиа»"


def test_english_pr_titles_never_reach_the_picture():
    texts = [event["text"] for event in smedia.timeline_events(FACTS)]
    assert "Plasma and rain backgrounds under the features" not in texts
    assert texts[:3] == [
        "Мостик называет, почему Nav2 сдался, — причина из итога цели",
        "Planwatch разбирает оценки DWB и журнал дерева Nav2 1.5",
        "Оверлеи RPP / MPPI / Smac под Nav2 1.5.4",
    ]


def test_card_without_a_quote_takes_the_first_sentence_and_refuses_an_empty_post():
    post = dict(POST, body_html="<b>Лицо засыпает</b>\n\nДесять минут тишины — и лицо гаснет. Потом просыпается.\n\n#роббокс #дневник")
    spec = smedia.card_spec(post, FACTS)
    assert spec["lines"][0]["text"] == "Десять минут тишины — и лицо гаснет." and spec["title"] == "Как это работает"
    assert smedia.card_spec(dict(POST, body_html="без заголовка"), FACTS) is None
    assert smedia.card_spec(dict(POST, body_html="<b>Заголовок</b>\n\n#роббокс #дневник"), FACTS) is None
    long_head = "<b>" + "очень длинный заголовок " * 8 + "</b>\n\nМысль."
    assert smedia.card_spec(dict(POST, body_html=long_head), FACTS) is None


def test_card_renders_on_the_wide_canvas(tmp_path):
    pytest.importorskip("PIL")
    path, reason = smedia.render_card(POST, FACTS, tmp_path)
    assert reason == "" and path.name == "p20261220-200-card.png"
    from PIL import Image

    assert Image.open(path).size == (1280, 720)
    assert smedia.materialize("infographic:card", POST, FACTS, tmp_path) == (path, "")
