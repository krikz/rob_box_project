"""Цитата в посте — слово в слово, как в фактах (разбор 20.12).

Сухой прогон утреннего черновика дневника: модель переписала цитату из описания PR с опечаткой — «у точки
аудиотория 101» вместо «у точки аудитория 101». Цитата значит «сказал ровно так». Сеть не нужна.
"""

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_text as st  # noqa: E402

FACT = {
    "kind": "merged_pr",
    "key": "pr:6164",
    "claim": "PR #6164 влит в develop: feat(nav): подъехать к далёкому человеку",
    "source": "PR #6164 (u)",
    "evidence": [
        "Доработка по стенду HIL 17.12: «Роббокс, найди Максима» → «Не нашёл: Максим. Последний раз видел только что "
        "у точки аудитория 101»."
    ],
}
TAIL = "\n\n#роббокс #навигация"


def test_a_quote_with_a_typo_is_caught():
    body = (
        "<b>Робот ищет человека</b>\n\n<blockquote expandable>«Роббокс, найди Максима» — «Не нашёл: Максим. Последний "
        "раз видел только что у точки аудиотория 101».</blockquote>" + TAIL
    )
    problems = st.distorted_quotes(body, [FACT])
    assert problems == [
        "цитата не слово в слово: «Не нашёл: Максим. Последний раз видел только что у точки аудиотория 101» — "
        "в фактах «Не нашёл: Максим. Последний раз видел только что у точки аудитория 101»"
    ]
    assert problems[0] in st.validate_post(body, ["#роббокс", "#навигация"], [FACT], has_media=True, own_facts=[FACT])


def test_exact_quotes_retellings_and_own_quotes_pass():
    said = "«Не нашёл: Максим. Последний раз видел только что у точки аудитория 101»"
    exact = "<b>Робот ищет человека</b>\n\n" + said + "." + TAIL
    assert st.distorted_quotes(exact, [FACT]) == []
    yo = exact.replace("нашёл", "нашел")
    assert st.distorted_quotes(yo, [FACT]) == [], "«ё» и «е» — не искажение"
    retold = "<b>Робот ищет человека</b>\n\nРобот говорит, что не нашёл Максима и где видел его последний раз." + TAIL
    assert st.distorted_quotes(retold, [FACT]) == []
    own = "<b>Лицо робота</b>\n\nНа губах робота «радужная вибрация от центра» и «бр-р-р»." + TAIL
    assert st.distorted_quotes(own, [FACT]) == [], "своя цитата модели ни на что не похожа — не искажение"
    assert st.distorted_quotes(exact, []) == []
