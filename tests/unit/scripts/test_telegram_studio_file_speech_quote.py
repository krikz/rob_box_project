"""Речь из ролика в посте — только пересказом: распознавание ошибается в словах (живая проба 20.12).

Модель процитировала приветствие робота как «только что разучился» — whisper расслышал «разнулся», а робот сказал
«проснулся». Цитата в посте значит «сказал ровно так», поэтому код её отбивает, а пересказ пропускает.
"""

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_file_look as look  # noqa: E402
import studio_file_post as file_post  # noqa: E402
import studio_text as st  # noqa: E402

HEARD = {"speech": "Привет, привет, только что разнулся готов к приключениям."}
FACT = file_post.file_fact({"name": "341.mp4", "kind": "video", "notes": ["Демо лица робота"]}, {"look": HEARD})
TAIL = "\n\n#роббокс #дневник"


def test_a_quote_of_the_recognised_speech_is_caught():
    body = "<b>Лицо робота</b>\n\nВ ролике робот говорит: «Привет, только что разучился и готов к приключениям»." + TAIL
    assert st.quoted_speech(body, [FACT]) == [
        "речь из ролика не цитируй — распознавание ошибается в словах; перескажи смысл: "
        "«Привет, только что разучился и готов к приключениям»"
    ]
    assert st.quoted_speech(body, [FACT]) == st.file_post_problems(body, ["Демо лица робота"], [FACT])


def test_a_retelling_and_short_names_pass():
    body = (
        "<b>Лицо робота</b>\n\nРобот здоровается и говорит, что готов к приключениям. Губы делают «бр-р-р», "
        "на лице — «Гипножаба», а потом «радужная вибрация губ»." + TAIL
    )
    assert st.quoted_speech(body, [FACT]) == []
    assert st.quoted_speech("«Привет, только что проснулся, готов к приключениям»", []) == [], "речи нет — и проверки"


def test_the_file_fact_keeps_the_speech_line_and_no_music_words():
    lines = file_post.file_fact({"name": "341.mp4", "notes": ["Демо"]}, {"seconds": 11, "sound": True, "look": HEARD})
    assert lines["evidence"][1] == "Ролик — 11 с, со звуком самой съёмки."
    assert lines["evidence"][2] == look.evidence(HEARD)[0]
    assert "музык" not in " ".join(lines["evidence"]), "«музыка не наложена» — Шифу в индикатор, не читателю"
