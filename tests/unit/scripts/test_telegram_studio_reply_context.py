"""Ответчик студии знает, что студия только что сделала с черновиком, и говорит, где результат (20.12).

Шифу нажал «Медиа», не увидел результата и спросил «и где?» — модель ответила про влитый PR: о нажатой кнопке
она не знала. На просьбу про звук ушла отписка «модель не дала ответа», а причина нигде не осталась.
"""

import json
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_studio as cs  # noqa: E402
import studio_jobs as jobs  # noqa: E402
import studio_reply as reply  # noqa: E402
import studio_state as st  # noqa: E402

DRAFT = {
    "id": "p20261220-246",
    "status": "proposed",
    "title": "Карточка «кто перед роботом»",
    "body_html": "<b>Робот теперь показывает, кто перед ним</b>\n\nКарточка на мостике. #роббокс",
    "message_id": 339,
    "message_kind": "media",
    "media_choice": "infographic:card",
    "media_path": "/run/media/p20261220-246-card.png",
    "last_done": {"at": "2026-12-20T09:12:42Z", "action": "media",
                  "result": "Готово: черновик с новым медиа (карточка поста) — следующим сообщением"},
}  # fmt: skip


class Indicator:
    def __init__(self, result="", failure=None):
        self.result, self.failure, self.message_id, self.edits = result, failure, 330, 6


def test_a_finished_job_leaves_what_was_done_in_the_state(tmp_path):
    path = tmp_path / "state.json"
    st.save_state(path, {"posts": {"p1": {"id": "p1", "last_error": {"reason": "старое"}}}})
    lines = []
    jobs.report(path, "p1", "media", Indicator("Готово: черновик с новым медиа — следующим сообщением"), 0.0, lines.append, True)
    record = st.load_state(path)["posts"]["p1"]
    assert record["last_done"]["action"] == "media" and "следующим сообщением" in record["last_done"]["result"]
    assert record["last_done"]["at"].endswith("Z") and "last_error" not in record
    jobs.report(path, "p1", "animate", Indicator(failure={"step": "Собираю ролик", "reason": "движок упал"}), 0.0, lines.append, False)
    record = st.load_state(path)["posts"]["p1"]
    assert record["last_error"]["reason"] == "движок упал" and record["last_done"]["action"] == "media", "удачное помним"


def test_the_prompt_says_what_was_done_and_where_the_result_is(monkeypatch, tmp_path):
    monkeypatch.setattr(reply, "session_facts", lambda: [])
    monkeypatch.setenv("STUDIO_TMP", str(tmp_path))
    prompt = reply.build_prompt("Так и где? Как посмотреть?", DRAFT, {})
    assert "Что студия сделала с этим черновиком и где результат:" in prompt
    assert "последнее удачное действие (20.12 09:12 UTC, кнопка «Медиа»): Готово: черновик с новым медиа" in prompt
    assert "ПОСЛЕДНЕЕ сообщение студии с кнопками в этом чате (message_id=339)" in prompt
    assert "сейчас в черновике: картинка — карточка поста" in prompt
    assert "спрашивает, где результат" in prompt and "предложи post" in prompt
    assert "Про влитые правки и PR в таком ответе не рассказывай" in prompt


def test_a_failure_an_approved_post_and_a_reel_are_named_plainly(monkeypatch, tmp_path):
    monkeypatch.setattr(reply, "session_facts", lambda: [])
    monkeypatch.setenv("STUDIO_TMP", str(tmp_path))
    inbox = tmp_path / "media" / "inbox"
    inbox.mkdir(parents=True)
    for name in ("268-Bondage_Fairies_-_1-0.mp3", "270-Cutsman.mp3"):
        (inbox / name).write_bytes(b"mp3")
    reel = dict(
        DRAFT,
        media_choice="reel:side_by_side/landscape:",
        media_path="/run/video/p-reel.mp4",
        last_motion={"template": "reel", "path": "/run/video/p-reel.mp4", "track": "268-Bondage_Fairies_-_1-0.mp3"},
        last_error={"at": "2026-12-20T10:01:29Z", "action": "video", "step": "Собираю ролик", "reason": "движок упал"},
    )
    prompt = reply.build_prompt("поставь что-нибудь поспокойнее", reel, {"music": {"path": "/x/270-Cutsman.mp3", "name": "270"}})
    assert "сейчас в черновике: ролик движком feed-studio, трек 268-Bondage_Fairies_-_1-0.mp3" in prompt
    assert "последняя неудача (20.12 10:01 UTC, ролик по просьбе): на шаге «Собираю ролик» — движок упал" in prompt
    assert "Треки студии для роликов: 268-Bondage_Fairies_-_1-0.mp3, 270-Cutsman.mp3" in prompt
    assert "Трек уже принят" not in prompt, "иначе модель обещает поставить тот самый трек, который просят сменить"
    approved = reply.build_prompt("когда выйдет?", dict(DRAFT, status="approved", not_before="2026-12-24T10:00:00Z"), {})
    assert "черновик ОДОБРЕН" in approved and "ПОСЛЕДНЕЕ сообщение" not in approved
    assert "выйдет 24.12 в 11:00 по GMT+1" in approved and "ближайший слот" not in approved, "срок — из записи поста"
    undated = reply.build_prompt("когда выйдет?", dict(DRAFT, status="approved"), {})
    assert "дату Шифу не называй" in undated, "срока в записи нет — модель дату не выдумывает"
    bare = reply.build_prompt("привет", {"id": "p1", "title": "черновик"}, {})
    assert "Что студия сделала с этим черновиком и где результат:" not in bare, "у черновика без действий раздела нет"


def test_a_silent_model_is_asked_again_and_the_reason_goes_to_the_journal(monkeypatch, capsys):
    answers = [
        subprocess.CompletedProcess([], 2, "", "Ответ не прошёл проверку: в ответе номер PR\n"),
        subprocess.CompletedProcess([], 0, json.dumps({"answer": "Картинка — в последнем сообщении.", "offer": "post"}), ""),
    ]
    monkeypatch.setattr(cs.subprocess, "run", lambda cmd, **kwargs: answers.pop(0))
    raw = cs.run_reply_agent("и где?", "p1")
    assert cs.split_reply(raw) == ("Картинка — в последнем сообщении.", "post") and not answers
    assert "ответчик: попытка 1 без ответа — Ответ не прошёл проверку: в ответе номер PR" in capsys.readouterr().err

    monkeypatch.setattr(cs.subprocess, "run", lambda cmd, **kwargs: subprocess.CompletedProcess(cmd, 1, "", ""))
    assert cs.run_reply_agent("и где?") == ""
    assert capsys.readouterr().err.count("без ответа — код 1, вывода нет") == 2


def test_when_the_model_stays_silent_the_owner_is_told_it_is_a_fault_not_a_refusal(tmp_path, monkeypatch):
    path = tmp_path / "state.json"
    st.save_state(path, {"posts": {"p20261220-246": dict(DRAFT, active_at=1.0)}})
    monkeypatch.setattr(cs, "run_reply_agent", lambda text, draft_id: "")
    sent = []

    class Bot:
        def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML", reply_to=None):
            sent.append(text)
            return {"ok": True, "result": {"message_id": 500}}

        def edit_message_text(self, chat_id, message_id, text, keyboard=None, parse_mode="HTML"):
            sent.append(text)
            return {"ok": True}

    assert cs.reply_to_shifu(Bot(), path, "что там?", out=lambda _line: None)
    assert "сбой студии, а не отказ" in sent[-1] and "«другой трек»" in sent[-1] and "пришлёт черновик заново" in sent[-1]
