"""Агент студии знает очередь канала и просит другой порядок файлом, а переставляет код (#6310, слово Шифу 22.12:
студия — агент с инструментами, а не код, который учат каждой просьбе). Hermes и Telegram — подставки.
"""

import json
import subprocess
import sys
from datetime import timezone
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_agent as agent  # noqa: E402
import studio_queue as channel_queue  # noqa: E402

TITLES = {901: "Робот читает реп", 902: "Звонок телефона", 903: "Роботы поют хором"}
WORDS = "про хор хочу пораньше, а реп давай уже после праздников"
ANSWER = "Поставил хор вперёд, реп выйдет последним."


class Bot:
    def __init__(self):
        self.said = []

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML", reply_to=None):
        self.said.append((text, keyboard))
        return {"ok": True, "result": {"message_id": 700 + len(self.said)}}

    def edit_message_text(self, chat_id, message_id, text, keyboard=None, parse_mode="HTML"):
        return {"ok": True}

    def send_chat_action(self, chat_id, action):
        return {"ok": True}


@pytest.fixture
def home(tmp_path, monkeypatch):
    queue = tmp_path / "queue"
    queue.mkdir()
    slot = agent.cs.next_slot()
    for number, title in TITLES.items():
        stamp = slot.astimezone(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
        head = f"status: approved\nmedia:\nnot_before: {stamp}\nmessage_id:\nhashtags: #роббокс #дневник\nposted_at:"
        (queue / f"{number}-post.md").write_text(f"---\n{head}\n---\n<b>{title}</b>\n", encoding="utf-8")
        slot = agent.cs.next_slot(slot)
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(queue))
    monkeypatch.setenv("STUDIO_PUBLISH_LOCK", str(tmp_path / "publish.lock"))
    monkeypatch.setenv("STUDIO_TMP", str(tmp_path / "run"))
    monkeypatch.setattr(agent, "JOBS", tmp_path / "jobs")
    monkeypatch.setattr(agent, "engine_ready", lambda run=None: "")
    monkeypatch.setattr(agent, "sweep", lambda: 0)
    return tmp_path


def ask(home, order, prompts=None):
    """Просьба словами → агент с итогом ``order`` в out/queue.json (None — файла нет). Возвращает сообщения Шифу."""

    def hermes(cmd, **_kwargs):
        root = Path(cmd[cmd.index("--in") + 1])
        if prompts is not None:
            prompts.append((root / "prompt.md").read_text(encoding="utf-8"))
        (root / "out" / "answer.txt").write_text(ANSWER, encoding="utf-8")
        if order is not None:
            (root / "out" / "queue.json").write_text(order, encoding="utf-8")
        return subprocess.CompletedProcess(cmd, 0, "готово", "")

    bot = Bot()
    agent.handle(bot, home / "state.json", [WORDS], [], lambda *_: None, runner=hermes, quota=lambda: None)
    return bot.said[1:]  # первое — индикатор


def numbers():
    return [agent.lib.number_of(post) for post, _slot in channel_queue.current()]


def test_the_task_tells_the_agent_what_comes_out_and_when(home):
    prompts = []
    ask(home, None, prompts)
    (_post, slot), *_rest = channel_queue.current()
    assert f"- 901: {agent.lib.slot_text(slot)} — «Робот читает реп»" in prompts[0]
    assert '/out/queue.json: {"order": [номера подряд]}' in prompts[0]
    assert prompts[0].index("Очередь канала") < prompts[0].index(WORDS)


def test_the_agent_names_the_order_and_the_code_moves_the_posts(home):
    """Об итоге говорит код — порядком с диска. Слова агента «поставил…» до Шифу не доходят: их нечем проверить."""
    ((text, keyboard),) = ask(home, json.dumps({"order": [903, 902, 901]}))
    assert numbers() == [903, 902, 901]
    assert text.startswith("Переставил:") and ANSWER not in text
    assert keyboard["inline_keyboard"][0][0]["callback_data"] == "studio:queue:all:undo"


def test_the_agent_takes_a_post_off_and_orders_the_rest(home):
    with agent.cs.st.state_transaction(home / "state.json") as state:
        path = home / "queue" / "901-post.md"
        state["posts"] = {"p901": {"status": "approved", "body_html": "<b>Реп</b>", "queue_file": str(path)}}
    first, second = ask(home, json.dumps({"remove": [901], "order": [903, 902, 901]}))
    assert first[0].startswith("Снял с очереди: «Робот читает реп».") and second[0].startswith("Переставил:")
    assert numbers() == [903, 902] and ANSWER not in first[0] + second[0]


@pytest.mark.parametrize("order", ['{"order": [903, 777]}', '{"order": []}', '{"posts": [903]}', "[903]", "{не json"])
def test_an_order_that_does_not_match_the_queue_changes_nothing(home, order):
    assert ask(home, order) == [(channel_queue.UNCLEAR, None)]
    assert numbers() == [901, 902, 903]


def test_without_an_order_the_agent_just_answers(home):
    assert ask(home, None) == [(ANSWER, None)]
    assert numbers() == [901, 902, 903]


def test_an_empty_queue_is_said_to_the_agent(home):
    for path in (home / "queue").glob("*.md"):
        path.unlink()
    prompts = []
    ask(home, None, prompts)
    task = prompts[0].split("## Задача")[1]
    assert "Очередь канала пуста: одобренных постов нет." in task and '{"order"' not in task
