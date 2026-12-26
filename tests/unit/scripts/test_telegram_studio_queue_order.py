"""Перестановка очереди канала по слову Шифу: сроки в файлах, записи черновиков, кнопки (#6310, разбор 24.12).

Шифу одобрил пост про хор, студия поставила его за четырьмя другими. «Поставь этот пост раньше» она не умела:
переставлял человек, руками в двух местах — в файлах очереди и в состоянии. Сеть не нужна, Telegram — подставка.
"""

import fcntl
import sys
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402
import channel_studio as cs  # noqa: E402
import studio_queue as queue  # noqa: E402
import studio_state as st  # noqa: E402

UTC = timezone.utc
TITLES = {901: "Робот читает реп", 902: "Звонок телефона", 903: "Склад в 3D", 904: "Роботы поют хором"}


class Bot:
    def __init__(self):
        self.said = []

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML", reply_to=None):
        self.said.append((text, keyboard))
        return {"ok": True, "result": {"message_id": 500 + len(self.said)}}

    def answer_callback(self, callback_id, text=""):
        return {"ok": True}

    def get_updates(self, offset, timeout=30):
        found, self.updates = self.updates, []
        return found


class Studio:
    """Студия с четырьмя одобренными постами: файлы очереди и записи черновиков — как после «Опубликовать»."""

    def __init__(self, home: Path):
        self.home, self.bot, self.state_path = home, Bot(), home / "state.json"
        self.slots = [cs.next_slot()]
        while len(self.slots) < len(TITLES):
            self.slots.append(cs.next_slot(self.slots[-1]))
        posts = {}
        for (number, title), slot in zip(TITLES.items(), self.slots):
            self.file(number, title, slot)
            posts[f"p{number}"] = {
                "status": "approved", "title": title, "body_html": f"<b>{title}</b>", "message_id": number,
                "queue_file": str(home / f"{number}-post.md"), "not_before": stamp(slot),
            }  # fmt: skip
        st.save_state(self.state_path, {"posts": posts})

    def file(self, number: int, title: str, slot: datetime, status: str = "approved") -> Path:
        path, tags = self.home / f"{number:03d}-post.md", "#роббокс #дневник"
        head = f"status: {status}\nmedia:\nnot_before: {stamp(slot)}\nmessage_id:\nhashtags: {tags}\nposted_at:"
        path.write_text(f"---\n{head}\n---\n<b>{title}</b>\n\n{tags}\n", encoding="utf-8")
        return path

    def order(self) -> list:
        """Номера в том порядке, в каком их выпустит публикатор."""
        return [lib.number_of(post) for post, _slot in queue.current()]

    def state(self) -> dict:
        return st.load_state(self.state_path)

    def update(self, **fields) -> None:
        with st.state_transaction(self.state_path) as state:
            state.update(fields)

    def write(self, text: str, reply_to=None, quoted="") -> list:
        """Шифу пишет студии; возвращает её ответы."""
        message = {"chat": {"id": cs.SHIFU_CHAT_ID}, "message_id": 70, "text": text}
        if reply_to:
            message["reply_to_message"] = {"message_id": reply_to, "text": quoted}
        return self._poll({"update_id": 1, "message": message})

    def press(self, data: str) -> list:
        callback = {"id": "1", "data": data, "from": {"id": cs.SHIFU_CHAT_ID},
                    "message": {"message_id": 70, "chat": {"id": cs.SHIFU_CHAT_ID}}}  # fmt: skip
        return self._poll({"update_id": 2, "callback_query": callback})

    def _poll(self, update: dict) -> list:
        before = len(self.bot.said)
        self.bot.updates = [update]
        cs.poll_once(self.bot, self.state_path, out=lambda _line: None)
        return self.bot.said[before:]


def stamp(moment: datetime) -> str:
    return moment.strftime("%Y-%m-%dT%H:%M:%SZ")


def buttons(keyboard) -> list:
    return [button["callback_data"] for row in (keyboard or {}).get("inline_keyboard", []) for button in row]


@pytest.fixture
def studio(tmp_path, monkeypatch):
    home = tmp_path / "queue"
    home.mkdir()
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(home))
    monkeypatch.setenv("STUDIO_PUBLISH_LOCK", str(tmp_path / "publish.lock"))
    monkeypatch.delenv("STUDIO_AGENT", raising=False)
    return Studio(home)


def test_his_words_move_the_post_in_the_files_and_in_the_state(studio):
    """Случай 24.12: слот получают и файл, и запись черновика — иначе ответчик назовёт Шифу старый день."""
    ((text, keyboard),) = studio.write("хор поставь первым")

    assert studio.order() == [904, 901, 902, 903]
    for number, slot in zip([904, 901, 902, 903], studio.slots):
        assert lib.parse_post(studio.home / f"{number}-post.md").not_before == slot
        assert studio.state()["posts"][f"p{number}"]["not_before"] == stamp(slot)
    first, *lines = text.splitlines()
    assert first == "Переставил:" and lines[-1] == "Выходят в 11:00 по GMT+1."
    assert "«Роботы поют хором» (было " in lines[0]
    assert buttons(keyboard) == ["studio:queue:all:undo"]


def test_the_way_back_is_a_button_and_words(studio):
    studio.write("хор поставь первым")
    ((text, keyboard),) = studio.press("studio:queue:all:undo")
    assert text.startswith("Вернул как было:") and keyboard is None
    assert studio.order() == [901, 902, 903, 904]
    assert studio.press("studio:queue:all:undo")[0][0].startswith("Возвращать нечего")

    studio.write("хор поставь первым")
    studio.write("верни как было")
    assert studio.order() == [901, 902, 903, 904]


def test_the_way_back_survives_a_published_and_a_new_post(studio):
    """Пока Шифу думал, один пост вышел, другой одобрен: возвращается порядок остальных, новый — за ними."""
    studio.write("хор поставь первым")
    published = {"status": "posted", "message_id": 1, "posted_at": studio.slots[0].isoformat()}
    lib.set_front_matter(studio.home / "904-post.md", **published)
    studio.file(905, "Новый", studio.slots[-1] + timedelta(days=14))
    studio.press("studio:queue:all:undo")
    assert studio.order() == [901, 902, 903, 905]


@pytest.mark.parametrize(
    "text, order",
    [
        ("рэп в конец", [902, 903, 904, 901]),
        ("хор раньше", [901, 902, 904, 903]),
        ("рэп после склада", [902, 903, 901, 904]),
        ("хор вместо звонка", [901, 904, 902, 903]),
        ("хор и рэп местами", [904, 902, 903, 901]),
        ("сначала склад, потом хор", [903, 904, 901, 902]),
        ("рэп первым", [901, 902, 903, 904]),
    ],
)
def test_orders_said_in_words(studio, text, order):
    studio.write(text)
    assert studio.order() == order


def test_a_post_taken_off_the_queue_is_a_draft_again(studio):
    """Остальные подвигаются на его место, а сам пост цел: «Вернуть в очередь» собирает его файл заново."""
    with st.state_transaction(studio.state_path) as state:
        state["posts"]["p902"]["body_html"] = "<b>Звонок телефона</b> #роббокс #дневник"
    ((text, keyboard),) = studio.write("сними звонок с очереди")

    assert text.startswith("Снял с очереди: «Звонок телефона».") and "Остаются:" in text
    assert studio.order() == [901, 903, 904]
    assert [slot for _post, slot in queue.current()] == studio.slots[:3], "дыры на его месте нет"
    record = studio.state()["posts"]["p902"]
    assert record["status"] == "proposed" and "queue_file" not in record and "not_before" not in record
    assert buttons(keyboard) == ["studio:post:p902:publish", "studio:post:p902:reject"]

    ((text, keyboard),) = studio.press("studio:post:p902:publish")
    assert "одобрен" in text and studio.order() == [901, 903, 904, 905]
    body = lib.parse_post(studio.home / "905-post.md").body
    assert body == "<b>Звонок телефона</b> #роббокс #дневник"


def test_the_last_post_off_leaves_the_queue_empty(studio):
    for number in (902, 903, 904):
        (studio.home / f"{number}-post.md").unlink()
    ((text, _keyboard),) = studio.write("не публикуй рэп")
    assert text.endswith(queue.EMPTY) and studio.order() == []


def test_a_post_without_a_draft_stays_in_the_queue(studio):
    """Файл положили руками — снять его значило бы потерять текст."""
    studio.file(905, "Чужой", studio.slots[-1] + timedelta(days=14))
    ((text, _keyboard),) = studio.write("сними чужой с очереди")
    assert "нет черновика" in text and 905 in studio.order()


def test_a_post_already_there_changes_nothing(studio):
    ((text, keyboard),) = studio.write("рэп первым")
    assert text.startswith("Так и стоит:") and keyboard is None
    assert queue.UNDO not in studio.state()


def test_an_unclear_post_is_asked_with_buttons(studio):
    ((text, keyboard),) = studio.write("поставь первым пост про роботов")
    assert text == "Какой пост переставить? Выбери кнопкой."
    assert buttons(keyboard) == ["studio:queue:901:pick", "studio:queue:904:pick"]
    studio.press("studio:queue:904:pick")
    assert studio.order() == [904, 901, 902, 903]
    assert studio.press("studio:queue:901:pick") == [(queue.LOST, None)], "просьба выполняется один раз"


def test_a_day_without_a_slot_is_said_and_the_nearest_is_offered(studio):
    week = [studio.slots[0] + timedelta(days=ahead) for ahead in range(1, 8)]
    sunday = next(day for day in week if day.weekday() == 6)
    ((text, keyboard),) = studio.write(f"хор на {sunday:%d.%m}")
    assert text.startswith(f"На {sunday:%d.%m} в очереди слота нет: посты выходят по вт, чт и сб.")
    assert studio.order() == [901, 902, 903, 904], "без его «да» очередь не тронута"
    studio.press(buttons(keyboard)[0])
    assert studio.order() != [901, 902, 903, 904]


def test_the_queue_is_shown_on_request(studio):
    ((text, _keyboard),) = studio.write("что в очереди?")
    assert text.startswith("Очередь канала:") and text.count("— ") == 5 and "«Склад в 3D»" in text
    for path in studio.home.glob("*.md"):
        path.unlink()
    assert studio.write("что в очереди?") == [(queue.EMPTY, None)]


def test_a_reply_names_the_post_without_words(studio):
    """Ответ на сам черновик и на слова студии «Пост p903 одобрен…» — о посте 903."""
    studio.write("поставь этот пост раньше", reply_to=904)
    assert studio.order() == [901, 902, 904, 903]
    studio.write("первым", reply_to=61, quoted="Пост p903 одобрен — он в очереди канала, выйдет в слот 02.01.")
    assert studio.order() == [903, 901, 902, 904]


def test_right_after_approval_the_post_is_at_hand_and_has_a_button(studio):
    draft = {"status": "proposed", "title": "Новый", "body_html": "<b>Новый</b> #роббокс #дневник", "message_id": 800}
    with st.state_transaction(studio.state_path) as state:
        state["posts"]["p905"] = draft
    ((text, keyboard),) = studio.press("studio:post:p905:publish")
    assert "одобрен" in text and buttons(keyboard) == ["studio:queue:905:first"]
    studio.write("давай его первым")
    assert studio.order() == [905, 901, 902, 903, 904]
    assert studio.press("studio:post:p905:publish")[0][1] is None, "пост уже первый — кнопка не нужна"
    studio.press("studio:queue:903:first")
    assert studio.order() == [903, 905, 901, 902, 904]


def test_words_near_a_fresh_draft_belong_to_the_draft(studio):
    """Черновик показан только что: «хор первым» может быть о порядке клипов в нём. «Пост про хор» — об очереди."""
    state = studio.state()
    draft = {"status": "proposed", "title": "Ролик", "body_html": "<b>Ролик</b>", "message_id": 800}
    state["posts"]["p905"] = dict(draft, active_at=time.time())
    assert queue.hears(state, "хор поставь первым", {}) is None
    assert queue.hears(state, "пост про хор поставь первым", {})["post"] == "904-post.md"
    assert queue.hears(state, "поставь первым", {}) == {"do": "approve"}, "пост ещё не в очереди — так и сказать"
    state["posts"]["p904"]["queued_at"] = time.time() + 1
    assert queue.hears(state, "поставь первым", {})["post"] == "904-post.md", "одобрен позже, чем показан черновик"


def test_words_about_waiting_files_belong_to_the_files(studio):
    files = [{"message_id": 5, "path": "/a.mp4", "reason": "", "caption": ""}]
    studio.update(pack={"files": files, "at": time.time(), "notes": [], "targets": []})
    state = studio.state()
    assert queue.hears(state, "хор поставь первым", {}) is None
    assert queue.hears(state, "пост про хор поставь первым", {})["post"] == "904-post.md"


def test_a_post_from_the_repository_is_not_touched(studio):
    """Изменённый файл из git останавливает studio-sync: студия перестала бы получать свой код."""
    path = studio.file(14, "Пост из репозитория", studio.slots[0])
    before = path.read_text(encoding="utf-8")
    ((text, _keyboard),) = studio.write("хор поставь первым")
    assert "пришёл из репозитория" in text and "Очередь не менял" in text
    assert path.read_text(encoding="utf-8") == before and studio.order() == [14, 901, 902, 903, 904]


def test_the_queue_waits_for_the_publisher(studio):
    """Публикатор держит замок, пока ролик уходит в канал: переставить под ним — выпустить не тот пост."""
    with open(studio.home.parent / "publish.lock", "a+", encoding="utf-8") as held:
        fcntl.flock(held.fileno(), fcntl.LOCK_EX)
        with pytest.raises(queue.Refused, match="Прямо сейчас выходит пост"):
            with queue.publisher_lock(wait=0.0):
                pass
    studio.write("хор поставь первым")
    assert studio.order()[0] == 904


def test_an_unreadable_queue_is_said_not_silent(studio):
    (studio.home / "906-broken.md").write_text("не пост", encoding="utf-8")
    queue.job(studio.bot, studio.state_path, {"do": "show"}, out=lambda _line: None)
    assert studio.bot.said[-1][0].startswith("Очередь канала не читается")


def test_a_far_slot_does_not_swallow_the_post_that_gave_way(studio):
    """Пост ждал середины января, его ставят первым: уступивший берёт ближайший свободный слот, а не январь."""
    far = cs.next_slot(studio.slots[-1] + timedelta(days=21))
    lib.set_front_matter(studio.home / "904-post.md", not_before=stamp(far))
    studio.write("хор поставь первым")
    assert [slot for _post, slot in queue.current()] == studio.slots


def test_a_missed_slot_keeps_the_new_order(studio):
    """Сбой в день выхода: переставленный пост выходит в следующий слот первым, а не уходит в хвост по номеру."""
    studio.write("хор поставь первым")
    assert lib.next_post(lib.load_queue(studio.home), studio.slots[1]).post.name == "904-post.md"
