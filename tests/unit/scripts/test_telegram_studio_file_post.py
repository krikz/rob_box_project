"""Файл от Шифу без черновика — заявка на пост: студия сама собирает его с этим файлом (разбор 20.12).

Шифу прислал видео с роботом, в три сообщения написал, что на нём, и попросил оставить звук. Файл лёг в ящик
«на потом», а на слова ответила модель — про музыку и про то, что черновика нет. Сеть, git и модель — подставки.
"""

import json
import subprocess
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_studio as studio  # noqa: E402
import studio_facts  # noqa: E402
import studio_file_post as file_post  # noqa: E402
import studio_jobs as jobs  # noqa: E402
import studio_media as smedia  # noqa: E402
import studio_messages as messages  # noqa: E402
import studio_progress as sp  # noqa: E402
import studio_reply as reply  # noqa: E402
import studio_state as st  # noqa: E402
import studio_text  # noqa: E402

SHIFU = studio.SHIFU_CHAT_ID
# Слова — по смыслу как 20.12 (опечатка, поправка, просьба про звук), но не дословные.
WORDS = ["Это демо гипрожабы", "Гипножаба", "Звук не трогай, там говорит робот"]
TITLES = [
    ("6102", "feat(face): «гипножабу на постоянку» — анимация вайбом держится минуты"),
    ("6016", "chore(dialog-core): пин 0.7.95 — «Гипножаба» в словаре"),
    ("6012", "feat(animations): добавить «Гипножабу» с радужной вибрацией губ"),
] + [(str(5000 + index), f"fix(voice): робот говорит тише ночью, правка {index}") for index in range(7)]
FACTS = {
    "pr:6012": {
        "kind": "merged_pr",
        "key": "pr:6012",
        "claim": "PR #6012 влит в develop: feat(animations): добавить «Гипножабу» с радужной вибрацией губ",
        "source": "PR #6012 (u)",
        "evidence": ["Два зрачка меняют контур с разными фазами.", "На физическом роботе не прогонял."],
    },
    "pr:6102": {
        "kind": "merged_pr",
        "key": "pr:6102",
        "claim": "PR #6102 влит в develop: feat(face): «гипножабу на постоянку» — анимация держится минуты",
        "source": "PR #6102 (u)",
        "evidence": ["Лицо покоя — удерживаемая анимация."],
    },
}
BODY = (
    "<b>Робот показал «Гипножабу»</b>\n\nНа видео лицо робота: зрачки меняют контур. "
    "В ролике слышен голос робота.\n\n#роббокс #какэтоработает"
)


class Bot:
    """Подставка StudioBot: пишет вызовы Bot API по порядку."""

    def __init__(self, updates=None):
        self.updates, self.calls, self._next_id = list(updates or []), [], 500

    def _ok(self):
        self._next_id += 1
        return {"ok": True, "result": {"message_id": self._next_id}}

    def get_updates(self, offset, timeout=30):
        items, self.updates = self.updates, []
        return items

    def answer_callback(self, callback_id, text=""):
        self.calls.append(("answerCallbackQuery", text))
        return {"ok": True}

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML", reply_to=None):
        self.calls.append(("sendMessage", text, keyboard))
        return self._ok()

    def edit_message_text(self, chat_id, message_id, text, keyboard=None, parse_mode="HTML"):
        self.calls.append(("editMessageText", text, message_id))
        return {"ok": True}

    def send_media(self, chat_id, path, caption="", keyboard=None, above=False):
        self.calls.append(("sendMedia", str(path), caption))
        return {"ok": True, "result": {"message_id": 601}}

    def delete_message(self, chat_id, message_id):
        self.calls.append(("deleteMessage", message_id))
        return {"ok": True}

    def send_chat_action(self, chat_id, action):
        return {"ok": True}

    def get_file(self, file_id):
        return {"ok": True, "result": {"file_path": f"videos/{file_id}.mp4"}}

    def download_file(self, file_path, dest):
        Path(dest).write_bytes(b"\x00" * 64)
        return ""

    def texts(self):
        return [call[1] for call in self.calls if call[0] in ("sendMessage", "editMessageText")]

    def media(self):
        return [call for call in self.calls if call[0] == "sendMedia"]


@pytest.fixture
def env(tmp_path, monkeypatch):
    """Каталог студии во временной папке; модель, история develop и GitHub — подставки. Ждать тишины не надо."""
    run = tmp_path / "run"
    run.mkdir()
    (run / "facts.json").write_text(json.dumps({"visible_facts": []}), encoding="utf-8")
    monkeypatch.setenv("STUDIO_TMP", str(run))
    monkeypatch.setenv("STUDIO_FACTS", str(run / "facts.json"))
    monkeypatch.setenv("STUDIO_QUEUE_DIR", str(tmp_path / "queue"))
    original = sp.Progress.__init__

    def fast(self, *args, **kwargs):
        kwargs.setdefault("min_interval", 0.0)
        kwargs.setdefault("sleep", lambda _s: None)
        original(self, *args, **kwargs)

    monkeypatch.setattr(sp.Progress, "__init__", fast)
    monkeypatch.setattr(file_post, "SETTLE", 0.0)
    monkeypatch.setattr(file_post, "merged_titles", lambda *args, **kwargs: list(TITLES))
    monkeypatch.setattr(file_post, "file_info", lambda path: {"seconds": 11, "sound": True})
    monkeypatch.setattr(studio_facts, "refetch_fact_by_key", lambda repo, key: dict(FACTS.get(key) or {}))
    prompts = []

    def model(prompt, **kwargs):
        prompts.append(prompt)
        return {"body_html": BODY, "tags": ["#роббокс", "#какэтоработает"], "why": "по словам о файле"}

    monkeypatch.setattr(studio_text, "call_minimax", model)
    return tmp_path, prompts


def update(update_id, text=None, reply_to=None, **extra):
    message = {"chat": {"id": SHIFU}, "message_id": 340 + update_id}
    if text is not None:
        message["text"] = text
    if reply_to:
        message["reply_to_message"] = {"message_id": reply_to}
    message.update(extra)
    return {"update_id": update_id, "message": message}


def video(update_id=1, **extra):
    clip = {"file_id": "file_15", "file_size": 4 * 1024 * 1024, "mime_type": "video/mp4"}
    return update(update_id, video=clip, **extra)


def quiet(_line):
    return None


def poll(bot, path, *updates):
    bot.updates = list(updates)
    return studio.poll_once(bot, path, timeout=0, out=quiet)


# --------------------------------------------------------------------------- случай 20.12


def test_file_without_a_draft_is_asked_about_and_waits_for_words(env):
    tmp_path, prompts = env
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video())
    answer = bot.texts()[-1]
    assert "Напиши, что на нём, — соберу с ним пост" in answer and "звук оставлю родной" in answer
    assert "возьму в следующий" not in answer, "до 20.12 файл ложился в ящик, и его никто не брал"
    intake = st.load_state(path)["intake"]
    assert intake["phase"] == "wait" and intake["name"] == "341-file_15.mp4" and intake["message_id"] == 341
    assert Path(intake["path"]).parent == tmp_path / "run" / "media" / "inbox"
    assert not bot.media() and not prompts, "без слов Шифу пост не пишется"


def test_his_next_words_describe_the_file_and_are_not_a_talk(env):
    """Три сообщения подряд — одно описание: их берёт код, модель-мост их не видит."""
    tmp_path, _prompts = env
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video())
    state = st.load_state(path)
    kinds = []
    for index, text in enumerate(WORDS):
        kinds.append(messages.decide(state, 2 + index, update(2 + index, text)["message"])["kind"])
    assert kinds == ["describe", "describe", "describe"]
    assert state["intake"]["notes"] == WORDS and state["intake"]["phase"] == "settle"
    assert [note["text"] for note in state["messages"]] == WORDS, "в историю разговора слова тоже попали"


def test_words_become_a_draft_with_his_file_and_its_own_sound(env):
    tmp_path, prompts = env
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video())
    with st.state_transaction(path) as state:
        for index, text in enumerate(WORDS):
            messages.decide(state, 2 + index, update(2 + index, text)["message"])

    assert file_post.build(bot, path, 341, quiet) is True

    (sent,) = bot.media()
    assert sent[1].endswith("run/media/inbox/341-file_15.mp4") and "Робот показал «Гипножабу»" in sent[2]
    state = st.load_state(path)
    post_id = state["intake"]["post_id"]
    record = state["posts"][post_id]
    assert state["intake"]["phase"] == "done" and record["status"] == "proposed" and record["message_id"] == 601
    assert record["media_choice"] == "inbox:341-file_15.mp4" and record["shifu_file"] == record["media_path"]
    assert not record.get("media_ref"), "публикатор берёт media_ref раньше media_path — у файла Шифу он пуст"
    assert record["title"] == "Робот показал «Гипножабу»" and record["privacy_check"]
    assert record["fact_keys"] == ["pr:6012"], "правка-справка закроется вместе с постом; берём одну — раннюю"
    prompt = prompts[0]
    assert "ОСОБОЕ В ЭТОМ ПОСТЕ: Пост выходит с файлом, который прислал товарищ Шифу (видео, 11 с)" in prompt
    said = "Это демо гипрожабы. Гипножаба. Звук не трогай, там говорит робот."
    assert f"Что на файле, со слов товарища Шифу: {said}" in prompt
    assert "Ролик — 11 с, со звуком самой съёмки." in prompt and "музыка не наложена" not in prompt
    assert "файл, который прислал товарищ Шифу, — пост выходит с ним" in prompt
    assert "Два зрачка меняют контур" in prompt and "не прогонял" not in prompt, "файл новее описания правки"
    done = bot.texts()[-1]
    assert f"черновик {post_id} с твоим файлом ниже" in done and "Звук в ролике родной, музыка не наложена" in done
    assert "Нашёл в проекте про это: «Добавить «Гипножабу» с радужной вибрацией губ»" in done


def test_the_file_fact_stays_with_the_draft_and_the_real_events_keep_their_caveats(env):
    tmp_path, _prompts = env
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video(caption="Это демо Гипножабы"))
    state = st.load_state(path)
    record = state["posts"][state["intake"]["post_id"]]
    assert [fact["kind"] for fact in record["own_facts"]] == ["shifu_file", "merged_pr"]
    assert "На физическом роботе не прогонял." in record["fact_dicts"][0]["evidence"], "факт-событие цел"
    assert "На физическом роботе не прогонял." not in record["own_facts"][1]["evidence"]
    pending = {fact["key"] for fact in state["pending"]}
    assert pending == {"pr:6012"}, "слова Шифу о файле событием проекта не становятся"
    own = jobs._own_facts(record, [dict(FACTS["pr:6012"], claim="из фактов сессии")])
    assert [fact["key"] for fact in own] == ["file:341-file_15.mp4", "pr:6012"]
    assert own[1]["claim"].startswith("Правка проекта: "), "правка текста идёт по своим фактам черновика"


def test_caption_builds_the_post_at_once_and_publishing_takes_his_file(env):
    tmp_path, prompts = env
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video(caption="Это демо Гипножабы, звук не трогай"))
    assert len(bot.media()) == 1 and len(prompts) == 1
    state = st.load_state(path)
    post_id = state["intake"]["post_id"]
    answer = studio.apply_post_action(state, post_id, studio.ACTION_PUBLISH)
    assert "одобрен" in answer
    queued = Path(state["posts"][post_id]["queue_file"]).read_text(encoding="utf-8")
    assert "media: " + state["posts"][post_id]["shifu_file"] in queued
    assert set(state["covered"]) == {"pr:6012"}


def test_words_without_a_trace_in_the_project_give_a_post_from_his_words_only(env, monkeypatch):
    tmp_path, prompts = env
    monkeypatch.setattr(studio_text, "call_minimax", lambda prompt, **kw: prompts.append(prompt) or {
        "body_html": "<b>Робот едет по коридору</b>\n\nНа видео робот проезжает коридор.\n\n#роббокс #дневник",
        "tags": ["#роббокс", "#дневник"],
    })  # fmt: skip
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video(caption="Робот едет по коридору мастерской"))
    record = st.load_state(path)["posts"][st.load_state(path)["intake"]["post_id"]]
    assert not record.get("fact_keys") and [fact["kind"] for fact in record["own_facts"]] == ["shifu_file"]
    assert "В правках проекта про это не нашёл — пишу только с твоих слов" in bot.texts()[-1]
    assert "pending" not in st.load_state(path) or st.load_state(path)["pending"] == []


def test_words_written_while_the_file_is_still_downloading_are_its_description(env):
    """Заявка открывается, как только файл пришёл: слова, дописанные до конца скачивания, не уходят в разговор."""
    tmp_path, prompts = env
    path, bot = tmp_path / "state.json", Bot()
    clip = video()["message"]
    with st.state_transaction(path) as state:
        assert messages.decide(state, 1, clip)["kind"] == "file"
        assert state["intake"]["phase"] == "download" and state["intake"]["path"] == ""
        assert messages.decide(state, 2, update(2, "Это демо Гипножабы")["message"])["kind"] == "describe"
        assert state["intake"]["phase"] == "download", "сборку начнёт скачивание, когда файл ляжет на диск"
    import studio_inbox

    assert studio_inbox.attach_job(bot, path, "", studio_inbox.media_of(clip), "", 341, quiet) is True
    assert len(bot.media()) == 1 and len(prompts) == 1 and "Это демо Гипножабы." in prompts[0]
    assert not any("Напиши, что на нём" in text for text in bot.texts()), "слова уже есть — спрашивать нечего"


def test_a_file_that_did_not_download_leaves_no_request(env):
    tmp_path, _prompts = env
    path, bot = tmp_path / "state.json", Bot()
    big = update(1, video={"file_id": "big", "file_size": 25 * 1024 * 1024})
    poll(bot, path, big)
    assert "до 20.0 МБ" in bot.texts()[-1]
    state = st.load_state(path)
    assert state["intake"]["phase"] == "done" and not file_post.waiting(state)
    assert messages.decide(state, 2, update(2, "Это демо Гипножабы")["message"])["kind"] == "talk"


def test_the_build_waits_for_silence_and_takes_the_words_that_came_meanwhile(env, monkeypatch):
    """Часы и сон — подставные: сборка ждёт 20 с тишины ПОСЛЕ последних слов, а не после первых."""
    tmp_path, prompts = env
    monkeypatch.setattr(file_post, "SETTLE", 20.0)
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video())
    now = [1000.0]
    with st.state_transaction(path) as state:
        file_post.add_note(state, WORDS[0], now=now[0])
    naps = []

    def sleep(seconds):
        naps.append(seconds)
        now[0] += seconds
        if len(naps) == 3:  # Шифу дописал, пока сборка ждала
            with st.state_transaction(path) as state:
                file_post.add_note(state, WORDS[1], now=now[0])

    assert file_post.build(bot, path, 341, quiet, sleep=sleep, clock=lambda: now[0]) is True
    assert now[0] == 1026.0, "6 с до второго сообщения и 20 с тишины после него"
    assert "Это демо гипрожабы. Гипножаба." in prompts[0] and len(bot.media()) == 1


def test_the_wait_for_silence_has_a_ceiling(env, monkeypatch):
    tmp_path, _prompts = env
    monkeypatch.setattr(file_post, "SETTLE", 20.0)
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video())
    now = [1000.0]
    with st.state_transaction(path) as state:
        file_post.add_note(state, WORDS[1], now=now[0])

    def sleep(seconds):  # Шифу пишет без остановки: каждые две секунды новое слово
        now[0] += seconds
        with st.state_transaction(path) as state:
            file_post.add_note(state, "ещё", now=now[0])

    assert file_post.build(bot, path, 341, quiet, sleep=sleep, clock=lambda: now[0]) is True
    assert now[0] - 1000.0 == file_post.SETTLE_MAX, "дольше двух минут сборка не ждёт"


# --------------------------------------------------------------------------- что ищем в истории


def test_related_prs_come_from_telling_words_only():
    assert file_post.stems(WORDS) == ["гипрожа", "гипножа"], "«говорит», «трогай», «демо» — слишком общее"
    assert file_post.related_prs(WORDS, TITLES) == ["6012"], "одна правка, ранняя: с неё функция началась"
    assert file_post.related_prs(WORDS, TITLES[1:2]) == [], "пин ядра — кухня, в справку не идёт"
    assert file_post.related_prs(["Робот сегодня говорит громче"], TITLES) == []
    common = [(str(index), f"feat(face): гипножаба, вариант {index}") for index in range(file_post.TITLE_HITS_MAX)]
    assert file_post.related_prs(WORDS, common) == [], "слово из каждого заголовка ничего не различает"


def test_merged_titles_read_squash_and_merge_commits(monkeypatch):
    log = (
        "feat(face): лицо спит (#6100)\x1f\x1e\n"
        "Merge pull request #6012 from krikz/hypno\x1f\nfeat(animations): добавить «Гипножабу»\n\x1e\n"
        "ci: sound SHA tags → dev-1712ad1 [skip ci]\x1f\x1e\n"
    )
    seen = []

    def run(cmd, **kwargs):
        seen.append(cmd)
        return subprocess.CompletedProcess(cmd, 0, log, "")

    monkeypatch.setattr(file_post.subprocess, "run", run)
    assert file_post.merged_titles(Path("/repo")) == [
        ("6100", "feat(face): лицо спит (#6100)"),
        ("6012", "feat(animations): добавить «Гипножабу»"),
    ]
    assert "--first-parent" in seen[0] and "origin/develop" in seen[0]
    monkeypatch.setattr(file_post.subprocess, "run", lambda cmd, **kw: (_ for _ in ()).throw(OSError("нет git")))
    assert file_post.merged_titles(Path("/repo")) == []


# --------------------------------------------------------------------------- не всякое слово — описание


def test_a_question_goes_to_the_talk_and_a_refusal_closes_the_request(env):
    tmp_path, _prompts = env
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video())
    state = st.load_state(path)
    assert messages.decide(state, 2, update(2, "а когда выйдет пост про карточку?")["message"])["kind"] == "talk"
    assert messages.decide(state, 3, update(3, "сделай ролик", reply_to=77)["message"])["kind"] != "describe"
    refusal = messages.decide(state, 4, update(4, "не надо, передумал")["message"])
    assert refusal["kind"] == "nodraft" and refusal["answer"] == file_post.CANCEL_ANSWER
    assert state["intake"]["phase"] == "done" and state["intake"]["notes"] == []
    assert messages.decide(state, 5, update(5, "Гипножаба")["message"])["kind"] == "talk", "заявка закрыта"


def test_a_reply_to_his_file_or_to_the_question_is_about_the_file(env):
    tmp_path, _prompts = env
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video())
    state = st.load_state(path)
    asked = state["intake"]["ask_message_id"]
    assert asked and file_post.takes(state, "Гипножаба", reply_to=asked) and file_post.takes(state, "Гипножаба", 341)
    assert not file_post.takes(state, "Гипножаба", reply_to=12345)
    assert not file_post.takes(state, "Гипножаба", now=time.time() + file_post.WAIT + 5), "через полчаса — разговор"


def test_words_too_thin_for_a_post_are_asked_again(env):
    tmp_path, prompts = env
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video(), update(2, "вот"))
    assert "по словам «вот» пост не написать — напиши, что на нём" in bot.texts()[-1]
    assert not bot.media() and not prompts
    assert st.load_state(path)["intake"]["phase"] == "wait", "заявка снова ждёт слов"
    poll(bot, path, update(3, "Это демо Гипножабы"))
    assert len(bot.media()) == 1, "дописал — пост собран"


def test_a_text_that_fails_the_check_leaves_the_reason_and_the_request_open(env, monkeypatch):
    tmp_path, _prompts = env
    bad = {"body_html": "<b>Робот проехал 12 метров</b>\n\n#роббокс #дневник", "tags": ["#роббокс", "#дневник"]}
    monkeypatch.setattr(studio_text, "call_minimax", lambda prompt, **kw: dict(bad))
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video(caption="Это демо Гипножабы"))
    assert "Не вышло" in bot.texts()[-1] and "число «12» не найдено среди фактов" in bot.texts()[-1]
    assert "(попыток: 2)" in bot.texts()[-1] and not bot.media()
    assert st.load_state(path)["intake"]["phase"] == "wait"


# --------------------------------------------------------------------------- файл при живом черновике


def draft(path, **extra):
    record = {
        "id": "p1",
        "status": "proposed",
        "title": "Робот догоняет человека",
        "body_html": "<b>Робот догоняет человека</b> #роббокс #дневник",
        "tags": ["#роббокс", "#дневник"],
        "fact_keys": ["pr:6164"],
        "message_id": 77,
        "message_kind": "media",
    }
    record.update(extra)
    studio.register_post(path, record)


def test_a_file_next_to_an_idle_draft_asks_where_it_goes(env):
    """Черновик лежит с утра — файл может быть и не про него: выбор кнопками, слова о файле не теряются."""
    tmp_path, _prompts = env
    path, bot = tmp_path / "state.json", Bot()
    draft(path, active_at=time.time() - 3 * 3600)
    poll(bot, path, video())
    ask = [call for call in bot.calls if call[0] == "sendMessage"][-1]
    assert ask[1] == "Куда этот файл: в черновик на обсуждении или в новый пост? Выбери кнопкой."
    datas = [row[0]["callback_data"] for row in ask[2]["inline_keyboard"]]
    assert datas == ["studio:post:p1:file", "studio:post:new:file"]
    poll(bot, path, update(2, "Это демо Гипножабы"))
    assert bot.texts()[-1] == file_post.QUESTION_ANSWER
    press = {"id": "cb", "data": "studio:post:new:file", "from": {"id": SHIFU}}
    press["message"] = {"chat": {"id": SHIFU}, "message_id": 600}
    poll(bot, path, {"update_id": 3, "callback_query": press})
    state = st.load_state(path)
    assert len(bot.media()) == 1 and state["intake"]["notes"] == ["Это демо Гипножабы"]
    assert state["posts"]["p1"].get("media_choice") is None, "утренний черновик не тронут"
    assert state["posts"][state["intake"]["post_id"]]["shifu_file"].endswith("341-file_15.mp4")


def test_a_file_goes_straight_into_a_draft_in_work_or_replied_to(env):
    tmp_path, _prompts = env
    path = tmp_path / "state.json"
    draft(path, active_at=time.time() - 60)
    state = st.load_state(path)
    assert messages.decide(state, 1, video()["message"])["post_id"] == "p1", "с черновиком работают сейчас"
    draft(path, active_at=time.time() - 3 * 3600)
    state = st.load_state(path)
    replied = messages.decide(state, 2, video(2, reply_to_message={"message_id": 77})["message"])
    assert replied["kind"] == "file" and replied["post_id"] == "p1", "ответ на черновик — в него"
    track = update(3, audio={"file_id": "a", "file_size": 10, "file_name": "track.mp3"})["message"]
    assert messages.decide(state, 3, track)["kind"] == "file", "MP3 — трек, а не медиа поста: без вопроса"


def test_words_go_to_the_draft_touched_after_the_file(env):
    tmp_path, _prompts = env
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video())
    draft(path, active_at=time.time() + 5)
    state = st.load_state(path)
    assert not file_post.takes(state, "Гипножаба"), "после файла пришёл черновик — слова без reply про него"
    assert file_post.takes(state, "Гипножаба", reply_to=341), "ответ на свой файл — про файл"


def test_a_second_build_of_the_same_request_does_nothing(env):
    """Сборку держит сама заявка, а не только ключ работы: кнопка и слова не дают двух черновиков одного файла."""
    tmp_path, prompts = env
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video())
    with st.state_transaction(path) as state:
        file_post.add_note(state, "Это демо Гипножабы")
        state["intake"]["building"] = True
    lines = []
    assert file_post.build(bot, path, 341, lines.append) is False
    assert lines == ["заявка по файлу 341: сборка не нужна (settle)"] and not bot.media() and not prompts
    assert file_post.build(bot, path, 999, lines.append) is False, "заявка уже о другом файле"
    with st.state_transaction(path) as state:
        state["intake"].pop("building")
    assert file_post.build(bot, path, 341, quiet) is True and len(bot.media()) == 1
    assert file_post.build(bot, path, 341, quiet) is False and len(bot.media()) == 1, "пост по заявке уже есть"
    assert "building" not in st.load_state(path)["intake"]


# --------------------------------------------------------------------------- кнопка «Медиа», перезапуск, ответчик


def test_media_button_comes_back_to_his_file(env):
    tmp_path, _prompts = env
    clip = tmp_path / "341-file_15.mp4"
    clip.write_bytes(b"\x00" * 64)
    post = {"id": "p1", "title": "Гипножаба", "body_html": "<b>Гипножаба</b>\n\nЛицо робота.", "shifu_file": str(clip)}
    variants = smedia.options(dict(post, media_choice="infographic:card"), [])
    assert variants[0] == "inbox:341-file_15.mp4" and "infographic:card" in variants
    assert smedia.next_option(dict(post, media_choice=variants[-1]), []) == "inbox:341-file_15.mp4", "круг замкнулся"
    assert smedia.materialize("inbox:341-file_15.mp4", post, [], tmp_path) == (clip, "")
    assert smedia.variant_label("inbox:341-file_15.mp4") == "файл от Шифу"
    old = {"media_choice": "inbox:341-file_15.mp4", "media_path": str(clip)}
    assert smedia.shifu_file(old) == str(clip), "запись до shifu_file: файл известен, пока он и есть медиа"
    clip.unlink()
    assert smedia.options(post, [])[0] != "inbox:341-file_15.mp4"
    assert smedia.materialize("inbox:341-file_15.mp4", post, [], tmp_path)[0] is None


def test_a_text_edit_keeps_the_brief_and_knows_the_media(env):
    _tmp_path, prompts = env
    record = {"title": "Гипножаба", "body_html": BODY, "brief": "особое задание"}
    record["media_choice"] = "inbox:341-file_15.mp4"
    jobs._produce(record, [dict(FACTS["pr:6012"])], "Сделай короче")
    assert "ОСОБОЕ В ЭТОМ ПОСТЕ: особое задание" in prompts[0]
    assert "МЕДИА: файл, который прислал товарищ Шифу, — пост выходит с ним" in prompts[0]


def test_a_restart_picks_up_the_request_that_was_being_built(env):
    tmp_path, _prompts = env
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video())
    with st.state_transaction(path) as state:
        file_post.add_note(state, "Это демо Гипножабы")
        state["intake"]["phase"] = "build"
    runner = studio.JobRunner(threaded=False, out=quiet)
    assert file_post.resume(bot, path, runner, quiet) is True
    assert len(bot.media()) == 1 and st.load_state(path)["intake"]["phase"] == "done"
    assert file_post.resume(bot, path, runner, quiet) is False, "собранную заявку второй раз не собираем"


def test_the_replier_knows_about_the_file(monkeypatch, tmp_path):
    monkeypatch.setattr(reply, "session_facts", lambda: [])
    monkeypatch.setenv("STUDIO_TMP", str(tmp_path))
    intake = {"name": "341-file_15.mp4", "kind": "video", "phase": "wait", "at": time.time(), "message_id": 341}
    prompt = reply.build_prompt("а звук?", {}, {"intake": intake})
    assert "Последний файл от Шифу: видео 341-file_15.mp4 — студия ждёт от Шифу слов, что на нём" in prompt
    assert "про этот файл, а не про треки студии" in prompt and "Музыку не предлагай" in prompt
    done = dict(intake, phase="done", post_id="p20261220-445")
    assert "он в черновике p20261220-445" in reply.build_prompt("?", {}, {"intake": done})
    old = dict(intake, at=time.time() - reply.FILE_FRESH - 5)
    assert "Последний файл от Шифу" not in reply.build_prompt("?", {}, {"intake": old})
    coming = dict(intake, name="", phase="download")
    assert "Последний файл от Шифу: видео — студия его скачивает" in reply.build_prompt("?", {}, {"intake": coming})
    line = reply._media_line({"media_choice": "inbox:341-file_15.mp4", "media_path": "/run/341-file_15.mp4"})
    assert line == "файл от Шифу (341-file_15.mp4), звук в нём родной — музыку студия на него не клала"


# --------------------------------------------------------------------------- 20.12: сборка не вышла, Шифу вернулся


def fail_once(env, monkeypatch):
    """Файл с подписью, текст модели не прошёл проверку дважды: заявка ждёт с причиной."""
    tmp_path, _prompts = env
    bad = {"body_html": "<b>Робот проехал 12 метров</b>\n\n#роббокс #дневник", "tags": ["#роббокс", "#дневник"]}
    monkeypatch.setattr(studio_text, "call_minimax", lambda prompt, **kw: dict(bad))
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video(caption="Это демо Гипножабы"))
    return path, bot


def age(path, seconds):
    """Заявка «постарела»: Шифу вернулся через ``seconds``."""
    with st.state_transaction(path) as state:
        state["intake"]["at"] = state["intake"]["notes_at"] = time.time() - seconds


def test_a_failed_build_says_how_to_retry_and_keeps_the_reason(env, monkeypatch):
    path, bot = fail_once(env, monkeypatch)
    assert "Не вышло" in bot.texts()[-1] and file_post.RETRY_HINT in bot.texts()[-1] and not bot.media()
    intake = st.load_state(path)["intake"]
    assert intake["phase"] == "wait" and "число «12» не найдено среди фактов" in intake["failed"]


def test_his_words_an_hour_after_a_failed_build_rebuild_the_post(env, monkeypatch):
    """20.12 Шифу вернулся через 48 минут: «вот мой видосик», «сделай пост» ушли модели-мосту, поста не было."""
    _tmp_path, prompts = env
    path, bot = fail_once(env, monkeypatch)
    age(path, 48 * 60)
    good = {"body_html": BODY, "tags": ["#роббокс", "#какэтоработает"]}
    monkeypatch.setattr(studio_text, "call_minimax", lambda prompt, **kw: prompts.append(prompt) or dict(good))
    poll(bot, path, update(5, "Сделай прикольный пост"))
    assert len(bot.media()) == 1, "его просьба собрала пост заново"
    intake = st.load_state(path)["intake"]
    assert intake["phase"] == "done" and "failed" not in intake
    assert "Что на файле, со слов товарища Шифу: Это демо Гипножабы. Сделай прикольный пост." in prompts[-1]


def test_a_failed_request_still_expires(env, monkeypatch):
    path, _bot = fail_once(env, monkeypatch)
    age(path, file_post.RETRY_WAIT + 5)
    state = st.load_state(path)
    assert not file_post.waiting(state)
    assert messages.decide(state, 5, update(5, "Сделай прикольный пост")["message"])["kind"] != "describe"


def test_his_paste_of_the_studio_indicator_is_not_his_words(env):
    tmp_path, _prompts = env
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, video())
    state = st.load_state(path)
    pasted = (
        "Вот ты чот пытался\n"
        "Пост с твоим файлом: 341-file_15.mp4\n"
        "✓ Твои слова о файле: «Это демо гипрожабы»\n"
        "✓ Смотрю кадры и слушаю звук: на кадрах робот\n"
        "✗ Пишу текст (MiniMax-M3.1-Flash)\n"
        "Не вышло на шаге «Пишу текст»: не прошёл проверку"
    )
    assert messages.decide(state, 2, update(2, pasted)["message"])["kind"] == "describe"
    assert state["intake"]["notes"] == ["Вот ты чот пытался"], "шаги и кадры — слова студии, не его"


def test_the_responder_knows_the_build_failed_and_offers_no_button(env, monkeypatch):
    path, _bot = fail_once(env, monkeypatch)
    state = st.load_state(path)
    (line,) = reply._file_lines(state)
    assert "собрать с ним пост у студии не вышло" in line and "не предлагай post" in line
    assert "ждёт от Шифу слов" not in line, "описание он уже дал"
    answer = studio.no_draft_line(state)
    assert "сделай пост" in answer and "341-file_15.mp4" in answer and "не над чем" not in answer
    with st.state_transaction(path) as current:
        current["intake"]["phase"] = "done"
    assert studio.no_draft_line(st.load_state(path)) == studio.NO_DRAFT_LINE


def test_a_question_with_a_plain_request_to_build_is_about_the_file(env, monkeypatch):
    """20.12: «А слов тебе моих не хватает? … сделай черновик уже» — вопрос, но и прямая просьба собрать пост."""
    path, _bot = fail_once(env, monkeypatch)
    state = st.load_state(path)
    note = "А слов тебе моих не хватает? Ну сделай черновик уже"
    assert messages.decide(state, 5, update(5, note)["message"])["kind"] == "describe"
    assert state["intake"]["notes"][-1] == note
    assert messages.decide(state, 6, update(6, "а когда выйдет пост про карточку?")["message"])["kind"] == "talk"
    assert file_post.BUILD_RE.search("Собери пост с этим видео?")
    assert not file_post.BUILD_RE.search("сделай гипножабу на постоянку?"), "«постоянку» — не пост"


# --------------------------------------------------------------------------- случай 21.12: PLY и кнопка, которой нет


def pdf(update_id=1):
    """Файл не фото, не видео и не скан — его студия не берёт (или отдаёт агенту)."""
    document = {"file_id": "doc_1", "file_name": "plan.pdf", "file_size": 120 * 1024, "mime_type": "application/pdf"}
    return update(update_id, document=document, caption="Сокол: план мастерской (PDF)")


def scan(update_id=1):
    document = {"file_id": "scan_1", "file_name": "cloud.ply", "file_size": 1600 * 1024,
                "mime_type": "application/octet-stream"}  # fmt: skip
    return update(update_id, document=document, caption="Сокол: само облако (PLY, 1,6 МБ)")


def test_a_file_the_studio_cannot_use_is_remembered_for_the_responder(env):
    """21.12 Шифу переслал файл, который студия не берёт: она ответила «пост с ним не соберу», а ответчик —
    «Материалы приняли». (PLY с тех пор берёт — рисует пролёт; здесь PDF.)"""
    tmp_path, prompts = env
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, pdf())
    assert "Пост с ним не соберу" in bot.texts()[-1] and not prompts and not bot.media()
    state = st.load_state(path)
    refused = state["rejected_file"]
    assert refused["name"].endswith(".pdf") and refused["message_id"] == 341
    assert file_post.rejected(state) == refused
    (line,) = reply._file_lines(state)
    assert refused["name"] in line and "не берёт" in line and "Не пиши, что материалы приняты" in line
    answer = studio.no_draft_line(state)
    assert refused["name"] in answer and "фото, GIF или видео" in answer and "не над чем" not in answer

    poll(bot, path, video(2))
    later = st.load_state(path)
    assert not file_post.rejected(later), "после него пришло видео — о PDF ответчику больше не говорим"
    assert "не берёт" not in reply._file_lines(later)[0]
    assert not file_post.rejected(state, now=refused["at"] + file_post.REJECTED_FRESH + 1), "старый отказ забыт"


def test_without_a_draft_the_answer_does_not_send_him_to_a_button(env, monkeypatch):
    """«Нажми animate — студия соберёт пролёт» без черновика: кнопки нет, а код дописывал «делать не над чем»."""
    tmp_path, _prompts = env
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, pdf())
    model = {
        "answer": "Материалы приняли: облако точек. Нажми animate — студия соберёт пролёт внутри кабинета.",
        "offer": "animate",
    }
    monkeypatch.setattr(studio, "run_reply_agent", lambda text, idea: json.dumps(model, ensure_ascii=False))
    studio.reply_to_shifu(bot, path, "Сделай пролёт по скану", out=quiet)
    final = bot.calls[-1]
    assert final[0] == "editMessageText"
    assert "Нажми" not in final[1] and "animate" not in final[1] and "не над чем" not in final[1]
    assert final[1].startswith("Материалы приняли: облако точек.") and "студия не берёт" in final[1]
    assert not st.load_state(path).get("pending_request"), "предлагать кнопку не над чем — просьба не запоминается"

    plain = {"answer": "Скан — хорошая тема для поста.", "offer": "none"}
    monkeypatch.setattr(studio, "run_reply_agent", lambda text, draft_id: json.dumps(plain, ensure_ascii=False))
    studio.reply_to_shifu(bot, path, "Как тебе скан?", out=quiet)
    assert bot.calls[-1][1] == "Скан — хорошая тема для поста.", "ответ без кнопок не трогаем"


def test_the_responder_is_told_there_is_no_draft_and_no_button(env, monkeypatch):
    tmp_path, _prompts = env
    monkeypatch.setattr(reply, "session_facts", lambda: [])
    empty = reply.build_prompt("сделай пост", {}, {})
    assert "кнопок под твоим ответом не будет" in empty and "не пиши «нажми …»" in empty
    drafts = {"posts": {"p1": {"id": "p1", "status": "proposed", "body_html": "<b>x</b>"}}}
    assert "кнопок под твоим ответом не будет" not in reply.build_prompt("сделай пост", {}, drafts)


def test_with_the_agent_on_a_file_the_studio_cannot_use_goes_to_the_agent(env, monkeypatch):
    """#6765: при STUDIO_AGENT=1 файл, который студия не берёт, — не отказ, а задача агенту со словами Шифу."""
    import studio_agent
    import studio_pack

    tmp_path, prompts = env
    monkeypatch.setenv("STUDIO_AGENT", "1")
    monkeypatch.setattr(studio_agent, "SETTLE", 0.0)
    monkeypatch.setattr(studio_pack, "QUIET", 0.0)
    tasks = []

    def handle(bot, path, notes, files, out, targets=(), task=None):
        tasks.append(files)
        return True

    monkeypatch.setattr(studio_agent, "handle", handle)
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, pdf())
    ((file,),) = tasks
    assert file["path"].endswith(".pdf") and file["caption"] == "Сокол: план мастерской (PDF)"
    assert not any("не соберу" in text for text in bot.texts())
    assert not prompts, "старый писатель поста по файлу не зовётся"


def test_with_the_agent_on_his_words_go_to_the_agent_not_to_the_responder(env, monkeypatch):
    import studio_agent

    tmp_path, _prompts = env
    monkeypatch.setenv("STUDIO_AGENT", "1")
    taken = []

    def take(bot, path, runner, note="", out=None, post_id=""):
        taken.append(note)

    monkeypatch.setattr(studio_agent, "take", take)
    monkeypatch.setattr(studio, "reply_to_shifu", lambda *args, **kwargs: pytest.fail("ответчик без рук не зовётся"))
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, update(1, "Сделай пролёт изнутри кабинета по скану"))
    assert taken == ["Сделай пролёт изнутри кабинета по скану"]


# --------------------------------------------------------------------------- 21.12: облако точек → пролёт → пост


def flight_engine(monkeypatch, tmp_path, ok=True):
    """Подставка движка: пишет пролёт и числа скана рядом с PLY, как `feedstudio.cli cloud`."""
    import studio_cloud

    calls = []

    def render(path, run=None):
        calls.append(Path(path).name)
        if not ok:
            return None, {}, "движок не нарисовал пролёт: нет ffmpeg"
        out = Path(path).with_name(Path(path).stem + ".flight.mp4")
        out.write_bytes(b"\x00" * 128)
        return out, {"points": 108792, "size_m": [3.27, 4.14, 1.72], "seconds": 12.0}, ""

    monkeypatch.setattr(studio_cloud, "render", render)
    return calls


def test_a_point_cloud_becomes_a_flythrough_video_and_waits_for_his_words(env, monkeypatch):
    """Шифу переслал PLY-скан мастерской: раньше — «пост с ним не соберу», теперь пролёт кодом и заявка с видео."""
    tmp_path, prompts = env
    calls = flight_engine(monkeypatch, tmp_path)
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, scan())
    assert calls and calls[0].endswith(".ply")
    texts = " ".join(bot.texts())
    assert "Рисую пролёт по облаку точек" in texts and "Пролёт готов: 12.0 с, 108792 точек" in texts
    assert "не соберу" not in texts
    intake = st.load_state(path)["intake"]
    assert intake["name"].endswith(".flight.mp4") and intake["kind"] == "video" and intake["scan"]["points"] == 108792
    assert intake["phase"] == "done", "подпись Сокола — уже слова о файле: пост собран сразу"
    assert not st.load_state(path).get("rejected_file")


def test_the_flythrough_post_says_it_is_drawn_from_the_scan(env, monkeypatch):
    tmp_path, prompts = env
    flight_engine(monkeypatch, tmp_path)
    path, bot = tmp_path / "state.json", Bot()
    looked = []
    monkeypatch.setattr(file_post, "_look", lambda *args: looked.append(args) or {})
    poll(bot, path, scan())
    assert not looked, "кадры пролёта нарисовал код — модель их не смотрит"
    assert "облако точек (3D-скан): 108 792 цветных точек, размах примерно 3,3 × 4,1 м" in prompts[-1]
    assert "это не съёмка камерой" in prompts[-1]
    (sent,) = bot.media()
    assert sent[1].endswith(".flight.mp4")
    assert "<i>Ролик нарисован по точкам скана, это не съёмка камерой.</i>" in sent[2]
    assert sent[2].rstrip().endswith("#роббокс #какэтоработает"), "пометка — перед хэштегами"


def test_a_failed_flythrough_says_why(env, monkeypatch):
    tmp_path, _prompts = env
    flight_engine(monkeypatch, tmp_path, ok=False)
    path, bot = tmp_path / "state.json", Bot()
    poll(bot, path, scan())
    assert "Не вышло" in bot.texts()[-1] and "нет ffmpeg" in bot.texts()[-1]


def test_the_note_goes_before_the_tags_once():
    import studio_cloud

    body = "<b>Робот снял мастерскую</b>\n\nКруг изнутри.\n\n#роббокс #какэтоработает"
    marked = studio_cloud.with_note(body)
    assert marked == ("<b>Робот снял мастерскую</b>\n\nКруг изнутри.\n\n<i>" + studio_cloud.NOTE
                      + "</i>\n\n#роббокс #какэтоработает")  # fmt: skip
    assert studio_cloud.with_note(marked) == marked
