"""Материал для другого канала не попадает в черновики, ящик и музыку РОББОКСа (#6374)."""

import json
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_studio as cs  # noqa: E402
import studio_channels as channels  # noqa: E402
import studio_inbox as inbox  # noqa: E402
import studio_messages as messages  # noqa: E402
import studio_state as st  # noqa: E402

NOW = 1_797_700_000.0
IN_WORK = time.time()  # с черновиком работают прямо сейчас: файл без reply идёт в него без вопроса


@pytest.fixture
def registry(tmp_path, monkeypatch):
    """Реестр с одним каналом; его медиатека — во временной папке. Пауза между правками счётчика выключена."""
    monkeypatch.setattr(channels, "NOTICE_INTERVAL", 0.0)
    media = tmp_path / "ski-media"
    media.mkdir()
    path = tmp_path / "channels.json"
    path.write_text(json.dumps({"channels": [
        {"id": "ski", "title": "@SkiSchool", "aliases": ["skischool", "горнолыж", "лыж"], "media": str(media)},
    ]}, ensure_ascii=False), encoding="utf-8")
    monkeypatch.setenv("STUDIO_CHANNELS", str(path))
    return media


def message(message_id=11, text="", caption="", video=True, group="", **extra):
    item = {
        "chat": {"id": cs.SHIFU_CHAT_ID, "type": "private"},
        "from": {"id": cs.SHIFU_CHAT_ID},
        "message_id": message_id,
    }
    if text:
        item["text"] = text
    if caption:
        item["caption"] = caption
    if video:
        item["video"] = {"file_id": f"file-{message_id}", "file_size": 2048, "file_name": "video.mp4"}
    if group:
        item["media_group_id"] = group
    item.update(extra)
    return item


def draft_state():
    draft = {"status": "proposed", "body_html": "не менять", "message_id": 5, "active_at": IN_WORK}
    return {"posts": {"p1": draft}}


def test_without_a_registry_everything_goes_the_old_way(tmp_path, monkeypatch):
    monkeypatch.setenv("STUDIO_CHANNELS", str(tmp_path / "missing.json"))
    assert channels.load() == []
    state = draft_state()
    assert messages.decide(state, 1, message(caption="лыжи: первый спуск"))["kind"] == "file"
    broken = tmp_path / "broken.json"
    broken.write_text("{не json", encoding="utf-8")
    assert channels.load(broken) == []
    relative = tmp_path / "relative.json"
    relative.write_text(json.dumps({"channels": [{"id": "x", "aliases": ["икс"], "media": "media/x"}]}), encoding="utf-8")
    assert channels.load(relative) == [], "папка медиатеки — только абсолютным путём"


def test_alias_starts_a_word_and_the_caption_after_a_colon_belongs_to_the_clip(registry):
    known = channels.load()
    assert channels.mentioned(known, "Видосы для канала про горнолыжного инструктора")["id"] == "ski"
    assert channels.mentioned(known, "вот @SkiSchool")["id"] == "ski"
    assert channels.mentioned(known, "робот объехал булыжник") is None
    ski = known[0]
    assert channels.clip_caption(ski, "Лыжи: учимся через игру") == "учимся через игру"
    assert channels.clip_caption(ski, "для канала лыжи — первый спуск") == "первый спуск"
    assert channels.clip_caption(ski, "Видосы для канала про лыжи") == ""


def test_a_captioned_file_for_another_channel_never_reaches_the_live_draft(registry):
    state = draft_state()
    decision = messages.decide(state, 4, message(caption="Лыжи: учимся через игру"))
    assert decision["kind"] == "channel_upload" and decision["channel"] == "ski"
    assert decision["caption"] == "учимся через игру" and decision["media"]["file_id"] == "file-11"
    assert state["posts"] == draft_state()["posts"], "черновик РОББОКСа не тронут"
    assert "messages" not in state, "в разговор о черновиках чужой материал не пишется"
    # обычный файл без приметы и без окна — по-прежнему к черновику, с которым сейчас работают
    state = draft_state()
    assert messages.decide(state, 5, message(caption="Это к черновику"))["kind"] == "file"
    # явная команда медиатеки РОББОКСа сильнее приметы
    assert messages.decide(draft_state(), 6, message(caption="В медиатеку: робот у лыжни"))["kind"] == "library_upload"
    # чужой отправитель не принимается никуда
    stranger = message(caption="лыжи: чужое")
    stranger["chat"]["id"] = cs.SHIFU_CHAT_ID + 1
    assert messages.decide(draft_state(), 7, stranger) == {"kind": "skip"}


def test_a_broken_route_falls_back_to_the_usual_path_instead_of_dropping_the_message(registry, monkeypatch, capsys):
    def broken(*_args, **_kwargs):
        raise KeyError("at")

    monkeypatch.setattr(channels, "decide", broken)
    state = draft_state()
    assert messages.decide(state, 4, message(caption="лыжи: первый спуск"))["kind"] == "file", "файл не потерян"
    assert messages.decide(state, 5, message(video=False, text="как дела?"))["kind"] == "talk"
    assert state["offset"] == 6
    assert "[studio-channels] маршрут не разобран" in capsys.readouterr().err


def test_words_about_material_open_a_window_for_files_without_captions(registry):
    state = draft_state()
    known = channels.load()
    opened = channels.decide(state, message(video=False, text="Видосы для канала про горнолыжного инструктора"), None, known, NOW)
    assert opened["kind"] == "channel_target" and opened["channel"] == "ski" and "30 минут" in opened["answer"]
    for index in range(3):  # альбом: файлы без подписи идут тому же каналу, окно продлевается
        media = inbox.media_of(message(20 + index))
        decision = channels.decide(state, message(20 + index), media, known, NOW + 600 * (index + 1))
        assert decision["kind"] == "channel_upload" and decision["channel"] == "ski" and decision["caption"] == ""
    # попутные слова без приметы внутри окна — заметка к файлу, а не подпись на экране
    media = inbox.media_of(message(30))
    described = channels.decide(state, message(30, caption="вот ещё, держи"), media, known, NOW + 1900)
    assert described["channel"] == "ski" and described["caption"] == "" and described["remark"] == "вот ещё, держи"
    explicit = channels.decide(state, message(34, caption="лыжи: Первый раз на подъёмнике"), inbox.media_of(message(34)), known, NOW + 1905)
    assert explicit["caption"] == "Первый раз на подъёмнике" and explicit["remark"] == ""
    # файл с подписью про РОББОКС и в окне другого канала остаётся его файлом
    assert channels.decide(state, message(31, caption="для роббокса: стенд"), inbox.media_of(message(31)), known, NOW + 1950) is None
    # ответ файлом на черновик — тоже РОББОКС, а с приметой канала в подписи — канал
    reply = message(32, reply_to_message={"message_id": 5})
    assert channels.decide(state, reply, inbox.media_of(reply), known, NOW + 1960) is None
    named_reply = message(33, caption="лыжи: это сюда", reply_to_message={"message_id": 5})
    assert channels.decide(state, named_reply, inbox.media_of(named_reply), known, NOW + 1970)["channel"] == "ski"
    # окно истекло — файл снова обычный
    late = NOW + 1970 + channels.TARGET_TTL + 1  # окно считается от последнего принятого файла
    assert channels.decide(state, message(40), inbox.media_of(message(40)), known, late) is None


def test_album_items_follow_the_captioned_one_even_after_the_window(registry):
    state, known = {}, channels.load()
    first = message(50, caption="лыжи: занятие", group="album-1")
    assert channels.decide(state, first, inbox.media_of(first), known, NOW)["kind"] == "channel_upload"
    later = NOW + channels.TARGET_TTL + 100
    sibling = message(51, group="album-1")
    assert channels.decide(state, sibling, inbox.media_of(sibling), known, later)["channel"] == "ski"
    stranger = message(52, group="album-2")
    assert channels.decide(state, stranger, inbox.media_of(stranger), known, later + channels.TARGET_TTL + 1) is None


def test_questions_and_requests_do_not_open_the_window_and_home_words_close_it(registry):
    known = channels.load()
    expected = {
        "как там ролик про лыжи?": "channel_request", "сделай ролик для лыж покороче": "channel_request",
        "покажи видео для лыж": "channel_request", "лыжи это здорово": None,
    }
    for text, kind in expected.items():
        state = {}
        decision = channels.decide(state, message(video=False, text=text), None, known, NOW)
        assert (decision or {}).get("kind") == kind, text
        assert channels.STATE_KEY not in state, "вопрос или просьба окно приёма не открывают"
    state = {}
    assert channels.decide(state, message(video=False, text="скину музыку для лыж"), None, known, NOW)["channel"] == "ski"
    closed = channels.decide(state, message(video=False, text="теперь файлы для роббокса"), None, known, NOW + 5)
    assert closed["kind"] == "channel_target" and closed["channel"] == "" and channels.STATE_KEY not in state
    assert channels.decide(state, message(60), inbox.media_of(message(60)), known, NOW + 10) is None
    # без открытого окна слова про РОББОКС — обычный разговор
    assert channels.decide({}, message(video=False, text="файлы для роббокса"), None, known, NOW) is None


def test_reply_to_an_issue_draft_belongs_to_its_channel(registry, tmp_path):
    known = channels.load()
    state = dict(draft_state(), issues={"ski-2026W51-1": {"channel": "ski", "message_id": 321, "status": "proposed"}})
    # слова ответом на черновик выпуска — просьба к каналу, а не разговор о черновиках РОББОКСа
    words = message(110, video=False, text="сделай покороче", reply_to_message={"message_id": 321})
    asked = messages.decide(state, 1, words)
    assert asked["kind"] == "channel_request" and asked["channel"] == "ski" and asked["note"] == "сделай покороче"
    assert state.get("messages") is None and state["posts"] == draft_state()["posts"]
    # просьба и вопрос с приметой канала — туда же; фраза без просьбы остаётся обычным разговором
    assert channels.decide(state, message(111, video=False, text="сделай ролик для лыж покороче"), None, known, NOW)["kind"] == "channel_request"
    assert channels.decide(state, message(112, video=False, text="как там ролик про лыжи?"), None, known, NOW)["channel"] == "ski"
    assert channels.decide(state, message(113, video=False, text="лыжи это здорово"), None, known, NOW) is None
    # трек ответом на черновик выпуска идёт каналу без приметы и без окна; ответ на черновик РОББОКСа — нет
    track = message(114, video=False, reply_to_message={"message_id": 321})
    track["audio"] = {"file_id": "song", "file_size": 4096, "file_name": "song.mp3"}
    routed = messages.decide(state, 2, track)
    assert routed["kind"] == "channel_upload" and routed["channel"] == "ski" and routed["media"]["kind"] == "audio"
    other = message(115, reply_to_message={"message_id": 5})
    assert channels.decide(dict(state, intake_target=None), other, inbox.media_of(other), known, NOW + 5000) is None
    # запись просьбы и честный ответ
    bot = FakeBot()
    assert channels.request_job(bot, cs.SHIFU_CHAT_ID, "ski", "сделай покороче", 110, out=lambda *_: None)
    saved = [json.loads(line) for line in (registry / "requests.jsonl").read_text(encoding="utf-8").splitlines()]
    assert saved[0]["text"] == "сделай покороче" and saved[0]["message_id"] == 110 and saved[0]["at"].endswith("Z")
    assert "Записал для канала @SkiSchool" in bot.sent[-1] and "пока не выполняет" in bot.sent[-1]
    assert not channels.request_job(bot, cs.SHIFU_CHAT_ID, "нет-такого", "текст", 111, out=lambda *_: None)


class FakeBot:
    def __init__(self, advertised=0, payload=b"fake media"):
        self.advertised, self.payload = advertised, payload
        self.downloads = 0
        self.sent, self.edited = [], []

    def get_file(self, file_id):
        return {"ok": True, "result": {"file_path": "videos/sample.mp4", "file_size": self.advertised}}

    def download_file(self, file_path, dest):
        self.downloads += 1
        dest.write_bytes(self.payload)
        return ""

    def send_message(self, chat_id, text, keyboard=None, parse_mode="HTML", reply_to=None):
        self.sent.append(text)
        return {"ok": True, "result": {"message_id": 900 + len(self.sent)}}

    def edit_message_text(self, chat_id, message_id, text, keyboard=None, parse_mode="HTML"):
        self.edited.append((message_id, text))
        return {"ok": True}


def test_store_puts_video_into_incoming_and_music_into_music(registry):
    bot, ski = FakeBot(), channels.load()[0]
    video = inbox.media_of(message(70))
    path, status = channels.store(bot, ski, video, "учимся через игру", 70)
    assert status == "received" and path == registry / "incoming" / "telegram-70.mp4"
    assert path.with_suffix(".txt").read_text(encoding="utf-8") == "учимся через игру\n"
    assert channels.store(bot, ski, video, "повтор", 70) == (path, "duplicate") and bot.downloads == 1
    track = {"kind": "audio", "file_id": "a", "size": 4096, "name": "Зимняя песня.mp3", "mime": "audio/mpeg"}
    song, status = channels.store(bot, ski, track, "подпись трека не нужна", 71)
    assert status == "received" and song == registry / "music" / "telegram-71.mp3"
    assert not song.with_suffix(".txt").exists()
    photo = {"kind": "photo", "file_id": "p", "size": 100, "name": "", "mime": ""}
    assert channels.store(bot, ski, photo, "", 72, remark="вот ещё, держи")[0] == registry / "incoming" / "telegram-72.jpg"
    assert sorted(item.name for item in (registry / "incoming").iterdir()) == [
        "telegram-70.mp4", "telegram-70.txt", "telegram-72.jpg", "telegram-72.note.txt",
    ], "временных папок загрузки не остаётся"
    assert (registry / "incoming" / "telegram-72.note.txt").read_text(encoding="utf-8") == "вот ещё, держи\n"
    assert not (registry / "incoming" / "telegram-72.txt").exists(), "заметка не становится подписью клипа"
    assert channels.store(bot, ski, photo, "", 72) == (registry / "incoming" / "telegram-72.jpg", "duplicate"), "заметка не мешает узнать повтор"


def test_store_refuses_what_it_cannot_take_and_says_why(registry):
    bot, ski = FakeBot(), channels.load()[0]
    big = dict(inbox.media_of(message(80)), size=inbox.BOT_FILE_LIMIT + 1)
    path, reason = channels.store(bot, ski, big, "", 80)
    assert path is None and "20.0 МБ" in reason and str(registry / "incoming") in reason
    document = {"kind": "document", "file_id": "d", "size": 10, "name": "договор.pdf", "mime": "application/pdf"}
    assert channels.store(bot, ski, document, "", 81) == (None, "такой файл для канала не беру: только фото, видео и музыка")
    assert channels.store(FakeBot(payload=b""), ski, inbox.media_of(message(82)), "", 82)[0] is None
    assert channels.store(FakeBot(advertised=inbox.BOT_FILE_LIMIT + 1), ski, inbox.media_of(message(83)), "", 83)[0] is None
    gone = dict(ski, media=registry / "missing")
    assert "нет на хосте" in channels.store(bot, gone, inbox.media_of(message(84)), "", 84)[1]
    assert bot.downloads == 0 and list((registry / "incoming").iterdir()) == [], "после отказов в папке пусто"


def test_job_keeps_one_counter_message_for_an_album_and_leaves_robbox_alone(registry, tmp_path):
    state_path = tmp_path / "state.json"
    st.save_state(state_path, dict(draft_state(), music={"path": "/inbox/robbox.mp3"}))
    bot = FakeBot()
    with st.state_transaction(state_path) as state:
        for index in range(3):
            item = message(90 + index, caption="лыжи: занятие" if index == 0 else "", group="album-9")
            assert messages.decide(state, index, item)["kind"] == "channel_upload"
    for index in range(3):
        assert channels.job(bot, state_path, cs.SHIFU_CHAT_ID, "ski", inbox.media_of(message(90 + index)), "", 90 + index, out=lambda *_: None)
    assert len(bot.sent) == 1 and "принято файлов: 1" in bot.sent[0] and "@SkiSchool" in bot.sent[0]
    assert [message_id for message_id, _text in bot.edited] == [901, 901]
    assert "принято файлов: 3" in bot.edited[-1][1] and "telegram-92.mp4" in bot.edited[-1][1]
    state = st.load_state(state_path)
    assert state["posts"] == draft_state()["posts"] and state["music"] == {"path": "/inbox/robbox.mp3"}
    assert state[channels.STATE_KEY]["count"] == 3 and state[channels.STATE_KEY]["notice"] == 901
    assert sorted(item.name for item in (registry / "incoming").iterdir()) == [
        "telegram-90.mp4", "telegram-91.mp4", "telegram-92.mp4",
    ]
    # повтор того же сообщения (Telegram прислал апдейт ещё раз) не считает файл дважды и не шлёт ответ
    assert channels.job(bot, state_path, cs.SHIFU_CHAT_ID, "ski", inbox.media_of(message(92)), "", 92, out=lambda *_: None)
    assert len(bot.sent) == 1 and len(bot.edited) == 2
    # отказ — отдельным ответом с причиной
    big = dict(inbox.media_of(message(95)), size=inbox.BOT_FILE_LIMIT + 1)
    assert not channels.job(bot, state_path, cs.SHIFU_CHAT_ID, "ski", big, "", 95, out=lambda *_: None)
    assert "не принял" in bot.sent[-1] and "20.0 МБ" in bot.sent[-1]
    assert not channels.job(bot, state_path, cs.SHIFU_CHAT_ID, "нет-такого", inbox.media_of(message(96)), "", 96, out=lambda *_: None)


def test_counter_survives_a_busy_telegram_and_a_deleted_message(registry, tmp_path):
    state_path = tmp_path / "state.json"
    st.save_state(state_path, {"posts": {}})
    quiet = {"out": lambda *_: None}

    class MoodyBot(FakeBot):
        answer = {"ok": True}

        def edit_message_text(self, chat_id, message_id, text, keyboard=None, parse_mode="HTML"):
            self.edited.append((message_id, text))
            return self.answer

    bot = MoodyBot()
    assert channels.job(bot, state_path, cs.SHIFU_CHAT_ID, "ski", inbox.media_of(message(100)), "", 100, **quiet)
    # Telegram занят: правка не прошла, но второе сообщение-счётчик не появляется
    bot.answer = {"ok": False, "description": "Too Many Requests: retry after 3"}
    assert channels.job(bot, state_path, cs.SHIFU_CHAT_ID, "ski", inbox.media_of(message(101)), "", 101, **quiet)
    assert len(bot.sent) == 1 and st.load_state(state_path)[channels.STATE_KEY]["count"] == 2
    # счётчик удалён в чате: следующий файл заводит новый
    bot.answer = {"ok": False, "description": "Bad Request: message to edit not found"}
    assert channels.job(bot, state_path, cs.SHIFU_CHAT_ID, "ski", inbox.media_of(message(102)), "", 102, **quiet)
    assert len(bot.sent) == 2 and "принято файлов: 3" in bot.sent[-1]
    assert st.load_state(state_path)[channels.STATE_KEY]["notice"] == 902
