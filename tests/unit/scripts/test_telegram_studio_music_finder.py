"""Музыка к ролику канала — студия подбирает сама: открытые библиотеки, CC BY/CC0, автор — в посте (слово Шифу 20.12).

Владелец: черновик лыжного канала пришёл без музыки — «надо решить, где брать, чтобы бот подтянул сам и подобрал по теме».
MiniMax Music на ключе студии закрыт (HTTP 410 для новых пользователей); Openverse без регистрации — 10 поисков в сутки
(HTTP 429). Основной источник — каталог Kevin MacLeod (incompetech.com, CC BY 4.0): один JSON, лимитов нет.
"""

import json
import sys
import time
import urllib.parse
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_channel_issue as issue  # noqa: E402
import studio_music_finder as finder  # noqa: E402


def piece(title, feel, length="00:02:30", description="", instruments="Piano", filename=None):
    return {"title": title, "filename": filename or f"{title}.mp3", "length": length, "feel": feel,
            "description": description, "instruments": instruments, "isrc": "USUAN1" + str(len(title))}  # fmt: skip


CATALOG = [
    piece("Carefree", "Bright, Bouncy", description="A happy little ukulele tune", instruments="Ukulele, Whistle"),
    piece("Night Vigil", "Dark, Somber"),
    piece("Wallpaper", "Calming, Relaxed", length="00:03:10"),
    piece("Monkeys Spinning Monkeys", "Bouncy, Humorous", length="00:02:05"),
    piece("Short Sting", "Bright", length="00:00:15"),
    piece("Long Drift", "Calming", length="00:12:00"),
    piece("Not mp3", "Bright", filename="Not mp3.wav"),
]


def track(number, title, genres=("pop",), seconds=150, license="by", version="3.0", filetype="mp32", **extra):
    return {"id": f"id-{number}", "title": title, "creator": f"Автор {number}", "license": license,
            "license_version": version, "duration": seconds * 1000, "genres": list(genres), "filetype": filetype,
            "url": f"https://prod-1.storage.jamendo.com/?trackid={number}&format=mp32", "source": "jamendo",
            "foreign_landing_url": f"https://www.jamendo.com/track/{number}", **extra}  # fmt: skip


def get_from(catalog=CATALOG, library=None, asked=None):
    library = library or {}

    def get(url):
        if asked is not None:
            asked.append(url)
        if url == finder.INCOMPETECH:
            if catalog is None:
                raise OSError("timed out")
            return catalog
        word = urllib.parse.parse_qs(urllib.parse.urlparse(url).query)["q"][0]
        if word == "throttled":
            raise OSError("HTTP Error 429: Too Many Requests")
        return {"results": library.get(word, [])}

    return get


@pytest.fixture
def channel(tmp_path, monkeypatch):
    monkeypatch.setenv("STUDIO_MUSIC_AUTO", "1")
    media = tmp_path / "ski-media"
    media.mkdir()
    return {"id": "ski", "title": "@SkiSchool", "media": media}


def test_the_catalog_keeps_what_suits_a_video_about_children(channel):
    found = finder.incompetech(channel, get=get_from())
    assert [item["title"] for item in found] == ["Carefree", "Wallpaper", "Monkeys Spinning Monkeys"], (
        "тёмное, слишком короткое и длинное, не mp3 — мимо"
    )
    carefree = found[0]
    assert carefree["url"] == finder.INCOMPETECH_MP3 + "Carefree.mp3" and carefree["seconds"] == 150
    assert carefree["creator"] == "Kevin MacLeod" and finder.label(carefree) == "CC BY 4.0"
    assert finder.credit(carefree) == "Музыка: «Carefree» — Kevin MacLeod (incompetech.com), CC BY 4.0"


def test_the_catalog_is_fetched_once_a_week_and_an_old_copy_helps_when_the_site_is_down(channel):
    asked, said = [], []
    finder.incompetech(channel, get=get_from(asked=asked))
    finder.incompetech(channel, get=get_from(asked=asked))
    assert asked == [finder.INCOMPETECH], "каталог — из кэша медиатеки"
    path = finder.auto_dir(channel) / finder.CATALOG_NAME
    stale = json.loads(path.read_text(encoding="utf-8"))
    stale["at"] = time.time() - 30 * 86400
    path.write_text(json.dumps(stale), encoding="utf-8")
    found = finder.incompetech(channel, get=get_from(catalog=None), out=said.append)
    assert len(found) == 3 and "каталог incompetech не получен: OSError: timed out" in said[0]


def test_words_of_the_editor_meet_the_moods_of_the_catalog(channel):
    found = finder.search(channel, ["playful", "acoustic"], get=get_from())
    assert [item["title"] for item in found][:2] == ["Carefree", "Monkeys Spinning Monkeys"]
    assert found[0]["hits"] == 2, "playful → bouncy, acoustic → ukulele"
    assert finder.words_of(["Upbeat", "upbeat", "happy", "Счастье", "acoustic", "winter"]) == ["upbeat", "happy", "acoustic"]


def test_openverse_only_tops_up_and_its_answers_are_cached(channel):
    library = {"winter": [track(1, "Winter Sunlight", ("jazz", "pop"), 160), track(2, "Rough", ("hardrock",), 200),
                          track(3, "Short", ("pop",), 20), track(4, "Shared", ("pop",), 200, license="by-sa")]}  # fmt: skip
    asked, said = [], []
    found = finder.search(channel, ["winter", "throttled"], get=get_from(library=library, asked=asked), out=said.append)
    assert [item["title"] for item in found] == ["Winter Sunlight"], "рок, короткое и SA (ролик стал бы SA) — мимо"
    assert "поиск «throttled» не удался: OSError: HTTP Error 429: Too Many Requests" in said[0]
    openverse = [url for url in asked if url.startswith(finder.OPENVERSE)]
    assert "license=by%2Ccc0" in openverse[0] and "category=music" in openverse[0]
    asked.clear()
    finder.search(channel, ["winter"], get=get_from(library=library, asked=asked))
    assert not [url for url in asked if url.startswith(finder.OPENVERSE)], "выдача по слову — из кэша: 10 поисков в сутки"
    assert finder.from_openverse(track(5, "x", license="by-nd")) is None, "музыка в видео — переработка, ND её запрещает"


def test_the_model_picks_by_metadata_and_the_code_backs_it_up(channel):
    found = finder.search(channel, ["happy"], get=get_from())
    prompts = []

    def call(prompt):
        prompts.append(prompt)
        return {"pick": 2, "why": "весёлое"}

    picked = finder.choose(found, {"title": "Первый спуск", "mood": "радостное"}, "@SkiSchool", call=call)
    shown = sorted(found, key=finder.score, reverse=True)
    assert picked["id"] == shown[1]["id"] and picked["why"] == "весёлое"
    assert "«Первый спуск»" in prompts[0] and "радостное" in prompts[0] and "A happy little ukulele tune" in prompts[0]
    said = []
    fallback = finder.choose(found, {}, "@SkiSchool", call=lambda prompt: {"error": "HTTP 529"}, out=said.append)
    assert fallback["id"] == shown[0]["id"] and "HTTP 529" in said[0]
    assert finder.choose([], {}, "@SkiSchool") is None


def test_a_track_is_downloaded_once_with_its_license_beside_it(channel):
    downloads = []

    def download(url, dest):
        downloads.append(url)
        Path(dest).write_bytes(b"x" * 200_000)

    carefree = finder.incompetech(channel, get=get_from())[0]
    path = finder.fetch(channel, carefree, download=download, seconds=lambda path: 150.0)
    assert path == finder.auto_dir(channel) / "incompetech-carefree.mp3" and path.stat().st_size == 200_000
    meta = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    assert meta["credit"] == "Музыка: «Carefree» — Kevin MacLeod (incompetech.com), CC BY 4.0"
    finder.fetch(channel, carefree, download=download, seconds=lambda path: 150.0)
    assert downloads == [finder.INCOMPETECH_MP3 + "Carefree.mp3"], "скачанный трек не качаем снова"
    other = finder.incompetech(channel, get=get_from())[1]
    with pytest.raises(OSError, match="не похож на трек"):
        finder.fetch(channel, other, download=download, seconds=lambda path: 0.0)
    assert not list(finder.auto_dir(channel).glob("*.part")), "оборванный файл не остаётся"


def test_find_rotates_tracks_and_keeps_a_downloaded_one_for_a_silent_day(channel):
    def download(url, dest):
        Path(dest).write_bytes(b"x" * 200_000)

    kwargs = {"download": download, "seconds": lambda path: 150.0, "out": lambda *_: None}
    first, first_credit = finder.find(channel, {"search": ["happy"]}, get=get_from(), **kwargs)
    second, _ = finder.find(channel, {"search": ["happy"]}, get=get_from(), **kwargs)
    assert first != second, "тот же трек подряд не повторяется"
    assert first_credit.startswith("Музыка: «") and "Kevin MacLeod" in first_credit
    said = []
    (finder.auto_dir(channel) / finder.CATALOG_NAME).unlink()
    stock = finder.find(channel, {"search": ["nothing"]}, get=get_from(catalog=None), out=said.append)
    assert stock is not None and stock[0] in (first, second), "библиотеки молчат — скачанный раньше трек"
    assert "новый трек не подобран — беру скачанный раньше" in said[-1]


def test_nothing_found_and_nothing_downloaded_means_silence_said_honestly(channel):
    said = []
    assert finder.find(channel, {"search": ["nothing"]}, get=get_from(catalog=[]), out=said.append) is None
    assert "трека нет — ролик без звука" in said[-1]


def test_search_words_come_from_the_editor_then_the_channel_then_defaults(channel):
    asked = []

    def get(url):
        asked.append(url)
        raise OSError("offline")

    finder.find(channel, {"search": ["winter"]}, get=get, out=lambda *_: None)
    finder.find(dict(channel, music_search=["playful"]), {}, get=get, out=lambda *_: None)
    finder.find(channel, None, get=get, out=lambda *_: None)
    words = [urllib.parse.parse_qs(urllib.parse.urlparse(url).query)["q"][0] for url in asked if url.startswith(finder.OPENVERSE)]
    assert words == ["winter", "playful", "upbeat", "happy", "bright"]


def test_switched_off_means_no_network_at_all(channel, monkeypatch):
    monkeypatch.setenv("STUDIO_MUSIC_AUTO", "0")
    assert finder.find(channel, {}, get=lambda url: pytest.fail("сеть при выключенном подборе")) is None


class Engine:
    def __init__(self):
        self.calls = []

    def __call__(self, cmd, **kwargs):
        import subprocess

        if cmd[0] == "git":
            return subprocess.CompletedProcess(cmd, 0, stdout="a" * 40 + "\n", stderr="")
        args = cmd[3:]
        self.calls.append(args)
        if args[0] == "reel":
            Path(args[args.index("--out") + 1]).write_text("{}", encoding="utf-8")
            Path(args[args.index("--caption-out") + 1]).write_text("<b>Склон</b>\n\n#ГорныеЛыжи\n", encoding="utf-8")
        else:
            Path(args[2]).write_bytes(b"video")
        return subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")


def test_build_takes_the_owners_mp3_first_and_otherwise_a_found_track_with_its_credit(tmp_path):
    media = tmp_path / "ski-media"
    (media / "incoming").mkdir(parents=True)
    channel = {"id": "ski", "title": "@SkiSchool", "media": media, "profile": "p.json", "brand": "b.json", "folder": "incoming"}
    cfg = {"dir": str(tmp_path / "fs"), "ref": "a" * 40, "repo": "", "workers": 2}
    found_track = tmp_path / "found.mp3"
    asked = []

    def find(chan, brief, out=print, call=None):
        asked.append(brief)
        return found_track, "Музыка: «Upbeat & Bright» — Автор 1, CC BY 3.0"

    engine = Engine()
    files = issue.build(cfg, channel, tmp_path / "out", "2026-W51", run=engine, out=lambda *_: None,
                        music_brief={"search": ["upbeat"]}, find_music=find)  # fmt: skip
    render = engine.calls[-1]
    assert render[render.index("--music") + 1] == str(found_track) and asked == [{"search": ["upbeat"]}]
    post = files["post"].read_text(encoding="utf-8")
    assert post.endswith("#ГорныеЛыжи\n\nМузыка: «Upbeat &amp; Bright» — Автор 1, CC BY 3.0\n"), "автор — последней строкой"
    assert files["credit"] == "Музыка: «Upbeat & Bright» — Автор 1, CC BY 3.0" and files["music"] == "found"
    (media / "music").mkdir()
    (media / "music" / "telegram-9.mp3").write_bytes(b"track")
    engine = Engine()
    files = issue.build(cfg, channel, tmp_path / "out2", "2026-W51", run=engine, out=lambda *_: None, find_music=find)
    assert engine.calls[-1][engine.calls[-1].index("--music") + 1] == str(media / "music") and len(asked) == 1
    assert "Музыка:" not in files["post"].read_text(encoding="utf-8"), "свои MP3 хозяев — без подбора и без строки автора"
    assert files["music"] == "own"


@pytest.mark.parametrize("service", ["studio-channel-bots.service", "studio-watch.service"])
def test_studio_services_have_room_for_a_render(service):
    """20.12: рендер ролика с клипом — пик anon 2,5 ГБ; при MemoryMax=1G OOM-killer убил сервис посреди сборки."""
    unit = (REPO / "docker" / "studio" / service).read_text(encoding="utf-8")
    limit = next(line.split("=", 1)[1] for line in unit.splitlines() if line.startswith("MemoryMax="))
    assert limit.endswith("G") and int(limit[:-1]) >= 3
