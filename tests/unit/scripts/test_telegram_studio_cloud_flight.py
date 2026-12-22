"""Просьба о пролёте к черновику про скан — ролик по облаку точек, а не карточка поста.

22.12 Шифу написал в чат студии к черновику «Робот снял мастерскую в 3D за один оборот»: «Вот тебе материалы для
видео сделай прикольный пролет по мастерской будто мы шмель или муха». Студия собрала карточку поста (0,1 МБ):
шаблоны «Видео» про облако точек не знали.
"""

import json
import os
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_cloud  # noqa: E402
import studio_motion as motion  # noqa: E402

# версии движка с `cloud --style fly` (feed-studio#39); новый пин — сюда же
ENGINE_WITH_FLY = {"afa4e01ace7297d03100ee59f77ff801580a4cfa": "feed-studio#39"}


def test_the_pinned_engine_can_fly():
    config = json.loads((REPO / "docker" / "studio" / "feed-studio.json").read_text(encoding="utf-8"))
    assert config["ref"] in ENGINE_WITH_FLY, "просьба «полёт мухи» зовёт cloud --style fly (feed-studio#39)"

REQUEST = "Вот тебе материалы для видео сделай прикольный пролет по мастерской будто мы шмель или муха"
SCAN_DRAFT = {
    "id": "p20261221-366",
    "title": "Робот снял мастерскую в 3D за один оборот",
    "body_html": "<b>Робот снял мастерскую в 3D за один оборот</b>\n\nИз записи собрали облако из 108 792 цветных точек."
    "\n\n#роббокс",
    "message_id": 410,
    "message_kind": "media",
}


def ply(path: Path, faces: int = 0) -> Path:
    header = "ply\nformat binary_little_endian 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\n"
    if faces:
        header += f"element face {faces}\nproperty list uchar int vertex_indices\n"
    path.write_bytes((header + "end_header\n").encode("ascii") + b"\x00" * 36)
    return path


def test_the_owners_words_on_a_scan_draft_are_a_flight_request():
    assert studio_cloud.flight_request(SCAN_DRAFT, REQUEST)
    assert studio_cloud.flight_style(REQUEST) == "fly", "муха и шмель — полёт мухи"
    assert studio_cloud.flight_style("сделай облёт сверху") == "orbit"
    other = dict(SCAN_DRAFT, title="Робот читает реп химерой", body_html="<b>Реп</b>")
    assert not studio_cloud.flight_request(other, "сделай видео побыстрее"), "обычная просьба «Видео» — прежний путь"
    assert not studio_cloud.flight_request(other, "пролёт над столом"), "черновик не про скан и в просьбе скана нет"
    assert studio_cloud.flight_request(other, "сделай пролёт по скану мастерской"), "скан назван в самой просьбе"


def test_the_same_route_until_another_one_is_asked_for():
    assert studio_cloud.flight_seed(SCAN_DRAFT, REQUEST) == 0
    flown = dict(SCAN_DRAFT, last_motion={"template": "cloud", "seed": 2})
    assert studio_cloud.flight_seed(flown, "ещё раз пришли полёт") == 2
    assert studio_cloud.flight_seed(flown, "другой полёт") == 3
    assert studio_cloud.flight_seed(dict(SCAN_DRAFT, last_motion={"template": "reel", "seed": 7}), "другой полёт") == 0


def test_the_newest_point_cloud_is_taken_and_a_mesh_of_cubes_is_not(tmp_path):
    old = ply(tmp_path / "300-old.ply")
    cloud = ply(tmp_path / "386-cloud.ply")
    cubes = ply(tmp_path / "387-workshop_cubes.ply", faces=12)
    (tmp_path / "391-notes.txt").write_text("не облако", encoding="utf-8")
    now = time.time()
    os.utime(old, (now - 20 * 86400, now - 20 * 86400))
    os.utime(cloud, (now - 100, now - 100))
    os.utime(cubes, (now - 50, now - 50))
    assert studio_cloud.latest_scan(tmp_path, now=now) == cloud, "кубики того же скана — меш, их не рисуем точками"
    os.utime(cloud, (now - 20 * 86400, now - 20 * 86400))
    assert studio_cloud.latest_scan(tmp_path, now=now) is None, "облака старше двух недель не берём"


def test_render_passes_the_fly_style_and_seed_to_the_engine(tmp_path, monkeypatch):
    seen = []

    def engine(config, run):
        def call(args, timeout):
            seen.append(args)
            out = Path(args[2])
            out.write_bytes(b"mp4")
            Path(args[args.index("--json") + 1]).write_text('{"points": 3, "seconds": 12.0}', encoding="utf-8")
            return subprocess.CompletedProcess(args, 0, "", "")

        return call

    monkeypatch.setattr(studio_cloud.feed_reel, "load_config", lambda: {"dir": "/fs", "brand": "brand.json"})
    monkeypatch.setattr(studio_cloud.feed_reel, "ensure_ref", lambda config, run: "")
    monkeypatch.setattr(studio_cloud.feed_reel, "_engine", engine)
    scan = ply(tmp_path / "386-cloud.ply")
    out, stats, reason = studio_cloud.render(scan, style="fly", seed=3)
    assert reason == "" and out.name == "386-cloud.fly-3.mp4" and stats["points"] == 3
    assert seen[0][seen[0].index("--style") + 1] == "fly" and seen[0][seen[0].index("--seed") + 1] == "3"
    assert seen[0][seen[0].index("--title") + 1] == studio_cloud.FLY_TITLE
    out, _, _ = studio_cloud.render(scan)
    assert out.name == "386-cloud.flight.mp4" and "--style" not in seen[1], "прежний пролёт — прежние аргументы"


class Bot:
    def __init__(self):
        self.calls = []

    def send_media(self, chat_id, path, caption="", keyboard=None, above=False):
        self.calls.append(("sendMedia", Path(path).name, caption))
        return {"ok": True, "result": {"message_id": 411}}

    def delete_message(self, chat_id, message_id):
        self.calls.append(("deleteMessage", message_id))
        return {"ok": True}


class Progress:
    def __init__(self):
        self.steps, self.notes, self.finished, self.failed = [], [], None, None

    def step(self, text, action="typing"):
        self.steps.append(text)

    def note(self, text):
        self.notes.append(text)

    def finish(self, text="Готово"):
        self.finished = text

    def fail(self, reason):
        self.failed = reason


def test_a_flight_request_draws_the_flight_instead_of_a_post_card(tmp_path, monkeypatch):
    inbox = tmp_path / "media" / "inbox"
    inbox.mkdir(parents=True)
    scan = ply(inbox / "386-cloud.ply")
    flown = tmp_path / "386-cloud.fly-0.mp4"
    calls = {}

    def render(path, run=None, style="orbit", seed=0):
        calls["render"] = (Path(path).name, style, seed)
        flown.write_bytes(b"x" * 2048)
        return flown, {"seconds": 12.0}, ""

    def no_plan(*args, **kwargs):
        raise AssertionError("шаблоны «Видео» для пролёта не нужны")

    monkeypatch.setattr(motion.jobs, "run_dir", lambda: tmp_path)
    monkeypatch.setattr(motion.studio_cloud, "render", render)
    monkeypatch.setattr(motion.video, "choose_plan", no_plan)
    monkeypatch.setattr(motion.material, "runs_catalog", no_plan)
    monkeypatch.setattr(motion.jobs, "save_fields", lambda state_path, post_id, fields: calls.setdefault("saved", fields))
    bot, progress = Bot(), Progress()
    assert motion.refine_motion(bot, tmp_path / "state.json", dict(SCAN_DRAFT), [], motion.cs.ACTION_VIDEO, progress,
                                42, request=REQUEST)  # fmt: skip
    assert calls["render"] == (scan.name, "fly", 0)
    sent = [call for call in bot.calls if call[0] == "sendMedia"]
    assert sent and sent[-1][1] == flown.name, "черновик приходит с пролётом"
    assert studio_cloud.NOTE in sent[-1][2], "в тексте не было «нарисовано» — строка кодом"
    saved = calls["saved"]
    assert saved["media_choice"] == "cloud:fly:0" and saved["last_motion"]["template"] == "cloud"
    assert saved["last_motion"]["seed"] == 0 and saved["last_motion"]["scan"] == str(scan)
    assert "полёт мухи" in progress.finished and progress.failed is None


def test_without_a_scan_in_the_inbox_the_usual_video_path_stays(tmp_path, monkeypatch):
    (tmp_path / "media" / "inbox").mkdir(parents=True)
    monkeypatch.setattr(motion.jobs, "run_dir", lambda: tmp_path)
    monkeypatch.setattr(motion.material, "runs_catalog", lambda gate: ([], "нет песочницы"))
    monkeypatch.setattr(motion.video, "choose_plan", lambda *args: (None, "нечего собрать"))
    progress = Progress()
    assert not motion.refine_motion(Bot(), tmp_path / "state.json", dict(SCAN_DRAFT), [], motion.cs.ACTION_VIDEO,
                                    progress, 42, request=REQUEST, gate=object())  # fmt: skip
    assert any("облака точек во входящих нет" in note for note in progress.notes)
    assert progress.failed == "нечего собрать"
