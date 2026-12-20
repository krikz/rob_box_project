"""Ролик к посту не про заезды — карточка самого поста в движении, а не чужой прогон склада (20.12).

С тех пор как каталог песочницы снова читается (#6444), к любому посту были «возможны» ролики из прогонов склада:
к посту про сон лица кнопка «Видео» собрала бы сравнение двух заездов. Теперь пост не про заезды, и прогон не
просили, — ролик из самого поста: заголовок и главная мысль появляются по очереди.
"""

import json
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402
import studio_media as smedia  # noqa: E402
import studio_render as render  # noqa: E402
import studio_video as video  # noqa: E402

POST = {
    "id": "p20261220-200",
    "title": "Сон лица по пустому кадру и тишине 10 минут",
    "fact_keys": ["pr:4802"],
    "tags": ["#роббокс", "#какэтоработает", "#дневник"],
    "body_html": (
        "<b>Робот засыпает, когда кадр пустой и вокруг тихо</b>\n\n"
        "Пока камера не видит никого и тишина длится 10 минут, лицо робота уходит в сон.\n\n"
        "<blockquote expandable>Условие сна: пустой кадр и 10 минут тишины.</blockquote>\n\n"
        "#роббокс #какэтоработает #дневник"
    ),
}
FACTS = [
    {
        "kind": "merged_pr",
        "key": "pr:4802",
        "claim": "PR #4802 влит в develop: feat(face): сон лица по пустому кадру и тишине 10 минут (#3780 C)",
        "merged_at": "2026-11-17T19:39:38Z",
    }
]
CATALOG = [
    {"id": "depot", "label": "склад Depot: вид сверху и камера", "kind": "frames", "topic": ""},
    {"id": "depot4694_m1tail_20261118T0538Z", "label": "прогон m1tail", "kind": "poses", "topic": "", "role": ""},
    {"id": "depot4694_m1yaw_20261118T0239Z", "label": "прогон m1yaw", "kind": "poses", "topic": "", "role": ""},
]


class Progress:
    def __init__(self):
        self.lines = []

    def step(self, text, action=""):
        self.lines.append(text)

    def note(self, text):
        self.lines.append(text)


def test_post_card_is_possible_only_for_a_post_with_text():
    options = video.feasible(POST, FACTS, CATALOG)
    assert "post_card" in options and "compare" in options and "top_view" in options
    assert "post_card" not in video.feasible({"title": "t", "fact_keys": []}, [], CATALOG)


@pytest.mark.parametrize("request_text", ["сделай видео", "анимацию", "сделай карточку", ""])
def test_a_post_not_about_runs_gets_its_own_card_not_a_warehouse_run(request_text):
    options = video.feasible(POST, FACTS, CATALOG)
    plan = video.plan_by_code(POST, request_text, CATALOG, options, FACTS)
    assert plan["template"] == "post_card" and plan["runs"] == []


def test_the_card_goes_before_a_timeline_of_the_same_area():
    """20.12: «Анимация» к посту о карточке «кто перед роботом» собрала таймлайн пяти правок мостика."""
    sibling = dict(FACTS[0], key="pr:4790", claim="PR #4790 влит в develop: feat(face): лицо щурится на ярком свете",
                   source="PR #4790 (u)", merged_at="2026-11-15T10:00:00Z")  # fmt: skip
    facts = FACTS + [sibling]
    options = video.feasible(POST, facts, CATALOG)
    assert "timeline" in options and "post_card" in options, "таймлайн той же области собрать можно"
    plan = video.plan_by_code(POST, "анимацию", CATALOG, options, facts)
    assert plan["template"] == "post_card"


@pytest.mark.parametrize("request_text", ["покажи прогон сверху", "видео до и после", "самый длинный заезд по складу"])
def test_asking_for_a_run_still_gets_the_run(request_text):
    options = video.feasible(POST, FACTS, CATALOG)
    plan = video.plan_by_code(POST, request_text, CATALOG, options, FACTS)
    assert plan is None or plan["template"] != "post_card"


def test_the_code_decides_without_the_model_and_a_model_plan_is_valid():
    def no_model(*_args, **_kwargs):
        raise AssertionError("модель не нужна: решает код")

    plan, why = video.choose_plan(POST, "видео", FACTS, CATALOG, "mp4", ask=no_model)
    assert plan["template"] == "post_card" and "выбрал код" in why
    options = video.feasible(POST, FACTS, CATALOG)
    assert video.validate_plan({"template": "post_card", "runs": [], "title": "Сон лица"}, options, CATALOG) == []


def test_post_card_builds_a_short_animation(tmp_path):
    pytest.importorskip("PIL")
    progress = Progress()
    ctx = video.Context(gate=None, work=tmp_path, facts=FACTS, record=POST, progress=progress)
    path, reason = video.BUILDERS["post_card"]({"template": "post_card", "runs": []}, "gif", ctx, CATALOG)
    assert reason == "" and path.name == "p20261220-200-post-card.gif"
    from PIL import Image

    with Image.open(path) as animation:
        assert animation.size == (1280, 720) and animation.n_frames > 1
    assert any("анимированную инфографику" in line for line in progress.lines)


def _duration(path: Path) -> float:
    done = subprocess.run(
        ["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "json", str(path)],
        capture_output=True, text=True, check=True,
    )  # fmt: skip
    return float(json.loads(done.stdout)["format"]["duration"])


@pytest.mark.skipif(shutil.which("ffmpeg") is None or shutil.which("ffprobe") is None, reason="нужны ffmpeg и ffprobe")
def test_video_of_the_card_holds_the_finished_picture(tmp_path):
    """ffmpeg теряет длительность последнего кадра GIF: ролик карточки выходил на 0,6 с вместо показа картинки."""
    pytest.importorskip("PIL")
    ctx = video.Context(gate=None, work=tmp_path, facts=FACTS, record=POST, progress=Progress())
    path, reason = video.build({"template": "post_card", "runs": []}, "mp4", ctx, CATALOG)
    assert reason == "" and path.suffix == ".mp4"
    elements = len(smedia.fitting_card_spec(POST, FACTS)["lines"]) + 1  # заголовок и строки появляются по очереди
    appear = elements * 0.5
    assert appear + 2.8 <= _duration(path) <= appear + 3.3, "полсекунды на элемент и три секунды готовой карточки"


def test_gif_to_mp4_keeps_the_last_frame_in_the_studio_and_in_the_album(tmp_path, monkeypatch):
    seen = []

    def fake_ffmpeg(cmd, **kwargs):
        seen.append(cmd)
        return subprocess.CompletedProcess(cmd, 0, "", "")

    render.gif_to_mp4(tmp_path / "a.gif", tmp_path / "a.mp4", run=fake_ffmpeg)
    assert seen[-1][seen[-1].index("-vf") + 1].startswith("fps=25,") and "-nostdin" in seen[-1]
    monkeypatch.setattr(lib.subprocess, "run", lambda cmd, **kwargs: seen.append(cmd))
    lib.gif_to_mp4(tmp_path / "b.gif", tmp_path / "w")
    assert seen[-1][seen[-1].index("-vf") + 1].startswith("fps=25,") and "-nostdin" in seen[-1]


def test_reader_title_has_no_card_number():
    claim = "PR #4802 влит в develop: feat(face): сон лица по пустому кадру и тишине 10 минут (#3780 C)"
    assert smedia.reader_title(claim) == "Сон лица по пустому кадру и тишине 10 минут"
