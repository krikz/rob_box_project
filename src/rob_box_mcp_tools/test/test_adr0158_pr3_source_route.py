"""ADR-0158 PR-3 — ``request_music``/``generate_music`` идут путём музыки: кэш генераций, честный отказ, фразы кода.

Живой прогон 13.10: «сгенерируй пиздатый музон своим голосом» → синтез и «Включаю музыку.». Теперь: трек кэша, спетый
голосом робота, с фразой кода о том, что генерации нет; кэша нет — отказ с фразой, синтез не ставится.
"""

from datetime import datetime, timezone

import pytest

from rob_box_mcp_tools.base import MCPToolResult
from rob_box_mcp_tools.engine.gen.library import GeneratedMusicLibrary
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_mcp_tools.engine.source_route import MOOD_STYLES, cache_track, cache_tracks, in_mood
from rob_box_mcp_tools.engine.engine_tools import (SOURCE_DECLINED, DjSetTool, GenerateMusicTool,
                                                   RequestMusicTool)
from rob_box_dialog_host.media_phrases import SOURCE_DECLINED_REASON, launch_text, source_phrase
from rob_box_music import knowledge as kn
from rob_box_music.source import SourceAsk, SourceContext, source_ask, source_candidates

from .test_engine_session import _rig

pytestmark = pytest.mark.unit

LIVE = "Робот, сгенерируй пиздатый музон своим голосом"


@pytest.fixture
def library(tmp_path):
    lib = GeneratedMusicLibrary(str(tmp_path / "music_library"))
    for variant in (0, 1):
        lib.save_track(b"ID3song%d" % variant, prompt="grunge", title="Я робот (РОББОКС)", kind="robot_song",
                       style_key="grunge", genre="grunge", task_id="7e10941d", variant=variant,
                       voice="Russian_ReliableMan")
    lib.save_track(b"ID3inst", prompt="grunge", title="Robbox Grunge Test", kind="instrumental", style_key="grunge",
                   is_instrumental=True, task_id="f7cff936", variant=0)
    return lib


def _tools(rig, library=None, played=None):
    dj = DjSetTool(None, rig.owner, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(), seed=lambda: 4242)

    def play(track_id):
        played.append(track_id)
        return MCPToolResult(success=True, data={"ok": True, "track_id": f"gen_{track_id[:8]}_1", "started": True})

    req = RequestMusicTool(None, rig.owner, dj, melodies=lambda ids: {}, seed=lambda: 777, records=lambda ids: {},
                           words=lambda word: ThemeHits(), gen_library=lambda: library,
                           play_cached=play if played is not None else None)
    return req, GenerateMusicTool(None, req)


def test_codes_agree_with_the_voice_side():
    assert SOURCE_DECLINED == SOURCE_DECLINED_REASON


def test_live_phrase_plays_the_robot_song_from_cache_and_says_why(library):
    rig, played = _rig(), []
    req, _gen = _tools(rig, library, played)
    result = req.execute(intent="track", text="сгенерируй музон", heard_text=LIVE)
    assert result.success and result.data["source"] == "cache" and result.data["started"] is True
    assert len(played) == 1 and result.data["title"] == "Я робот (РОББОКС)"
    assert launch_text("Включаю музыку.", result.data) == (
        "Сгенерировать песню своим голосом сейчас не могу: генерация у меня ещё не подключена. "
        "Ставлю спетое раньше своим голосом: «Я робот (РОББОКС)».")
    assert rig.owner.is_playing() is not True  # синтез не ставился


def test_without_cache_it_declines_with_a_code_phrase_and_plays_nothing():
    rig = _rig()
    req, gen = _tools(rig)
    for result in (req.execute(intent="track", text="сгенерируй музон", heard_text=LIVE),
                   gen.execute(kind="robot_song", heard_text=LIVE)):
        assert not result.success and result.data["reason"] == SOURCE_DECLINED
        # другая клетка вилки Шифу 27.10: генерации нет — робот предлагает спеть сам вживую под синт
        assert source_phrase(result.error) == ("Сгенерировать песню своим голосом сейчас не могу: генерация у меня ещё "
                                               "не подключена. Могу спеть сам вживую под синт.")
    assert rig.owner.is_playing() is not True


def test_generate_music_is_a_request_even_without_the_word(library):
    """«поставь что-нибудь» + LLM позвала ``generate_music`` — это просьба сгенерировать: кэш, а не синтез молча."""
    rig, played = _rig(), []
    _req, gen = _tools(rig, library, played)
    result = gen.execute(kind="instrumental", style="grunge", heard_text="поставь что-нибудь")
    assert result.success and result.data["title"] == "Robbox Grunge Test"
    assert result.data["source_message"].startswith("Сгенерировать сейчас не могу: генерация у меня ещё не подключена.")
    assert not gen.execute(kind="opera").success  # перечень, а не свободная строка


def test_plain_club_order_is_unchanged_synth(library):
    rig, played = _rig(), []
    req, _gen = _tools(rig, library, played)
    result = req.execute(intent="track", text="поставь клубный трек")
    assert result.success and result.data["track_id"].startswith("req00777:") and played == []
    assert "source_note" not in result.data


def _with_a_calm_track(library):
    library.save_track(b"ID3calm", prompt="lofi", title="Ночной спокойный лаунж", kind="instrumental", style_key="lofi",
                       is_instrumental=True, task_id="calm", variant=0)
    return SourceContext(cache=cache_tracks(library), gen_ready=True, balance=100.0, day_left=100.0)


def test_calm_music_is_the_calm_track_made_before_not_a_club(library):
    """Робот, 28.12.2026: «включи что-нибудь спокойное» заиграло клубом на 122 удара, а в кэше лежал спокойный лаунж."""
    _with_a_calm_track(library)
    rig, played = _rig(), []
    req, _gen = _tools(rig, library, played)
    result = req.execute(intent="track", text="что нибудь спокойное", mood="calm",
                         heard_text="Робот, включи что нибудь спокойное")
    assert result.success and result.data["title"] == "Ночной спокойный лаунж" and len(played) == 1
    assert result.data["source_message"] == "Ставлю сочинённое раньше: «Ночной спокойный лаунж».", (
        "лоуфай человек не называл: оправдываться за него робот не должен")
    ask, ctx = in_mood(SourceAsk(), _with_a_calm_track(library), "calm")
    paths = {option.id.split(":")[0] for option in source_candidates(ask, ctx)[0]}
    assert ask.genre == "lofi" and paths == {"cache"}, "за «что-нибудь спокойное» платить не просили"


@pytest.mark.parametrize("text, mood", [
    ("включи весёлый рок", "bright"), ("включи музыку", ""), ("включи спокойный рок", "calm"),
    ("сгенерируй спокойную музыку", "calm"), ("поставь спокойный ритм на ренардо", "calm"), ("сделай спокойнее", "calm"),
])
def test_what_the_person_named_is_stronger_than_the_mood(library, text, mood):
    ask, ctx = source_ask(text), _with_a_calm_track(library)
    assert in_mood(ask, ctx, mood) == (ask, ctx)


def test_merry_music_is_not_a_slow_violin(library):
    """Робот, 28.12.2026: «включи весёлую музыку» поставило «Sealed Vessel - Violin Solo», 60 ударов в минуту."""
    for style in ("orchestral", "chiptune", "lofi", ""):
        library.save_track(b"ID3" + style.encode(), prompt=style, title=style or "без стиля", kind="cover",
                           style_key=style, is_instrumental=True, task_id=f"t-{style}", variant=0)
    ctx = SourceContext(cache=cache_tracks(library), gen_ready=True, balance=100.0, day_left=100.0)
    titles = {mood: {row.title for row in in_mood(SourceAsk(), ctx, mood)[1].cache if row.kind == "cover"}
              for mood in ("bright", "playful", "epic")}
    assert titles == {"bright": {"chiptune"}, "playful": {"chiptune"}, "epic": {"orchestral"}}
    ask, merry = in_mood(SourceAsk(), ctx, "bright")
    paths = {option.id.split(":")[0] for option in source_candidates(ask, merry)[0]}
    assert paths == {"synth", "generate", "cache"}, "свой синт весёлое играет: он и новое остаются в выборе"


def test_every_mood_of_the_order_has_ready_styles():
    assert set(MOOD_STYLES) == set(kn.MOOD_ENERGY)
    assert {style for styles in MOOD_STYLES.values() for style in styles} <= set(kn.GEN_STYLES)


def test_without_a_calm_track_the_order_stays_as_it_was(library):
    """Синт лоуфай не играет, а новая генерация - деньги: просьба идёт прежним путём, без отказа."""
    ctx = SourceContext(cache=cache_tracks(library), gen_ready=True, balance=100.0, day_left=100.0)
    assert in_mood(SourceAsk(), ctx, "calm") == (SourceAsk(), ctx)


def test_generation_ask_without_cache_plays_synth_and_says_so():
    rig = _rig()
    req, _gen = _tools(rig)
    result = req.execute(intent="track", text="сгенерируй музыку", heard_text="сгенерируй музыку")
    assert result.success and result.data["source"] == "synth"
    assert launch_text("Включаю музыку.", result.data) == (
        "Сгенерировать сейчас не могу: генерация у меня ещё не подключена, играю своё. Включаю музыку.")


def test_cache_rows_become_candidates(library):
    tracks = cache_tracks(library)
    assert {t.title for t in tracks} == {"Я робот (РОББОКС)", "Robbox Grunge Test"}
    assert len({t.group for t in tracks}) == 2  # варианты одной задачи — одна группа
    legacy = cache_track({"id": "x", "title": "Весна пришла", "kind": "", "genre": "indie folk",
                          "is_instrumental": 0, "last_played_at": "2026-10-13T10:00:00+00:00"},
                         datetime(2026, 10, 13, 12, 0, tzinfo=timezone.utc))
    assert (legacy.kind, legacy.style_key, legacy.played_ago_h) == ("song", "", 2.0)


def test_day_left_is_counted_from_the_ledger_not_a_stub(tmp_path):
    """Остаток дня — дневной лимит минус траты ``gen_ledger`` за сегодня; вчерашние не считаются."""
    from rob_box_mcp_tools.engine.gen.budget import DAILY_CREDITS_DEFAULT
    from rob_box_mcp_tools.engine.source_route import day_left

    lib = GeneratedMusicLibrary(str(tmp_path / "music_library"))
    assert day_left(lib) == DAILY_CREDITS_DEFAULT and day_left(None) == 0.0
    now = datetime.now(timezone.utc).replace(microsecond=0)
    lib.ledger.record_spend("today", 12.0, ts=now.isoformat())
    lib.ledger.record_spend("old", 12.0, ts=now.replace(year=now.year - 1).isoformat())
    assert day_left(lib) == DAILY_CREDITS_DEFAULT - 12.0
