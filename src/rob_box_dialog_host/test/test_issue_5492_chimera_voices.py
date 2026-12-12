"""Химера в каталоге голосов и поиск голоса по каталогу всех провайдеров (rob_box_project#5492).

Слово Шифу 11.12: «химера также переключается как и другие голоса … говори химерой детским … или химера - тогда
включится химера мужской». Каталог - один источник: провайдеры тулов, владелец голоса и грамматика читают его.
"""

from __future__ import annotations

import pytest

from rob_box_dialog_host import tts_voice_registry as registry


def test_chimera_is_a_provider_with_three_bodies_and_a_male_default():
    assert registry.voices_for("chimera") == ["chimera_male", "chimera_female", "chimera_child"]
    assert registry.default_voice_for("chimera") == "chimera_male"  # «говори химерой» без уточнения - мужской
    assert registry.known_provider("chimera") == "chimera"
    assert registry.PROVIDER_LABELS["chimera"] == "Химера"
    assert set(registry.PROVIDER_LABELS) == set(registry.PROVIDER_VOICES) == set(registry.DEFAULT_VOICES)


def test_chimera_voices_have_names_languages_and_presets_like_any_voice():
    assert [registry.voice_display_name("chimera", voice) for voice in registry.voices_for("chimera")] == [
        "Химера", "Химера женская", "Химера детская"]
    assert registry.spoken_languages("chimera") == ["ru"]
    assert registry.provider_speaks("chimera", "ru") and not registry.provider_speaks("chimera", "en")
    for voice in registry.voices_for("chimera"):
        assert registry.sing_preset_for("chimera", voice).vocal_gender in ("m", "f")
        assert registry.voice_info_for("chimera", voice)["language"] == "ru-RU"
    # роли сказки при звучащей Химере - её же тембры, кроме рассказчика
    assert registry.role_voices_for("chimera", "chimera_male") == ["chimera_female", "chimera_child"]


@pytest.mark.parametrize("name, voice", [
    ("chimera_child", "chimera_child"), ("Химера", "chimera_male"), ("химера", "chimera_male"),
    ("Химера мужская", "chimera_male"), ("Химера женская", "chimera_female"), ("Химера женский", "chimera_female"),
    ("Химера детская", "chimera_child"), ("Химера детский", "chimera_child"),
    ("male", "chimera_male"), ("child", "chimera_child"),  # внутри своего провайдера хвост id - имя
])
def test_chimera_voice_is_resolved_by_id_and_names_inside_its_provider(name, voice):
    assert registry.resolve_voice("chimera", name) == (voice, False)


def test_overview_of_voices_names_chimera_with_the_rest():
    overview = {row["provider"]: row for row in registry.providers_overview("minimax")}
    assert set(overview) == set(registry.PROVIDER_VOICES)
    assert overview["chimera"]["label"] == "Химера" and overview["chimera"]["voices_count"] == 3
    assert [sample["name"] for sample in overview["chimera"]["samples"]] == ["Химера", "Химера женская"]


# ── голос по каталогу всех провайдеров ─────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("name, prefer, found", [
    ("Химера детская", "minimax", ("chimera", "chimera_child")),
    ("химера", "minimax", ("chimera", "chimera_male")),
    ("chimera_female", "yandex", ("chimera", "chimera_female")),
    ("alena", "minimax", ("yandex", "alena")),
    ("Алёна", "minimax", ("yandex", "alena")),
    ("Надёжный мужчина", "chimera", ("minimax", "Russian_ReliableMan")),
    ("Russian_ReliableMan", "chimera", ("minimax", "Russian_ReliableMan")),
    ("Весельчак", "silero", ("minimax", "English_Jovialman")),
    ("Джовиалмен", "yandex", ("minimax", "English_Jovialman")),
])
def test_voice_is_found_at_the_only_provider_that_has_it(name, prefer, found):
    assert registry.find_voice(name, prefer) == found


@pytest.mark.parametrize("name, prefer, found", [
    ("male", "chimera", ("chimera", "chimera_male")),               # у звучащего - все его имена, и хвост id
    ("Весельчак", "minimax", ("minimax", "English_Jovialman")),
    ("zahar", "yandex", ("yandex", "zahar")),
])
def test_the_sounding_provider_answers_first(name, prefer, found):
    assert registry.find_voice(name, prefer) == found


@pytest.mark.parametrize("name", ["male", "female", "child", "Терминатор", "", None])
def test_a_word_that_is_not_a_voice_name_finds_nothing_elsewhere(name):
    """«male» - слово о поле, а не имя голоса: хвост id чужого провайдера именем не считается (#4086: код не
    угадывает). Иначе «говори мужским голосом» от модели (``voice="male"``) уводило бы робота в Химеру."""
    assert registry.find_voice(name, "minimax") == ("", "")
    assert registry.find_voice(name, "yandex") == ("", "")


def test_the_tail_of_an_id_names_a_voice_only_at_its_own_provider():
    assert registry.find_voice("ReliableMan", "minimax") == ("minimax", "Russian_ReliableMan")
    assert registry.find_voice("ReliableMan", "yandex") == ("", "")
    assert registry.find_voice("ReliableMan", "chimera") == ("", "")


def test_voice_ids_are_unique_across_providers():
    """На id держится поиск по каталогу: одинаковый id у двух провайдеров сделал бы ``find_voice`` слепым."""
    ids = [voice for voices in registry.PROVIDER_VOICES.values() for voice in voices]
    assert len(ids) == len(set(ids))


# ── реестр имён Tier-1: голоса остальных провайдеров ссылками ────────────────────────────────────────────────────────


def test_voices_elsewhere_are_references_with_the_same_names():
    elsewhere = registry.named_voices_elsewhere("minimax")
    providers = {entry[0].split(registry.VOICE_REF_SEP)[0] for entry in elsewhere}
    assert providers == set(registry.PROVIDER_VOICES) - {"minimax"}
    assert ("chimera:chimera_child", "Химера детская", "Химера детский") in elsewhere
    assert ("yandex:alena", "Алёна") in elsewhere
    assert len(elsewhere) == sum(len(v) for p, v in registry.PROVIDER_VOICES.items() if p != "minimax")
    assert len(registry.named_voices_elsewhere("")) == sum(len(v) for v in registry.PROVIDER_VOICES.values())


def test_chimera_never_serves_as_a_fallback():
    assert registry.ON_REQUEST_PROVIDERS == frozenset({"chimera"})
    assert registry.ROBOT_DEFAULT_PROVIDER not in registry.ON_REQUEST_PROVIDERS
