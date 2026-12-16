"""Unit-тесты ``voice_picker.validate_voice_choice`` — pure-функции для issue #2138.

Тесты чистые — не требуют rclpy/geometry_msgs/audio_common_msgs, чтобы
запускаться на dev-env без Docker (соответствует pattern
``test_voice_state.py``, ``test_battery.py`` и др. в этом каталоге).

Контекст (см. docs/plans/2026-09-08-operator-agent-live-debug-handoff.md
§6 «Открытое» и task body t_0980642f):

До фикса ``QuestBridge.set_voice`` валидировал ``voice_id`` через
компайл-тайм реестр ``rob_box_dialog_host.tts_voice_registry``. В образе
``rob-box-quest`` этого пакета нет (как и в mcp_tools — см. защищённый
импорт с fallback ``[]``). В итоге на роботе ``voices_for(provider)``
всегда возвращал пустой список → ``set_voice`` ВСЕГДА отдавал
``tts_unreachable`` для любого голоса, при живом TTS-стеке. Issue #2138.

Фикс: источник истины — то, что tts_node реально опубликовал в
latched-топик ``/voice/tts/voices`` (его кэш уже держит QuestBridge).
Кэш — это ``list[dict[...]]`` от ``voice_info_for``, валидация чистая.

Этот модуль выделяет чистую часть (cache + voice_id → verdict), чтобы
её можно было тестировать без ROS-стека и без импорта ``QuestBridge``
(который тянет ``audio_common_msgs`` и skip'ается на dev-env).
"""

from __future__ import annotations

import pytest

from rob_box_quest.streams.voice_picker import (
    VOICE_UNAVAILABLE_REASON,
    VOICE_UNREACHABLE_REASON,
    VoiceChoice,
    VoicesVerdict,
    pick_voice,
    probe_source_alive,
    voices_cache_verdict,
    voices_snapshot,
)


# --- Базовый контракт -------------------------------------------------------


class TestPickVoiceContract:
    """pick_voice — чистая функция, контракт из task body t_0980642f."""

    def test_cache_with_voice_returns_ok_with_applied_id(self):
        cache = [
            {"voice_id": "alena"},
            {"voice_id": "anton"},
        ]
        result = pick_voice(cache, voice_id="alena")
        assert result == VoiceChoice(ok=True, reason=None, available=None)

    def test_cache_empty_returns_tts_unreachable(self):
        """Пустой кэш = tts_node ещё не прислал список. Честный nack.

        Это capability-honest поведение из task body: «если кэш пуст или
        протух — честный tts_unreachable, не молчаливый 'ок'».
        """
        result = pick_voice([], voice_id="alena")
        assert result == VoiceChoice(
            ok=False,
            reason=VOICE_UNREACHABLE_REASON,
            available=None,
        )

    def test_voice_not_in_cache_returns_voice_unavailable_with_available(self):
        """Голоса нет в кэше → voice_unavailable + список доступных id.

        Контракт ws_server_voice.py теста (line ~664):
        ``sorted(available) == ["alena", "anton"]`` — то есть список
        id в виде list[str], не dict-структуры (клиенту нужно для UI).
        """
        cache = [
            {"voice_id": "alena"},
            {"voice_id": "anton"},
        ]
        result = pick_voice(cache, voice_id="bogus")
        assert result.ok is False
        assert result.reason == VOICE_UNAVAILABLE_REASON
        assert sorted(result.available or []) == ["alena", "anton"]

    def test_voice_id_match_against_mixed_cache_ignores_extra_fields(self):
        """Голоса в кэше идут с полями display_name/language/gender/presets —
        мы должны матчить только по voice_id, игнорируя остальное.
        """
        cache = [
            {
                "voice_id": "alena",
                "display_name": "Алёна",
                "language": "ru-RU",
                "gender": "female",
                "presets": ["standard", "friendly"],
                "provider": "yandex",
            },
        ]
        result = pick_voice(cache, voice_id="alena")
        assert result.ok is True

    def test_voice_id_match_is_strict_string(self):
        """Никаких fuzzy/contains — точное равенство строк."""
        cache = [{"voice_id": "alena"}]
        # 'alen' — НЕ 'alena', не должно проходить.
        result = pick_voice(cache, voice_id="alen")
        assert result.ok is False
        assert result.reason == VOICE_UNAVAILABLE_REASON


# --- Capability-honest: пустой кэш ≠ ОК -------------------------------------


class TestCapabilityHonestEmptyCache:
    """Главный регресс #2138: пустой кэш НЕ молча «ок».

    На роботе кэш приходит (latched-топик от tts_node), но в текущем
    коде валидация идёт через ``voices_for(provider)`` из
    ``tts_voice_registry`` — который на образе ``rob-box-quest`` отсутствует
    (fallback ``[]``). В итоге set_voice ВСЕГДА возвращал tts_unreachable
    при живом провайдере. Этот набор тестов фиксирует правильное
    поведение: cache empty → nack, cache has voices → use them.
    """

    def test_cache_populated_after_latched_publish_accepts_valid_voice(self):
        """Имитация «tts_node прислал /voice/tts/voices» → cache has voices.

        Имитация post-fix: pick_voice работает ТОЛЬКО по cache. Если
        tts_node прислал реальный список — голос из него должен
        проходить валидацию, а НЕ блокироваться фоллбэком «не в
        реестре» (как было до фикса).
        """
        cache = [
            {"voice_id": "alena"},
            {"voice_id": "anton"},
        ]
        # 'alena' есть в кэше → ок, даже если бы «реестр» его не знал.
        result = pick_voice(cache, voice_id="alena")
        assert result.ok is True

    def test_cache_with_unknown_voice_returns_unavailable_not_unreachable(self):
        """Если голоса нет в КЭШЕ, но сам кэш непустой — это voice_unavailable,
        не tts_unreachable. Иначе UI врёт: «TTS недостижим» хотя TTS живой.
        """
        cache = [{"voice_id": "anton"}]  # только Антон
        result = pick_voice(cache, voice_id="alena")
        assert result.ok is False
        assert result.reason == VOICE_UNAVAILABLE_REASON
        # available заполнен — UI-подсказка.
        assert result.available == ["anton"]

    def test_cache_none_treated_as_empty(self):
        """Cache может быть None (на свежем старте до первого snapshot)."""
        result = pick_voice(None, voice_id="alena")  # type: ignore[arg-type]
        assert result.ok is False
        assert result.reason == VOICE_UNREACHABLE_REASON


# --- Граничные случаи -------------------------------------------------------


class TestPickVoiceEdgeCases:
    def test_cache_with_empty_voice_id_entry_is_ignored(self):
        """Голос без voice_id в кэше — мусор, не должен мешать валидации."""
        cache = [
            {"voice_id": ""},
            {"display_name": "no-id"},  # нет voice_id
            {"voice_id": "alena"},
        ]
        # 'alena' всё равно находится.
        result = pick_voice(cache, voice_id="alena")
        assert result.ok is True

    def test_available_dedupes_repeating_voice_ids(self):
        """Если в кэше voice_id задвоился — available не должен дублировать."""
        cache = [
            {"voice_id": "alena"},
            {"voice_id": "alena"},
            {"voice_id": "anton"},
        ]
        result = pick_voice(cache, voice_id="bogus")
        assert result.reason == VOICE_UNAVAILABLE_REASON
        # Дубликат 'alena' НЕ должен попасть в available.
        assert sorted(result.available or []) == ["alena", "anton"]

    def test_voice_picker_returns_namedtuple_instance(self):
        """VoiceChoice — NamedTuple для удобства сравнения и печати."""
        result = pick_voice([], voice_id="x")
        assert isinstance(result, VoiceChoice)
        # NamedTuple даёт доступ через поля.
        assert hasattr(result, "ok")
        assert hasattr(result, "reason")
        assert hasattr(result, "available")


# --- Регресс #2138: «cache populated but voice rejected» --------------------


class TestRegression2138:
    """Регресс из task body t_0980642f (issue #2138.A).

    До фикса ``set_voice`` ходил через ``_voices_for(provider)`` из
    реестра. В образе ``rob-box-quest`` реестра нет → fallback ``[]``
    → ВСЕГДА ``tts_unreachable``, при живом TTS.

    Эти тесты — после выделения ``pick_voice`` — фиксируют, что
    валидация работает по КЭШУ (реальному ответу провайдера), а не по
    компайл-тайм реестру. Это даёт следующему агенту простой способ
    проверить: «fix сломался?» — запустил тест, увидел PASS/FAIL.
    """

    def test_post_fix_scenario_voice_accepted_when_cache_says_so(self):
        """Главный сценарий #2138: cache populated, voice_id in cache → OK."""
        cache = [
            {"voice_id": "male-qn-qingse"},  # MiniMax legacy
            {"voice_id": "Russian_ReliableMan"},
        ]
        # 'Russian_ReliableMan' есть в кэше → голос подтверждён.
        result = pick_voice(cache, voice_id="Russian_ReliableMan")
        assert result.ok is True, (
            "Главный сценарий #2138: при наличии голоса в КЭШЕ "
            "валидация должна пройти. Если это не так — фикс "
            "вернул валидацию через tts_voice_registry и сломал "
            "выбор голоса на роботе."
        )

    def test_post_fix_scenario_cache_empty_returns_unreachable(self):
        """Если кэш пуст (tts_node ещё не прислал, или упал) — tts_unreachable.

        Не «голос найден в реестре и валиден» — это capability-honest:
        если провайдер реально ничего не отдал, мы не делаем вид, что
        всё ОК.
        """
        # Кэш пустой (latched-publish от tts_node ещё не пришёл).
        result = pick_voice([], voice_id="alena")
        assert result.ok is False
        assert result.reason == VOICE_UNREACHABLE_REASON
        assert result.available is None

    def test_post_fix_scenario_available_is_list_of_strings_not_dicts(self):
        """available в возврате — list[str], не list[dict].

        Контракт фиксируется тестами test_quest_bridge.py:665 и
        test_ws_server_voice.py — клиенту нужен список id.
        """
        cache = [
            {"voice_id": "alena", "display_name": "Алёна"},
            {"voice_id": "anton", "display_name": "Антон"},
        ]
        result = pick_voice(cache, voice_id="bogus")
        assert result.reason == VOICE_UNAVAILABLE_REASON
        # Каждый элемент available — это строка, не dict.
        for v in result.available or []:
            assert isinstance(v, str), (
                f"available должен быть list[str], получили {type(v).__name__}: {v!r}"
            )


# --- Sanity: pytest parametrize ---------------------------------------------


@pytest.mark.parametrize(
    "voice_id,expected_ok,expected_reason",
    [
        ("alena", True, None),
        ("anton", True, None),
        ("bogus", False, VOICE_UNAVAILABLE_REASON),
    ],
)
def test_pick_voice_parametrized(voice_id, expected_ok, expected_reason):
    cache = [{"voice_id": "alena"}, {"voice_id": "anton"}]
    result = pick_voice(cache, voice_id=voice_id)
    assert result.ok is expected_ok
    assert result.reason == expected_reason


# --- Годен ли кэш списка голосов (issue #5831) -----------------------------------------------------------------
#
# 15.12.2026: консоль площадки запущена в 01:50Z, в 03:22Z меню выбора голоса на мостике пустое — «провайдер не
# отдаёт список голосов». Список робот издаёт защёлкнутой темой вслед за каждым provider_state (старт tts_node,
# смена провайдера или голоса, удачная реплика) и по расписанию не повторяет, а узел консоли считал его годным
# 300 с после получения: робот пять минут молчит — и меню пустое. Список стареет не от времени, а от пропажи
# источника.

RECEIVED_AT = 1000.0
TTL_S = 300.0


def _verdict(**overrides) -> VoicesVerdict:
    arguments = {"received_at": RECEIVED_AT, "source_seen_at": 0.0, "source_alive": True, "now": RECEIVED_AT + 1.0, "ttl_s": TTL_S}
    arguments.update(overrides)
    return voices_cache_verdict(**arguments)


class TestVoicesCacheVerdict:
    def test_list_received_long_ago_is_in_force_while_its_publisher_is_visible(self):
        """Тот самый случай: список получен полтора часа назад, tts_node жив — список в силе."""
        verdict = _verdict(now=RECEIVED_AT + 92 * 60.0, source_alive=True)

        assert verdict.usable is True
        assert verdict.reason is None
        # Запоминаем, что издатель был виден сейчас: с этого момента пойдёт срок, если он пропадёт.
        assert verdict.source_seen_at == RECEIVED_AT + 92 * 60.0

    def test_no_list_ever_received_is_unreachable_even_with_a_visible_publisher(self):
        """Издатель виден, а список не приходил (или сброшен сменой провайдера) — отдавать нечего."""
        verdict = _verdict(received_at=0.0, source_alive=True)

        assert verdict == VoicesVerdict(False, VOICE_UNREACHABLE_REASON, 0.0)

    def test_publisher_gone_keeps_the_list_for_the_ttl_counted_from_when_it_was_last_seen(self):
        last_seen = RECEIVED_AT + 3600.0
        inside = _verdict(source_alive=False, source_seen_at=last_seen, now=last_seen + TTL_S)
        outside = _verdict(source_alive=False, source_seen_at=last_seen, now=last_seen + TTL_S + 0.1)

        assert (inside.usable, inside.reason) == (True, None)
        assert (outside.usable, outside.reason) == (False, VOICE_UNREACHABLE_REASON)
        # Пока издателя не видно, отметка «видели» не двигается.
        assert inside.source_seen_at == last_seen
        assert outside.source_seen_at == last_seen

    def test_publisher_never_seen_counts_the_ttl_from_the_receipt(self):
        """Спросить про издателя нечем (старый мост, тест): срок идёт с получения списка — как было раньше."""
        assert _verdict(source_alive=None, now=RECEIVED_AT + TTL_S).usable is True
        assert _verdict(source_alive=None, now=RECEIVED_AT + TTL_S + 0.1).usable is False
        assert _verdict(source_alive=False, now=RECEIVED_AT + TTL_S + 0.1).usable is False

    def test_zero_ttl_means_the_list_never_expires(self):
        """Параметр обещал «0 — не протухает», а код при 0 считал кэш протухшим всегда."""
        for alive in (None, False):
            verdict = _verdict(source_alive=alive, ttl_s=0.0, now=RECEIVED_AT + 10 * 86400.0)
            assert verdict.usable is True, alive
            assert verdict.reason is None, alive

    def test_a_list_received_after_the_publisher_was_last_seen_restarts_the_ttl(self):
        """Издатель пропадал и прислал список заново — срок считается от свежего списка."""
        verdict = _verdict(source_alive=None, source_seen_at=RECEIVED_AT - 5000.0, now=RECEIVED_AT + TTL_S)

        assert verdict.usable is True


class TestProbeSourceAlive:
    def test_bool_answer_is_knowledge(self):
        assert probe_source_alive(lambda: True) is True
        assert probe_source_alive(lambda: False) is False

    def test_anything_else_is_unknown_not_absent(self):
        def broken() -> bool:
            raise RuntimeError("узел закрывается")

        assert probe_source_alive(None) is None
        assert probe_source_alive("не функция") is None
        assert probe_source_alive(lambda: 1) is None
        assert probe_source_alive(lambda: None) is None
        assert probe_source_alive(broken) is None


class TestVoicesSnapshot:
    VOICES = [{"voice_id": "alena"}, {"voice_id": "anton"}]

    def test_list_in_force_goes_out_as_it_is_without_an_error(self):
        snapshot = voices_snapshot(self.VOICES, VoicesVerdict(True, None, 5.0), "yandex", "alena")

        assert snapshot == {"voices": self.VOICES, "active_provider": "yandex", "active_voice": "alena"}
        assert snapshot["voices"] is not self.VOICES, "наружу уходит копия, кэш моста не отдаём"

    def test_list_not_in_force_is_empty_and_says_why(self):
        snapshot = voices_snapshot(self.VOICES, VoicesVerdict(False, VOICE_UNREACHABLE_REASON, 5.0), "yandex", "alena")

        assert snapshot == {
            "voices": [],
            "active_provider": "yandex",
            "active_voice": "alena",
            "error": "tts_unreachable",
        }

    def test_providers_own_empty_list_has_no_error(self):
        """Провайдер сам отдал пустой список — это его ответ, а не «робот не прислал»."""
        snapshot = voices_snapshot([], VoicesVerdict(True, None, 5.0), "silero", "")

        assert snapshot == {"voices": [], "active_provider": "silero", "active_voice": ""}


class TestBridgeAndNodeUseTheRule:
    """Мост и узел зовут это правило. Разбираем исходник: сам ``quest_node`` без ROS не импортируется."""

    @staticmethod
    def _class(name: str):
        import ast
        from pathlib import Path

        import rob_box_quest

        source = (Path(rob_box_quest.__file__).parent / "quest_node.py").read_text(encoding="utf-8")
        return ast, next(node for node in ast.parse(source).body if isinstance(node, ast.ClassDef) and node.name == name)

    def test_bridge_snapshot_is_the_verdict_over_its_cache_and_the_publisher_probe(self):
        ast, bridge = self._class("QuestBridge")
        method = next(node for node in bridge.body if isinstance(node, ast.FunctionDef) and node.name == "list_voices_snapshot")
        calls = {ast.unparse(node.func): node for node in ast.walk(method) if isinstance(node, ast.Call)}

        keywords = {keyword.arg: ast.unparse(keyword.value) for keyword in calls["voices_cache_verdict"].keywords}
        assert keywords == {
            "received_at": "cache_ts",
            "source_seen_at": "self._voices_source_seen_ts",
            "source_alive": "probe_source_alive(self._voices_source_alive)",
            "now": "time.monotonic()",
            "ttl_s": "self._voices_cache_ttl_sec",
        }
        returned = next(node for node in ast.walk(method) if isinstance(node, ast.Return))
        # Голос ТАРС (#5827) — пятым: None, пока робот голоса агентов не различает.
        assert (
            ast.unparse(returned.value)
            == "voices_snapshot(cache, verdict, self._active_provider, self._active_voice, self._operator_voice)"
        )
        # Отметка «издателя видели» переживает вызов: без неё срок считался бы от получения списка.
        assignments = [ast.unparse(node) for node in ast.walk(method) if isinstance(node, ast.Assign)]
        assert "self._voices_source_seen_ts = verdict.source_seen_at" in assignments
        # Старого правила «старше срока — пусто» в методе нет.
        assert not any(isinstance(node, ast.If) for node in ast.walk(method))

    def test_node_gives_the_bridge_a_probe_of_the_voices_topic_publisher(self):
        ast, node_class = self._class("QuestNode")
        init = next(node for node in node_class.body if isinstance(node, ast.FunctionDef) and node.name == "__init__")
        bridge_call = next(
            node for node in ast.walk(init) if isinstance(node, ast.Call) and ast.unparse(node.func) == "QuestBridge"
        )
        probe = next(keyword.value for keyword in bridge_call.keywords if keyword.arg == "voices_source_alive")

        # Функция без аргументов; сравниваем тело, а не текст всей лямбды: ``ast.unparse`` пишет её по-разному
        # в Python 3.10 (``lambda : …``, сборка с ROS) и 3.11 (``lambda: …``).
        assert isinstance(probe, ast.Lambda)
        assert ast.unparse(probe.args) == ""
        assert ast.unparse(probe.body) == "self.count_publishers(VOICES_TOPIC) > 0"
        subscriptions = [
            ast.unparse(node.args[1])
            for node in ast.walk(init)
            if isinstance(node, ast.Call) and ast.unparse(node.func) == "self.create_subscription" and len(node.args) > 1
        ]
        assert "VOICES_TOPIC" in subscriptions, "узел подписан на ту же тему, издателя которой проверяет"

    def test_voices_topic_is_the_latched_topic_of_tts_node(self):
        """Имя темы — строкой на уровне модуля: так его видят сторож швов и сверка белого списка шлюза."""
        import ast
        from pathlib import Path

        import rob_box_quest

        source = (Path(rob_box_quest.__file__).parent / "quest_node.py").read_text(encoding="utf-8")
        values = [
            node.value.value
            for node in ast.parse(source).body
            if isinstance(node, ast.AnnAssign) and getattr(node.target, "id", "") == "VOICES_TOPIC"
        ]
        assert values == ["/voice/tts/voices"]
