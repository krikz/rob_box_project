"""Фразы о картах, когда у каждой карты свой файл базы (rob_box_project#4346).

До этого база rtabmap у робота была одна (#4392), и отказ ``load_map`` по чужому имени звучал «не храню: база карт у
меня одна». Теперь тулы робота переключают файл карты, и эта фраза стала неправдой: другие карты робот хранит и
загружает. Причины отказа и поля данных кладёт тул робота (``rob_box_mcp_tools.tools.mapping``); здесь - что по ним
скажет код. Цепочка та же, что у исполнителя: исход тула → ``owner_event`` → ``phrase_from_result``.
"""

from types import SimpleNamespace

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.execute import ActionRequest, owner_event
from rob_box_dialog.respond import ActionResult, phrase_from_result


def _spoken(tool, arguments, data, failed=True):
    request = ActionRequest("t4346/1", 0, "personality", tool, arguments, kn.TOOL_CLASSES[tool], 120.0)
    event = owner_event(request, SimpleNamespace(data=data, is_error=failed, content="", message=None))
    result = ActionResult(request.turn_id, 0, "personality", tool, request.cls, event.status, event.reason, event.data)
    return phrase_from_result(result).text


def test_map_without_a_file_is_gone_and_the_loaded_one_is_named():
    """У карты нет своего файла: её геометрию заменила другая карта. Робот называет ту, что загружена."""
    data = {"reason": kn.MAP_NOT_STORED_REASON, "map_name": "двор", "active_map": "офис"}
    assert _spoken("load_map", {"map_name": "двор"}, data) == (
        "Карты «двор» у меня не осталось: поверх неё записана другая. Сейчас загружена «офис», ничего не менял."
    )


def test_map_without_a_file_when_the_loaded_map_has_no_name():
    data = {"reason": kn.MAP_NOT_STORED_REASON, "map_name": "двор", "active_map": None}
    assert _spoken("load_map", {"map_name": "двор"}, data) == (
        "Карты «двор» у меня не осталось: поверх неё записана другая. Ничего не загружал."
    )


def test_empty_map_is_not_loaded_and_the_previous_one_is_named():
    """Файл карты пуст: её не успели записать или файла уже нет. Тул вернул прежнюю карту - о ней и речь."""
    data = {"reason": kn.MAP_EMPTY_REASON, "map_name": "офис", "active_map": "мастерская"}
    assert _spoken("load_map", {"map_name": "офис"}, data) == (
        "Карта «офис» пустая, загружать нечего. Вернул карту «мастерская»."
    )


def test_empty_map_when_the_previous_map_has_no_name():
    data = {"reason": kn.MAP_EMPTY_REASON, "map_name": "офис"}
    assert _spoken("load_map", {"map_name": "офис"}, data) == (
        "Карта «офис» пустая, загружать нечего. Вернул прежнюю карту."
    )


def test_empty_map_reason_is_the_string_the_robot_tool_sends():
    """Тул робота шлёт причину строкой: ядро в образе ставится своим пином, отдельно от пакета тулов."""
    assert kn.MAP_EMPTY_REASON == "map_empty"
    keys = set(kn.MAP_FAILED.all_keys())
    assert {"mapping.failed.map_empty", "mapping.failed.map_empty_unnamed"} <= keys
    assert all(key in phrases.catalog() for key in keys)


def test_loaded_map_cannot_be_deleted_and_the_way_out_is_named():
    data = {"reason": kn.MAP_DELETE_ACTIVE_REASON, "map_name": "офис"}
    assert _spoken("delete_map", {"map_name": "офис"}, data) == (
        "Карту «офис» удалить не могу: она сейчас загружена. Сначала загрузи или запиши другую."
    )


def test_reason_the_core_does_not_know_gets_the_general_map_failure():
    """Отказ, для которого у ядра нет своей фразы (у тула - реестр карт не прочитался), - общая фраза о карте, а не
    «Не могу поехать.» класса движения."""
    assert _spoken("start_mapping", {"map_name": "офис"}, {"reason": "registry_error"}) == "С картой не получилось."
    assert _spoken("load_map", {}, {"reason": "registry_error"}) == "С картой не получилось."


def test_loading_another_map_by_name_says_it_is_loaded():
    assert _spoken("load_map", {"map_name": "Офис"}, {"map_name": "офис"}, failed=False) == "Загрузил карту «офис»."


@pytest.mark.parametrize("claim", ["база карт у меня одна", "в базе одна", "перезаписать новой картой"])
def test_no_map_phrase_claims_a_single_map_base(claim):
    """Робот хранит несколько карт: фраз «база одна» и «можно только перезаписать» в каталоге не осталось."""
    said = [
        variant for key, variants in phrases.catalog().items() if key.startswith("mapping.") for variant in variants
    ]
    assert said and not [text for text in said if claim in text]
