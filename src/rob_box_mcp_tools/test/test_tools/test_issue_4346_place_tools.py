"""#4346, шаг 2: ``start_mapping`` и ``load_map`` переключают файл базы rtabmap, наследие не стирается.

До этого шага все карты писались в один ``/maps/rtabmap.db``: новая карта стирала прежнюю, ``load_map`` по чужому
имени мог только отказать. Теперь у карты свой файл (``map_places``), путь лежит в её строке ``maps``.

Что узел rtabmap делает на самом деле, измерено 08.12.2026 на образе робота (RTAB-Map 0.25.2) и здесь подставлено
фейком сервисов: ответ ``load_database`` пуст и при отказе; несуществующий файл при ``clear=false`` молча создаётся
пустым; ``get_map_data`` у пустой базы отдаёт граф без узлов, у боевой карты - 773 узла.

Цепочка фразы - как в #4363: тул → ``MCPToolResult`` → ``ToolResult`` → ``owner_event`` → ``phrase_from_result``.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools.map_places import LEGACY_DB_PATH, place_db_path, unnamed_db_path
from rob_box_mcp_tools.mapping_state import MappingState
from rob_box_mcp_tools.waypoint_store import WaypointStore

from . import test_mapping as tm
from .test_issue_4363_mapping_phrases import _spoken

OFFICE_DB = "/maps/place-ofis.db"
WORKSHOP_DB = "/maps/place-masterskaja.db"


class _Rig:
    """``start_mapping`` и ``load_map`` на одном фейковом узле rtabmap и одном реестре карт."""

    def __init__(self, monkeypatch, store, graph=3):
        tm._install_fake_service_modules(monkeypatch)
        self.module = tm._load_mapping_module(monkeypatch)
        # молчащий вызов (``tm.NO_REPLY``) кончается сроком сразу, а не через секунды ожидания
        monkeypatch.setattr(
            self.module, "wait_future", lambda future, timeout_sec: not isinstance(future, tm._NeverDoneFuture)
        )
        self.node = tm._FakeNode()
        self.store = store
        self.state = MappingState(active_map=getattr(store, "get_active_map", None))
        self.start = self.module.StartMappingTool(self.node, waypoint_store=store, mapping_state=self.state)
        self.load = self.module.LoadMapTool(self.node, waypoint_store=store, mapping_state=self.state)
        self.load.get_map_client.result_value = tm._graph(graph)

    def calls(self):
        """Вызовы узла по порядку: загрузка базы - ``(путь, clear)``, остальное - имя сервиса."""
        return [
            (request.database_path, request.clear) if name == "load_database" else name
            for name, request in self.node.calls
        ]

    def forget_calls(self):
        del self.node.calls[:]


def _legacy_store():
    """Реестр робота до баз мест: «двор» стёрт, «мастерская» активна и лежит в наследии, путей нет ни у кого."""
    store = WaypointStore(db_path=":memory:")
    store.create_map("двор")
    store.create_map("мастерская")
    return store


def _paths(store):
    return {row["name"]: row["db_path"] for row in store.list_maps()}


def _erased(rig):
    """Какие файлы узел открывал со стиранием."""
    return [call[0] for call in rig.calls() if isinstance(call, tuple) and call[1]]


# ---------------------------------------------------------------- start_mapping: новая карта


@pytest.mark.unit
def test_new_named_map_gets_its_own_file_and_legacy_is_kept(monkeypatch):
    rig = _Rig(monkeypatch, _legacy_store())
    res = rig.start.execute(map_name="офис")

    assert res.success is True
    assert rig.calls() == [(OFFICE_DB, False), "backup", "set_mode_mapping", (OFFICE_DB, True)]
    assert LEGACY_DB_PATH not in [call[0] for call in rig.calls() if isinstance(call, tuple)]
    assert res.data == {
        "map_id": rig.store.get_active_map_id(), "new_location": True, "map_name": "офис", "db_path": OFFICE_DB,
    }
    # карта, что была в узле, лежит в наследии: ей записан его путь, и по имени её можно загрузить снова
    assert _paths(rig.store) == {"офис": OFFICE_DB, "мастерская": LEGACY_DB_PATH, "двор": None}
    assert rig.store.get_active_map()["name"] == "офис"
    assert rig.state.is_mapping()
    assert _spoken("start_mapping", {"map_name": "офис"}, res) == (
        "Начал новую карту «офис». Води меня по комнатам и называй их: «это кухня». Объедем — скажи «заверши картографирование».")


@pytest.mark.unit
def test_copy_is_taken_from_the_file_about_to_be_erased(monkeypatch):
    """Копию узел снимает с загруженной базы. Стирается файл новой карты - его и надо загрузить до копии."""
    rig = _Rig(monkeypatch, _legacy_store())
    rig.start.execute(map_name="офис")
    calls = rig.calls()
    assert calls.index((OFFICE_DB, False)) < calls.index("backup") < calls.index((OFFICE_DB, True))


@pytest.mark.unit
def test_previous_base_is_left_before_mapping_mode_is_switched_on(monkeypatch):
    """В режиме mapping узел мог бы дописать в прежнюю карту скан с места, где стоит робот, - а новую карту начинают
    там, где прежняя не подходит. Поэтому сначала узел уходит на файл новой карты, и только потом включается
    mapping. Стирание - после mapping: ``clear=true`` в режиме локализации ронял узел."""
    rig = _Rig(monkeypatch, _legacy_store())
    rig.start.execute(map_name="офис")
    calls = rig.calls()
    assert calls.index((OFFICE_DB, False)) < calls.index("set_mode_mapping") < calls.index((OFFICE_DB, True))


@pytest.mark.unit
def test_unnamed_new_map_gets_its_own_file(monkeypatch):
    rig = _Rig(monkeypatch, _legacy_store())
    monkeypatch.setattr(rig.module.time, "time", lambda: 1796742934.5)
    res = rig.start.execute(new_location=True)

    assert res.success is True
    assert _erased(rig) == ["/maps/unnamed-1796742934.db"]
    active = rig.store.get_active_map()
    assert active["name"] is None and active["db_path"] == unnamed_db_path(1796742934)
    assert _paths(rig.store)["мастерская"] == LEGACY_DB_PATH
    assert _spoken("start_mapping", {}, res) == (
        "Начал новую карту. Води меня по комнатам и называй их: «это кухня». Объедем — скажи «заверши картографирование».")


@pytest.mark.unit
def test_name_without_a_slug_is_kept_but_the_file_is_unnamed(monkeypatch):
    rig = _Rig(monkeypatch, _legacy_store())
    monkeypatch.setattr(rig.module.time, "time", lambda: 7.0)
    res = rig.start.execute(map_name="???")

    assert res.success is True
    assert _erased(rig) == ["/maps/unnamed-7.db"]
    active = rig.store.get_active_map()
    assert active["name"] == "???" and active["db_path"] == "/maps/unnamed-7.db"


@pytest.mark.unit
def test_new_map_with_the_name_of_a_stored_one_is_written_over_its_file(monkeypatch):
    """«Офис» начинали без имени и назвали при завершении: его файл - ``unnamed-5.db``. Новая карта «Офис»
    записывается в него же, второго файла под то же имя не появляется."""
    store = WaypointStore(db_path=":memory:")
    store.create_map("офис", db_path=unnamed_db_path(5))
    store.create_map("цех", db_path=place_db_path("цех"))
    rig = _Rig(monkeypatch, store)

    res = rig.start.execute(map_name="Офис ")

    assert res.success is True
    assert rig.calls() == [("/maps/unnamed-5.db", False), "backup", "set_mode_mapping", ("/maps/unnamed-5.db", True)]
    assert _paths(store) == {"Офис": "/maps/unnamed-5.db", "цех": "/maps/place-ceh.db", "офис": None}


@pytest.mark.unit
def test_new_map_named_like_the_legacy_one_never_erases_legacy(monkeypatch):
    rig = _Rig(monkeypatch, _legacy_store())
    assert rig.start.execute(map_name="офис").success is True
    rig.forget_calls()

    res = rig.start.execute(map_name="мастерская")

    assert res.success is True
    assert _erased(rig) == [WORKSHOP_DB]
    rows = rig.store.list_maps()
    assert [(row["name"], row["db_path"], row["is_active"]) for row in rows] == [
        ("мастерская", WORKSHOP_DB, True),
        ("офис", OFFICE_DB, False),
        ("мастерская", LEGACY_DB_PATH, False),
        ("двор", None, False),
    ]


@pytest.mark.unit
def test_remapping_the_legacy_map_itself_leaves_legacy_on_disk(monkeypatch):
    """«Построй карту мастерская», пока мастерская и загружена из наследия: новая пишется в свой файл."""
    rig = _Rig(monkeypatch, _legacy_store())
    res = rig.start.execute(map_name="мастерская")

    assert res.success is True
    assert rig.calls() == [(WORKSHOP_DB, False), "backup", "set_mode_mapping", (WORKSHOP_DB, True)]
    rows = [(row["name"], row["db_path"], row["is_active"]) for row in rig.store.list_maps()]
    assert rows[:2] == [("мастерская", WORKSHOP_DB, True), ("мастерская", LEGACY_DB_PATH, False)]


@pytest.mark.unit
def test_legacy_is_recorded_for_one_map_only(monkeypatch):
    """Наследие уже записано «мастерской»; активная строка без пути (точку сохранили без карты) его не отбирает."""
    store = _legacy_store()
    store.set_map_db_path(store.get_active_map_id(), LEGACY_DB_PATH)
    store.create_map("default")
    rig = _Rig(monkeypatch, store)

    assert rig.start.execute(map_name="офис").success is True
    assert _paths(store) == {"офис": OFFICE_DB, "default": None, "мастерская": LEGACY_DB_PATH, "двор": None}


# ---------------------------------------------------------------- start_mapping: неудачи


@pytest.mark.unit
def test_without_a_confirmed_copy_nothing_is_erased(monkeypatch):
    rig = _Rig(monkeypatch, _legacy_store())
    rig.start.backup_client.result_value = tm.NO_REPLY

    res = rig.start.execute(map_name="офис")

    assert res.success is False and res.data == {"outcome": "timeout", "reason": "timeout"}
    assert _erased(rig) == []
    # узел возвращён на прежнюю базу и в локализацию, реестр и FSM о новой карте не знают
    assert rig.calls() == [(OFFICE_DB, False), "backup", (LEGACY_DB_PATH, False), "set_mode_localization"]
    assert _paths(rig.store) == {"мастерская": None, "двор": None}
    assert rig.store.get_active_map()["name"] == "мастерская"
    assert not rig.state.is_mapping()
    assert _spoken("start_mapping", {"map_name": "офис"}, res) == (
        "С картой не получилось: сервис карт не ответил вовремя.")


@pytest.mark.unit
def test_unclear_erasing_load_returns_the_previous_base(monkeypatch):
    """Срок вышел, а узел мог успеть переключиться: после неясного исхода прежняя база загружается снова."""
    rig = _Rig(monkeypatch, _legacy_store())
    rig.start.load_database_client.result_queue = [object(), tm.NO_REPLY]

    res = rig.start.execute(map_name="офис")

    assert res.success is False and res.data["reason"] == "timeout"
    assert rig.calls() == [
        (OFFICE_DB, False), "backup", "set_mode_mapping", (OFFICE_DB, True), (LEGACY_DB_PATH, False),
        "set_mode_localization",
    ]
    assert rig.store.get_active_map()["name"] == "мастерская" and not rig.state.is_mapping()


@pytest.mark.unit
def test_unclear_first_load_returns_the_previous_base(monkeypatch):
    rig = _Rig(monkeypatch, _legacy_store())
    rig.start.load_database_client.result_queue = [tm.NO_REPLY]

    res = rig.start.execute(map_name="офис")

    assert res.success is False and res.data["reason"] == "timeout"
    assert rig.calls() == [(OFFICE_DB, False), (LEGACY_DB_PATH, False), "set_mode_localization"]
    assert _erased(rig) == [] and not rig.state.is_mapping()


@pytest.mark.unit
def test_mapping_mode_that_did_not_switch_on_returns_the_previous_base(monkeypatch):
    """База новой карты уже в узле, а режим не включился: карту не начинаем и узел возвращаем как был."""
    rig = _Rig(monkeypatch, _legacy_store())
    rig.start.set_mode_mapping_client.result_value = tm.NO_REPLY

    res = rig.start.execute(map_name="офис")

    assert res.success is False and res.data["reason"] == "timeout"
    assert rig.calls() == [
        (OFFICE_DB, False), "backup", "set_mode_mapping", (LEGACY_DB_PATH, False), "set_mode_localization",
    ]
    assert _erased(rig) == []
    assert rig.store.get_active_map()["name"] == "мастерская" and not rig.state.is_mapping()


@pytest.mark.unit
def test_rollback_returns_the_file_of_the_loaded_place_not_legacy(monkeypatch):
    store = WaypointStore(db_path=":memory:")
    store.create_map("цех", db_path=place_db_path("цех"))
    rig = _Rig(monkeypatch, store)
    rig.start.load_database_client.result_queue = [object(), None]

    res = rig.start.execute(map_name="офис")

    assert res.success is False and res.data["reason"] == "no_response"
    assert rig.calls()[-2:] == [("/maps/place-ceh.db", False), "set_mode_localization"]


@pytest.mark.unit
def test_load_service_missing_at_start_touches_nothing(monkeypatch):
    """Сервиса загрузки нет - узел ничего не делал: ни базу, ни режим возвращать не надо."""
    rig = _Rig(monkeypatch, _legacy_store())
    rig.start.load_database_client.ready = False

    res = rig.start.execute(map_name="офис")

    assert res.success is False and res.data == {"outcome": "unavailable", "reason": "unavailable"}
    assert rig.calls() == []
    assert rig.store.get_active_map()["name"] == "мастерская" and not rig.state.is_mapping()


@pytest.mark.unit
def test_unreadable_registry_refuses_before_touching_the_node(monkeypatch):
    """Без реестра неизвестно, какая база в узле и куда возвращаться после неудачи."""
    rig = _Rig(monkeypatch, tm._RaisingStore())
    res = rig.start.execute(map_name="офис")

    assert res.success is False and res.data["reason"] == rig.module.MAP_REGISTRY_REASON
    assert "база повреждена" in res.error
    assert rig.calls() == []
    assert _spoken("start_mapping", {"map_name": "офис"}, res) == "С картой не получилось."


@pytest.mark.unit
def test_registry_write_failure_rolls_the_node_back(monkeypatch):
    """Карта без строки в реестре: по имени её не загрузить, а активная строка указывала бы на другую базу."""

    class _ReadOnlyStore(WaypointStore):
        def create_map(self, name=None, db_path=None):
            raise RuntimeError("диск только для чтения")

    store = _ReadOnlyStore(db_path=":memory:")
    WaypointStore.create_map(store, "мастерская")
    rig = _Rig(monkeypatch, store)

    res = rig.start.execute(map_name="офис")

    assert res.success is False and res.data["reason"] == rig.module.MAP_REGISTRY_REASON
    assert rig.calls()[-2:] == [(LEGACY_DB_PATH, False), "set_mode_localization"]
    assert store.get_active_map()["name"] == "мастерская" and not rig.state.is_mapping()


# ---------------------------------------------------------------- start_mapping: продолжение


@pytest.mark.unit
def test_continuation_reopens_the_file_of_the_loaded_map(monkeypatch):
    store = WaypointStore(db_path=":memory:")
    store.create_map("офис", db_path=OFFICE_DB)
    rig = _Rig(monkeypatch, store)

    res = rig.start.execute(map_name="мастерская", new_location=False)

    assert res.success is True
    assert rig.calls() == [(OFFICE_DB, False), "backup", "set_mode_mapping"]
    assert res.data == {"new_location": False, "map_name": "офис", "db_path": OFFICE_DB}
    assert len(store.list_maps()) == 1 and rig.state.is_mapping()


@pytest.mark.unit
def test_continuation_of_the_legacy_map_reopens_legacy_and_survives_a_failed_copy(monkeypatch):
    rig = _Rig(monkeypatch, _legacy_store())
    rig.start.backup_client.ready = False

    res = rig.start.execute(new_location=False)

    assert res.success is True and res.data["db_path"] == LEGACY_DB_PATH
    assert rig.calls() == [(LEGACY_DB_PATH, False), "set_mode_mapping"]
    assert _erased(rig) == []
    assert _paths(rig.store) == {"мастерская": None, "двор": None}


@pytest.mark.unit
def test_continuation_without_mapping_mode_returns_localization(monkeypatch):
    rig = _Rig(monkeypatch, _legacy_store())
    rig.start.set_mode_mapping_client.result_value = None

    res = rig.start.execute(new_location=False)

    assert res.success is False and res.data["reason"] == "no_response"
    assert rig.calls() == [(LEGACY_DB_PATH, False), "backup", "set_mode_mapping", "set_mode_localization"]
    assert not rig.state.is_mapping()


# ---------------------------------------------------------------- load_map


def _two_places(monkeypatch, graph=3):
    """«Мастерская» в наследии, «офис» записан в свой файл и загружен; журнал вызовов пуст."""
    rig = _Rig(monkeypatch, _legacy_store(), graph=graph)
    assert rig.start.execute(map_name="офис").success is True
    rig.state.set_localization()
    rig.forget_calls()
    return rig


@pytest.mark.unit
def test_load_map_switches_to_the_file_of_the_named_map_and_back(monkeypatch):
    rig = _two_places(monkeypatch)

    there = rig.load.execute(map_name="Мастерская")

    assert there.success is True
    assert rig.calls() == [(LEGACY_DB_PATH, False), "get_map_data", "set_mode_localization"]
    assert there.data == {"map_name": "мастерская", "db_path": LEGACY_DB_PATH}
    assert rig.store.get_active_map()["name"] == "мастерская"
    assert _spoken("load_map", {"map_name": "Мастерская"}, there) == "Загрузил карту «мастерская»."

    rig.forget_calls()
    back = rig.load.execute(map_name="офис")

    assert back.success is True
    assert rig.calls() == [(OFFICE_DB, False), "get_map_data", "set_mode_localization"]
    assert rig.store.get_active_map()["name"] == "офис"
    assert _paths(rig.store) == {"офис": OFFICE_DB, "мастерская": LEGACY_DB_PATH, "двор": None}


@pytest.mark.unit
def test_load_map_asks_for_the_whole_graph_without_optimizing_it(monkeypatch):
    """Только граф всей карты, без оптимизации: на боевой карте это 1,3 с против 5 с."""
    rig = _two_places(monkeypatch)
    rig.load.execute(map_name="мастерская")
    request = rig.load.get_map_client.requests[0]
    assert (request.global_map, request.optimized, request.graph_only) == (True, False, True)


@pytest.mark.unit
def test_empty_map_is_not_loaded_and_the_previous_one_is_returned(monkeypatch):
    """Узел молча создаёт пустую базу, если файла нет: пустой граф - карты нет, а не «загрузил»."""
    rig = _two_places(monkeypatch, graph=0)

    res = rig.load.execute(map_name="мастерская")

    assert res.success is False
    assert res.data == {"outcome": "map_empty", "reason": "map_empty", "map_name": "мастерская", "active_map": "офис"}
    assert rig.calls() == [(LEGACY_DB_PATH, False), "get_map_data", (OFFICE_DB, False)]
    assert rig.store.get_active_map()["name"] == "офис"
    assert _spoken("load_map", {"map_name": "мастерская"}, res) == (
        "Карта «мастерская» пустая, загружать нечего. Вернул карту «офис».")


@pytest.mark.unit
def test_empty_map_phrase_when_the_loaded_map_has_no_name(monkeypatch):
    store = WaypointStore(db_path=":memory:")
    store.create_map("офис", db_path=OFFICE_DB)
    store.create_map(None, db_path=unnamed_db_path(5))
    rig = _Rig(monkeypatch, store, graph=0)

    res = rig.load.execute(map_name="офис")

    assert rig.calls() == [(OFFICE_DB, False), "get_map_data", ("/maps/unnamed-5.db", False)]
    assert _spoken("load_map", {"map_name": "офис"}, res) == (
        "Карта «офис» пустая, загружать нечего. Вернул прежнюю карту.")


@pytest.mark.unit
@pytest.mark.parametrize(
    "reply, reason",
    [(tm.NO_REPLY, "timeout"), (None, "no_response"), (object(), "no_response")],
)
def test_map_that_cannot_be_checked_is_not_loaded(monkeypatch, reply, reason):
    """Срок, пустой ответ, ответ без графа: «не знаю» не выдаётся ни за «загрузил», ни за «пусто»."""
    rig = _two_places(monkeypatch)
    rig.load.get_map_client.result_value = reply

    res = rig.load.execute(map_name="мастерская")

    assert res.success is False and res.data == {"outcome": reason, "reason": reason}
    assert rig.calls() == [(LEGACY_DB_PATH, False), "get_map_data", (OFFICE_DB, False)]
    assert rig.store.get_active_map()["name"] == "офис"


@pytest.mark.unit
def test_map_check_service_missing_returns_the_previous_base(monkeypatch):
    rig = _two_places(monkeypatch)
    rig.load.get_map_client.ready = False

    res = rig.load.execute(map_name="мастерская")

    assert res.success is False and res.data["reason"] == "unavailable"
    assert rig.calls() == [(LEGACY_DB_PATH, False), (OFFICE_DB, False)]
    assert rig.store.get_active_map()["name"] == "офис"


@pytest.mark.unit
def test_unclear_load_returns_the_previous_base_and_keeps_the_active_row(monkeypatch):
    rig = _two_places(monkeypatch)
    rig.load.load_database_client.result_queue = [tm.NO_REPLY]

    res = rig.load.execute(map_name="мастерская")

    assert res.success is False and res.data["reason"] == "timeout"
    assert rig.calls() == [(LEGACY_DB_PATH, False), (OFFICE_DB, False)]
    assert rig.store.get_active_map()["name"] == "офис"
    assert not rig.state.is_mapping()


@pytest.mark.unit
def test_load_service_missing_changes_nothing(monkeypatch):
    rig = _two_places(monkeypatch)
    rig.load.load_database_client.ready = False

    res = rig.load.execute(map_name="мастерская")

    assert res.success is False and res.data["reason"] == "unavailable"
    assert rig.calls() == []
    assert rig.store.get_active_map()["name"] == "офис"


@pytest.mark.unit
@pytest.mark.parametrize("outcome", ["raises", "refuses"])
def test_active_row_that_cannot_be_written_returns_the_previous_base(monkeypatch, outcome):
    rig = _two_places(monkeypatch)

    def set_active_map(map_id):
        if outcome == "raises":
            raise RuntimeError("диск только для чтения")
        return False

    monkeypatch.setattr(rig.store, "set_active_map", set_active_map)

    res = rig.load.execute(map_name="мастерская")

    assert res.success is False and res.data["reason"] == "map_lookup_failed"
    assert rig.calls() == [(LEGACY_DB_PATH, False), "get_map_data", (OFFICE_DB, False)]
    assert rig.store.get_active_map()["name"] == "офис"


@pytest.mark.unit
def test_reload_without_a_name_reopens_the_file_of_the_loaded_map(monkeypatch):
    rig = _two_places(monkeypatch)

    res = rig.load.execute()

    assert res.success is True and res.data == {"map_name": "офис", "db_path": OFFICE_DB}
    assert rig.calls() == [(OFFICE_DB, False), "set_mode_localization"]
    assert _spoken("load_map", {}, res) == "Загрузил карту «офис»."


@pytest.mark.unit
def test_reload_with_an_unreadable_registry_loads_nothing(monkeypatch):
    """Раньше перезагружалась единственная база. Теперь без реестра неизвестно, какой файл загружен."""
    rig = _Rig(monkeypatch, tm._RaisingStore())

    res = rig.load.execute()

    assert res.success is False and res.data["reason"] == rig.module.MAP_REGISTRY_REASON
    assert rig.calls() == []
    assert _spoken("load_map", {}, res) == "С картой не получилось."


@pytest.mark.unit
def test_erased_map_is_refused_with_the_new_reason_phrase(monkeypatch):
    rig = _two_places(monkeypatch)

    res = rig.load.execute(map_name="двор")

    assert res.success is False and res.data["reason"] == kn.MAP_NOT_STORED_REASON
    assert rig.calls() == []
    assert _spoken("load_map", {"map_name": "двор"}, res) == (
        "Карты «двор» у меня не осталось: поверх неё записана другая. Сейчас загружена «офис», ничего не менял.")


@pytest.mark.unit
def test_reload_after_a_switch_reopens_the_file_of_the_new_active_map(monkeypatch):
    """Активная строка идёт за загруженной базой: перезагрузка без имени открывает файл карты, на которую
    переключились, а не тот, что был активным до этого."""
    rig = _two_places(monkeypatch)
    assert rig.load.execute(map_name="мастерская").success is True
    rig.forget_calls()

    assert rig.load.execute().success is True
    assert rig.calls() == [(LEGACY_DB_PATH, False), "set_mode_localization"]


# ---------------------------------------------------------------- чистые функции модуля


@pytest.mark.unit
def test_resolve_map_request_verdicts(monkeypatch):
    rig = _two_places(monkeypatch)
    module = rig.module
    active, maps = rig.store.get_active_map(), rig.store.list_maps()

    assert module.resolve_map_request("", active, maps) == module.MAP_IN_DB
    assert module.resolve_map_request(" ОФИС", active, maps) == module.MAP_IN_DB
    assert module.resolve_map_request("мастерская", active, maps) == module.MAP_STORED
    assert module.resolve_map_request("двор", active, maps) == module.MAP_NOT_STORED
    assert module.resolve_map_request("дача", active, maps) == module.MAP_UNKNOWN
    assert module.stored_map("мастерская", maps)["db_path"] == LEGACY_DB_PATH
    assert module.stored_map("двор", maps) is None and module.stored_map("", maps) is None


@pytest.mark.unit
def test_new_map_path_rules(monkeypatch):
    rig = _two_places(monkeypatch)
    module, maps = rig.module, rig.store.list_maps()

    assert module.new_map_path("цех", maps, 9.0) == "/maps/place-ceh.db"
    assert module.new_map_path("ОФИС", maps, 9.0) == OFFICE_DB
    assert module.new_map_path("мастерская", maps, 9.0) == WORKSHOP_DB
    assert module.new_map_path("", maps, 9.0) == "/maps/unnamed-9.db"
    assert module.new_map_path("../../etc", maps, 9.0) == "/maps/unnamed-9.db"


@pytest.mark.unit
def test_empty_map_reason_is_the_one_the_dialog_core_speaks(monkeypatch):
    """Причина записана строкой в пакете тулов (ядро в образе ставится своим пином) - она обязана совпадать с ядром."""
    module = _Rig(monkeypatch, _legacy_store()).module
    assert module.MAP_EMPTY_REASON == kn.MAP_EMPTY_REASON
    assert kn.MAP_FAILED.key({"reason": module.MAP_EMPTY_REASON, "active_map": "офис"}) == "mapping.failed.map_empty"
    assert kn.MAP_FAILED.key({"reason": module.MAP_EMPTY_REASON}) == "mapping.failed.map_empty_unnamed"
    assert kn.MAP_FAILED.key({"reason": module.MAP_REGISTRY_REASON}) == "mapping.failed"


@pytest.mark.unit
def test_worst_case_of_each_tool_fits_the_action_deadline(monkeypatch):
    """Все вызовы до срока плюс возврат прежней базы - короче срока класса: итог успевает прозвучать."""
    module = _Rig(monkeypatch, _legacy_store()).module
    deadline = kn.ACTION_CLASSES[kn.TOOL_CLASSES["start_mapping"]].timeout_s
    assert kn.TOOL_CLASSES["load_map"] == kn.TOOL_CLASSES["start_mapping"]
    start_worst = (
        module.LOAD_TIMEOUT_S + module.BACKUP_TIMEOUT_S + module.MODE_TIMEOUT_S + module.LOAD_TIMEOUT_S
        + module.LOAD_TIMEOUT_S + module.MODE_TIMEOUT_S
    )
    load_worst = module.LOAD_TIMEOUT_S + module.GRAPH_TIMEOUT_S + module.LOAD_TIMEOUT_S + module.MODE_TIMEOUT_S
    assert start_worst < deadline and load_worst < deadline


# ---------------------------------------------------------------- list_maps и delete_map


@pytest.mark.unit
def test_list_maps_names_the_loaded_map_the_loadable_ones_and_the_erased(monkeypatch):
    rig = _two_places(monkeypatch)
    tool = rig.module.ListMapsTool(tm._FakeNode(), rig.store)

    res = tool.execute()

    assert res.success is True
    assert res.data == {
        "map_name": "офис", "has_map": True, "stored_names": ["мастерская"], "stale_names": ["двор"],
    }
    assert res.message == (
        "Сейчас загружена карта «офис». Могу загрузить ещё: мастерская. Старые названия без карты: двор.")


@pytest.mark.unit
def test_list_maps_does_not_call_a_shadowed_name_erased(monkeypatch):
    """Имя, под которым есть и карта с файлом, и стёртые строки, - карта, а не «старое название без карты»."""
    rig = _two_places(monkeypatch)
    rig.store.create_map("двор", db_path=place_db_path("двор"))
    rig.store.create_map("цех", db_path=place_db_path("цех"))
    tool = rig.module.ListMapsTool(tm._FakeNode(), rig.store)

    res = tool.execute()

    assert res.data["stored_names"] == ["двор", "офис", "мастерская"] and res.data["stale_names"] == []
    assert res.message == "Сейчас загружена карта «цех». Могу загрузить ещё: двор, офис, мастерская."


@pytest.mark.unit
def test_delete_loaded_map_is_refused_and_a_stored_one_is_forgotten(monkeypatch):
    rig = _two_places(monkeypatch)
    tool = rig.module.DeleteMapTool(tm._FakeNode(), rig.store)

    refused = tool.execute(map_name="Офис")
    assert refused.success is False and refused.data["reason"] == kn.MAP_DELETE_ACTIVE_REASON
    assert _spoken("delete_map", {"map_name": "Офис"}, refused) == (
        "Карту «Офис» удалить не могу: она сейчас загружена. Сначала загрузи или запиши другую.")

    forgotten = tool.execute(map_name="мастерская")
    assert forgotten.success is True and forgotten.data["removed"] == 1
    assert _paths(rig.store) == {"офис": OFFICE_DB, "двор": None}
    assert rig.load.execute(map_name="мастерская").data["reason"] == "map_not_found"
