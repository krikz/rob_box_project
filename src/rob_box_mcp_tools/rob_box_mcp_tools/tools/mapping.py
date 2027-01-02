#!/usr/bin/env python3
"""
mapping.py - Инструменты для управления картографированием (RTABMap)

Инструменты:
- StartMappingTool: Начать новую карту в её собственном файле или продолжить загруженную
- ContinueMappingTool: Продолжить картографирование
- FinishMappingTool: Завершить картографирование и перейти в локализацию
- OptimizeMapTool: Постобработка карты (loop closures + bundle adjustment + cleanup)
- LoadMapTool: Загрузить карту по имени или перезагрузить текущую, перейти в режим локализации
- ListMapsTool: Какие карты робот хранит
- DeleteMapTool: Забыть карту по имени (кроме загруженной)

Хранение карт (#4346, #4392). У каждой карты свой файл базы rtabmap на томе ``/maps`` Main Pi (имена - в
``map_places``). ``start_mapping`` с новой картой открывает узлу её файл и пишет путь в строку ``maps`` БД
инструментов, ``load_map`` по имени загружает файл из строки. Старая общая база ``/maps/rtabmap.db``
(:data:`LEGACY_DB_PATH`, наследие) новыми картами не стирается.

Активная строка ``maps`` (``is_active``) - место правды о том, какая карта загружена в узел. Её переключают только
``start_mapping`` (новая карта) и ``load_map`` (после проверки, что база загрузилась). Активная строка без пути -
карта в наследии: узел стартует с него, а пути строкам пишут только тулы этого модуля. Неактивная строка без пути -
имя карты, чью геометрию заменила другая: ``load_map`` честно отказывает (``map_not_stored``).

Узел rtabmap об исходе ``load_database`` не сообщает (замер 08.12.2026, RTAB-Map 0.25.2: ответ пуст и при отказе,
параметр ``database_path`` не меняется), а несуществующий файл при ``clear=false`` молча создаёт пустым. Поэтому
``load_map`` после загрузки чужой карты спрашивает у узла граф (:func:`_graph_size`): пустой граф - карты в файле
нет, прежняя база возвращается, активная строка не меняется.
"""

import time
from typing import Any, Dict, Iterable, List, Optional, Tuple, TYPE_CHECKING

try:
    from rclpy.callback_groups import ReentrantCallbackGroup
except ImportError:
    ReentrantCallbackGroup = None  # type: ignore[assignment]

# Ленивый импорт ROS 2 модулей для поддержки unit тестов
if TYPE_CHECKING:
    from std_srvs.srv import Empty
    from ..waypoint_adapter import WaypointAdapter
    from ..waypoint_store import WaypointStore
    from ..mapping_state import MappingState

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType, wait_future
from rob_box_dialog import knowledge as kn
from rob_box_nav_common.tf_lookup import RigidTransform

from .. import map_hold
from ..core.action_outcome import SVC_NO_RESPONSE, SVC_UNAVAILABLE, Outcome, classify_service_call
from ..map_places import LEGACY_DB_PATH, PlacePathError, is_map_db_path, place_db_path, unnamed_db_path
from ..waypoint_store import map_name_key

#: Сроки вызовов узла rtabmap, с. Худший путь тула - каждый вызов до срока и возврат прежней базы - короче срока
#: класса ``action.motion`` (120 с): ``start_mapping`` 25 + 15 + 10 + 25 + 25 + 10, ``load_map`` 25 + 30 + 25 + 10.
#: Замер 08.12.2026 на копии боевой карты (14 МБ, 804 узла): загрузка 0,3-4 с, копия 0,3 с, граф 1,3 с.
MODE_TIMEOUT_S = 10.0
LOAD_TIMEOUT_S = 25.0
BACKUP_TIMEOUT_S = 15.0
GRAPH_TIMEOUT_S = 30.0
#: Узлы графа рядом с точкой: rtabmap посреди съёмки занят кадром и отвечает не сразу.
NEAR_TIMEOUT_S = 10.0
#: Сколько точек карты называть вслух, когда съёмка кончилась.
SPOKEN_POINTS = 6

#: ``load_map``: в файле карты нет ни одного узла графа - загружать нечего, прежняя база возвращена. Фразу по этой
#: причине знает ядро диалога с v0.7.38 (``kn.MAP_EMPTY_REASON``); более старое говорит общее «С картой не получилось».
#: Строка здесь, а не имя из ``kn``: ядро в образе ставится своим пином, отдельно от этого пакета.
MAP_EMPTY_REASON = "map_empty"
#: Реестр карт не прочитался или не записался, а имени карты для фразы нет: общая фраза отказа ядра.
MAP_REGISTRY_REASON = "registry_error"

_LOAD_LABEL = "RTABMap load_database"
_GRAPH_LABEL = "RTABMap get_map_data"


def _create_service_client(node, srv_type, srv_name, callback_group):
    if callback_group is not None:
        return node.create_client(srv_type, srv_name, callback_group=callback_group)
    return node.create_client(srv_type, srv_name)


def _call_with_response(client, request, timeout_sec: float, label: str) -> Tuple[Outcome, Any]:
    """Вызвать сервис и дождаться ответа: исход (``classify_service_call``, #3789) и сам ответ."""
    if client is None or request is None or not client.service_is_ready():
        return classify_service_call(ready=False, completed=False, response=None, label=label), None
    future = client.call_async(request)
    completed = wait_future(future, timeout_sec=timeout_sec)
    response, error = None, None
    if completed:
        try:
            response = future.result()  # rclpy.Future.result() бросает исключение сервиса
        except Exception as exc:  # noqa: BLE001 - исключение будущего = вызов не удался
            error = str(exc) or type(exc).__name__
    outcome = classify_service_call(ready=True, completed=completed, response=response, label=label, error=error)
    return outcome, response


def _call_service(client, request, timeout_sec: float, label: str) -> Outcome:
    """Вызвать сервис и дождаться ответа; исход разбирает ``classify_service_call`` (#3789)."""
    return _call_with_response(client, request, timeout_sec, label)[0]


def _failed_call(tool, outcome: Outcome, message: str) -> MCPToolResult:
    """Неуспех вызова сервиса: причину и фразу строит код, LLM их не переписывает."""
    tool.log_warning(f"⚠️ {outcome.error}")
    return MCPToolResult(success=False, error=outcome.error, message=message, data={"outcome": outcome.kind, "reason": outcome.kind})


def _load_database_client(node, callback_group):
    """Клиент ``load_database``; ``None`` - ``rtabmap_msgs`` на этой Pi не собран."""
    try:
        from rtabmap_msgs.srv import LoadDatabase  # type: ignore
    except ImportError:
        return None
    return _create_service_client(node, LoadDatabase, "/rtabmap/rtabmap/load_database", callback_group)


def _load_database(tool, path: str, clear: bool) -> Outcome:
    """Открыть узлу rtabmap файл базы ``path``; ``clear`` - стереть его и начать с пустого."""
    from rtabmap_msgs.srv import LoadDatabase  # type: ignore

    request = LoadDatabase.Request()
    request.database_path = path
    request.clear = clear
    outcome = _call_service(tool.load_database_client, request, LOAD_TIMEOUT_S, _LOAD_LABEL)
    if outcome.success:
        tool.log_info(f"🗺️ База rtabmap: {path}{' (очищена)' if clear else ''}")
    return outcome


def _restore_database(tool, path: str, failed_load: Optional[Outcome] = None) -> Outcome:
    """Вернуть узлу прежнюю базу ``path`` после неудачи, чтобы узел и реестр карт не разошлись.

    ``failed_load`` - неудавшаяся загрузка другой базы, из-за которой возвращаемся. Сервиса не было
    (``unavailable``) - узел ничего не загружал, возвращать нечего. После срока или пустого ответа узел мог успеть
    переключиться, поэтому возврат нужен.
    """
    if failed_load is not None and failed_load.kind == SVC_UNAVAILABLE:
        return failed_load
    restored = _load_database(tool, path, clear=False)
    if not restored.success:
        tool.log_error(f"❌ Прежняя база {path} не вернулась: {restored.error}")
    return restored


def _graph_size(tool) -> Tuple[Outcome, int]:
    """Сколько узлов в графе карты, загруженной в rtabmap: ``get_map_data``, вся карта, только граф.

    Без оптимизации графа: на боевой карте (804 узла) это 1,3 с против 5 с (замер 08.12.2026). Ответ без графа -
    исход ``no_response``: «не знаю» не выдаётся за «пусто».
    """
    client = getattr(tool, "get_map_client", None)
    if client is None:
        return classify_service_call(ready=False, completed=False, response=None, label=_GRAPH_LABEL), 0
    from rtabmap_msgs.srv import GetMap  # type: ignore

    request = GetMap.Request()
    request.global_map = True
    request.optimized = False
    request.graph_only = True
    outcome, response = _call_with_response(client, request, GRAPH_TIMEOUT_S, _GRAPH_LABEL)
    if not outcome.success:
        return outcome, 0
    try:
        return outcome, len(response.data.graph.poses_id)
    except (AttributeError, TypeError):
        return Outcome(SVC_NO_RESPONSE, False, f"{_GRAPH_LABEL}: в ответе нет графа"), 0


class MapGraph:
    """Граф карты, что сейчас в rtabmap: узлы рядом с местом и все. ``None`` - узел не ответил."""

    def __init__(self, node):
        self._near = self._whole = None
        try:
            from rtabmap_msgs.srv import GetMap, GetNodesInRadius  # type: ignore
        except ImportError:
            return
        group = ReentrantCallbackGroup() if ReentrantCallbackGroup is not None else None
        self._near = _create_service_client(node, GetNodesInRadius, "/rtabmap/rtabmap/get_nodes_in_radius", group)
        self._whole = _create_service_client(node, GetMap, "/rtabmap/rtabmap/get_map_data", group)

    def near(self, x: float, y: float) -> Optional[map_hold.Nodes]:
        """Узлы не дальше ``map_hold.NEAR_M`` от места."""
        if self._near is None:
            return None
        from rtabmap_msgs.srv import GetNodesInRadius  # type: ignore

        request = GetNodesInRadius.Request()
        request.x, request.y, request.radius = float(x), float(y), map_hold.NEAR_M
        _, found = _call_with_response(self._near, request, NEAR_TIMEOUT_S, "RTABMap get_nodes_in_radius")
        return None if found is None else _nodes(found.ids, found.poses)

    def whole(self) -> Optional[map_hold.Nodes]:
        """Все узлы там, где они сейчас, после всех замкнутых петель."""
        if self._whole is None:
            return None
        from rtabmap_msgs.srv import GetMap  # type: ignore

        request = GetMap.Request()
        request.global_map = request.optimized = request.graph_only = True
        _, found = _call_with_response(self._whole, request, GRAPH_TIMEOUT_S, _GRAPH_LABEL)
        return None if found is None else _nodes(found.data.graph.poses_id, found.data.graph.poses)


def _nodes(ids, poses) -> map_hold.Nodes:
    """Узлы графа из ответа rtabmap. Номер меньше нуля - метка AprilTag, а не место робота."""
    nodes = {}
    for number, pose in zip(ids, poses):
        if number > 0:
            at, turn = pose.position, pose.orientation
            nodes[number] = (at.x, at.y, RigidTransform((at.x, at.y, at.z), (turn.x, turn.y, turn.z, turn.w)).yaw)
    return nodes


def _listed(points: List[str]) -> Optional[str]:
    """Имена точек для фразы: первые шесть и сколько ещё; точек нет - ``None``."""
    more = len(points) - SPOKEN_POINTS
    return ", ".join(points[:SPOKEN_POINTS]) + (f" и ещё {more}" if more > 0 else "") if points else None


def _settle_points(tool) -> List[str]:
    """Поставить точки карты на место: узлы, за которые они держатся, за съёмку сдвинулись. Имена всех точек карты.

    Карта к этому времени записана: не вышло с точками - они остаются там, где их назвали, а тул не падает.
    """
    if tool.waypoint_store is None or tool.map_graph is None:
        return []
    try:
        if tool.waypoint_store.held_waypoints():
            nodes = tool.map_graph.whole()
            if nodes is None:
                tool.log_warning("⚠️ Граф карты не ответил: точки остались там, где их назвали")
            else:
                for name, shift in map_hold.settle(tool.waypoint_store, nodes).items():
                    tool.log_info(f"📍 Точка '{name}' встала на место, сдвиг {shift:.2f} м")
        return [point["name"] for point in tool.waypoint_store.list_waypoints()]
    except Exception as exc:  # noqa: BLE001 - карта записана, из-за точек её завершение не срывается
        tool.log_warning(f"⚠️ Точки карты не переставлены: {exc}")
        return []


def _start_data(map_id, new_location, map_name: str, db_path: str) -> dict:
    """Данные исхода старта для фразы кода (``kn.MAP_START_DONE``): новая ли карта и под каким именем."""
    return {
        **({"map_id": map_id} if map_id else {}),
        kn.MAP_NEW_FIELD: bool(new_location),
        kn.MAP_NAME_FIELD: map_name.strip() or None,
        "db_path": db_path,
    }


def _active_map(store) -> Optional[Dict]:
    """Строка карты, что сейчас в узле rtabmap (``maps.is_active``), или ``None``. Ошибку БД отдаёт вызывающему."""
    return store.get_active_map() if store is not None else None


def _map_name(row: Optional[Dict]) -> Optional[str]:
    """Имя карты из её строки ``maps``; строки нет или карта безымянная - ``None``."""
    return (row or {}).get("name") or None


def _active_name(store) -> Optional[str]:
    """Имя загруженной карты для фразы кода; БД недоступна или карта безымянная - ``None`` (имени не выдумываем)."""
    try:
        return _map_name(_active_map(store))
    except Exception:  # noqa: BLE001 - имя только для фразы: нет имени - безымянная фраза, а не падение тула
        return None


def _registry(store) -> Tuple[Optional[Dict], List[Dict]]:
    """Активная карта и все строки реестра, новые первыми. Хранилища нет - пусто; ошибку БД отдаёт вызывающему."""
    if store is None:
        return None, []
    return _active_map(store), store.list_maps()


def _stored_path(row: Optional[Dict]) -> Optional[str]:
    """Файл базы карты из её строки ``maps``; пути нет или это не база на томе карт - ``None``."""
    path = (row or {}).get("db_path")
    return path if is_map_db_path(path) else None


def _loaded_path(active: Optional[Dict]) -> str:
    """Какой файл сейчас в узле rtabmap, по реестру: файл активной карты, а у активной строки без пути (и когда
    активной нет) - наследие."""
    return _stored_path(active) or LEGACY_DB_PATH


def stored_map(wanted: str, maps: List[Dict]) -> Optional[Dict]:
    """Самая новая строка карты с именем ``wanted``, у которой есть файл базы; ``maps`` - новые первыми."""
    key = map_name_key(wanted)
    if not key:
        return None
    return next((m for m in maps if map_name_key(m.get("name")) == key and _stored_path(m)), None)


def new_map_path(name: str, maps: List[Dict], stamp: float) -> str:
    """Файл для новой карты ``name``.

    У карты с этим именем уже есть файл места - он же: карта записывается заново, второго файла под то же имя не
    появляется. Иначе путь места из имени. Имени нет или из него не вышел slug - свой файл карты без имени. Наследие
    новой картой не занимается никогда: карта с именем той, что лежит в наследии, получает файл места.
    """
    existing = _stored_path(stored_map(name, maps))
    if existing is not None and existing != LEGACY_DB_PATH:
        return existing
    try:
        return place_db_path(name)
    except PlacePathError:
        return unnamed_db_path(stamp)


def _keep_legacy_reachable(tool, active: Optional[Dict], maps: List[Dict]) -> None:
    """Уходя с карты без своего файла, записать ей наследие: она лежит там, и по имени её можно загрузить снова.

    Наследие уже записано другой строке - не трогаем: чья карта в наследии, реестр знает. Запись не удалась - карта
    остаётся в файле наследия, но ``load_map`` по имени скажет, что её не осталось; тул из-за этого не падает.
    """
    if active is None or _stored_path(active) is not None:
        return
    if any(_stored_path(m) == LEGACY_DB_PATH for m in maps):
        return
    try:
        tool.waypoint_store.set_map_db_path(active["map_id"], LEGACY_DB_PATH)
    except Exception as exc:  # noqa: BLE001 - карта в наследии цела, потеряна только запись о её файле
        tool.log_warning(f"⚠️ Не записал наследие карте '{active.get('name') or ''}': {exc}")


#: Вердикты запроса карты по имени (:func:`resolve_map_request`).
MAP_IN_DB = "in_db"
MAP_STORED = "stored"
MAP_NOT_STORED = "not_stored"
MAP_UNKNOWN = "unknown"


def resolve_map_request(wanted: str, active: Optional[Dict], maps: List[Dict]) -> str:
    """Что значит имя ``wanted``: карта загружена сейчас (:data:`MAP_IN_DB`, как и пустое имя), у карты есть свой
    файл (:data:`MAP_STORED`), карта была, но её геометрию заменила другая (:data:`MAP_NOT_STORED`), такой карты не
    было (:data:`MAP_UNKNOWN`)."""
    key = map_name_key(wanted)
    if not key or (active is not None and map_name_key(active.get("name")) == key):
        return MAP_IN_DB
    if stored_map(wanted, maps) is not None:
        return MAP_STORED
    if any(map_name_key(m.get("name")) == key for m in maps):
        return MAP_NOT_STORED
    return MAP_UNKNOWN


class StartMappingTool(MCPTool):
    """Инструмент для начала нового картографирования."""

    event_source = "srv:/rtabmap/rtabmap/set_mode_mapping"

    def __init__(self, node, waypoint_store: Optional["WaypointAdapter"] = None, mapping_state=None):
        super().__init__(node)
        self.waypoint_store = waypoint_store
        self.mapping_state = mapping_state
        self._service_cb_group = ReentrantCallbackGroup() if ReentrantCallbackGroup is not None else None
        # Динамический импорт во время выполнения
        from std_srvs.srv import Empty

        # Service clients для RTABMap
        self.backup_client = _create_service_client(
            node, Empty, "/rtabmap/rtabmap/backup", self._service_cb_group
        )
        # rtabmap_msgs может отсутствовать на Vision Pi: тогда клиента нет и тул честно отказывает
        self.load_database_client = _load_database_client(node, self._service_cb_group)
        self.set_mode_mapping_client = _create_service_client(
            node, Empty, "/rtabmap/rtabmap/set_mode_mapping", self._service_cb_group
        )
        # Откат после неудачи: до вызова тула узел был в локализации (FSM-гард mcp_server)
        self.set_mode_localization_client = _create_service_client(
            node, Empty, "/rtabmap/rtabmap/set_mode_localization", self._service_cb_group
        )

    @property
    def name(self) -> str:
        return "start_mapping"

    @property
    def description(self) -> str:
        return (
            "Начать физическое сканирование и построение карты помещения (SLAM). "
            "Вызывай ТОЛЬКО если пользователь явно просит СКАНИРОВАТЬ, КАРТИРОВАТЬ или СТРОИТЬ КАРТУ — "
            "например: 'начни картографирование', 'построй карту', 'давай сканируем квартиру', 'старт маппинга'. "
            "НЕ вызывай если пользователь: играет в ролевую игру, просит провести экскурсию, "
            "упоминает место в разговоре, просит рассказать о чём-то, даёт тебе роль или персонажа. "
            "Если передан map_name — new_location автоматически True (новая карта с нуля). "
            "У каждой карты свой файл: новая карта не стирает остальные, карта с тем же именем записывается заново. "
            "Если говорит 'продолжить картирование' — передай new_location=false."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="map_name",
                type="string",
                description="Название новой карты (например 'квартира', 'офис'). Если передан — автоматически включает new_location=True.",
                required=False,
            ),
            MCPToolParameter(
                name="new_location",
                type="boolean",
                description="True — новая карта с нуля в своём файле (карта с тем же именем записывается заново, остальные не трогаются). False — продолжить загруженную карту. Если не указан — True когда передан map_name, иначе False.",
                required=False,
            ),
        ]

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: SLAM, personality.
        return "personality"

    def execute(self, map_name: str = "", new_location: Optional[bool] = None) -> MCPToolResult:
        """Начать картографирование."""
        name = (map_name or "").strip()
        # Если new_location не указан явно — выводим из map_name
        if new_location is None:
            new_location = bool(name)
        self.log_info(f"Запуск картографирования (new_location={new_location}, map_name='{name}')")

        # Проверки до первого вызова узла: после отказа здесь узел и реестр карт не тронуты.
        if self.load_database_client is None:
            return MCPToolResult(
                success=False,
                error="RTABMap load_database service недоступен",
                data={"outcome": "unavailable", "reason": "unavailable"},
            )
        try:
            active, maps = _registry(self.waypoint_store)
        except Exception as exc:  # noqa: BLE001 - без реестра неизвестно, какая база в узле и куда вернуться
            return self._registry_failed(f"Не удалось прочитать реестр карт: {exc}")
        current_path = _loaded_path(active)
        target_path = new_map_path(name, maps, time.time()) if new_location else current_path

        # 1. База и режим узла: новой карте — её файл пустым, продолжению — файл загруженной карты как есть.
        # Успех каждого шага — только по ответу сервиса (#3789); после неудачи узел возвращён как был.
        failure = self._open_new(target_path, current_path) if new_location else self._reopen(current_path)
        if failure is not None:
            return _failed_call(self, failure, "Не удалось начать картографирование")
        self.log_info("Режим mapping активирован")

        # 2. Строка карты в ``maps`` — описание того, что теперь в узле (#4392), с её файлом (#4346)
        try:
            map_id, spoken_name = self._record_map(name, bool(new_location), target_path, active, maps)
        except Exception as exc:  # noqa: BLE001 - карта без строки: по имени её потом не загрузить
            self._roll_back(current_path)
            return self._registry_failed(f"Не удалось записать карту в реестр: {exc}")

        # 3. Обновить FSM состояние → mapping
        if self.mapping_state is not None:
            self.mapping_state.set_mapping()
            self.log_info(f"🗺️  MappingState → mapping (map='{spoken_name}')")

        suffix = f" Карта: '{spoken_name}'." if spoken_name else ""
        mode_msg = "новая карта в своём файле" if new_location else "продолжаю загруженную карту"
        return MCPToolResult(
            success=True,
            data=_start_data(map_id, new_location, spoken_name, target_path),
            message=f"Начинаю картографирование: {mode_msg}.{suffix}",
        )

    def _registry_failed(self, error: str) -> MCPToolResult:
        self.log_warning(f"⚠️ {error}")
        return MCPToolResult(
            success=False,
            error=error,
            message="Не удалось начать картографирование: реестр карт недоступен",
            data={"outcome": MAP_REGISTRY_REASON, "reason": MAP_REGISTRY_REASON},
        )

    def _backup(self) -> Outcome:
        """Копия загруженной базы рядом с ней (``<файл>.back``) — её снимает сам узел rtabmap."""
        from std_srvs.srv import Empty

        return _call_service(self.backup_client, Empty.Request(), BACKUP_TIMEOUT_S, "RTABMap backup")

    def _set_mode(self, client, label: str) -> Outcome:
        from std_srvs.srv import Empty

        return _call_service(client, Empty.Request(), MODE_TIMEOUT_S, label)

    def _to_mapping(self) -> Outcome:
        return self._set_mode(self.set_mode_mapping_client, "RTABMap set_mode_mapping")

    def _open_new(self, target_path: str, current_path: str) -> Optional[Outcome]:
        """Открыть узлу файл новой карты пустым и включить mapping; ``None`` - получилось, иначе исход неудавшегося
        шага (узел уже возвращён на прежнюю базу и в локализацию).

        Порядок шагов:

        1. Файл новой карты загружается как есть, ещё в режиме локализации: прежнюю базу узел закрывает, не
           добавив в неё узлов графа (замер 08.12.2026: 804 узла до и после). Включи мы mapping раньше, узел мог бы
           успеть привязать к прежней карте скан с места, где стоит робот, - а новую карту начинают как раз там,
           где прежняя не подходит.
        2. Узел снимает копию загруженной базы (``<файл>.back``): стираться будет она, а не та, что была до вызова.
           Без подтверждённой копии не стираем. Ответа ждём: отправленная без ожидания, копия могла бы оказаться в
           очереди узла позади стирающей загрузки.
        3. Режим mapping.
        4. Тот же файл загружается со стиранием - уже в режиме mapping: ``clear=true`` в локализации ронял узел
           (pure virtual method called / SIGABRT).
        """
        loaded = _load_database(self, target_path, clear=False)
        if not loaded.success:
            if loaded.kind != SVC_UNAVAILABLE:  # срок или пустой ответ: узел мог успеть переключиться
                self._roll_back(current_path)
            return loaded
        for step in (self._backup, self._to_mapping, lambda: _load_database(self, target_path, clear=True)):
            outcome = step()
            if not outcome.success:
                self._roll_back(current_path)
                return outcome
        return None

    def _reopen(self, current_path: str) -> Optional[Outcome]:
        """Продолжение: перечитать файл загруженной карты, снять с него копию и включить mapping; ``None`` -
        получилось. Без копии продолжаем: ничего не стирается. Файл тот же, что был в узле, - возвращать нечего,
        после неудачи с режимом возвращается только локализация."""
        loaded = _load_database(self, current_path, clear=False)
        if not loaded.success:
            return loaded
        backup = self._backup()
        if not backup.success:
            self.log_warning(f"⚠️ Копия карты не снята, продолжаем без неё: {backup.error}")
        switched = self._to_mapping()
        if not switched.success:
            self._to_localization()
            return switched
        return None

    def _to_localization(self) -> None:
        """Вернуть режим локализации: до вызова тула узел был в нём (FSM-гард ``mcp_server``)."""
        back = self._set_mode(self.set_mode_localization_client, "RTABMap set_mode_localization")
        if not back.success:
            self.log_error(f"❌ Режим локализации после неудачи не вернулся: {back.error}")

    def _roll_back(self, current_path: str) -> None:
        """После неудачи вернуть узлу прежнюю базу и режим локализации: реестр и FSM о новой карте не знают."""
        _restore_database(self, current_path)
        self._to_localization()

    def _record_map(self, name: str, new_location: bool, target_path: str,
                    active: Optional[Dict], maps: List[Dict]) -> Tuple[Optional[str], str]:
        """Новая карта - строка в ``maps`` с её файлом (становится активной: её база теперь в узле). Возвращает
        ``(map_id, имя для фразы)``: у новой - названное, у продолжения - имя карты, что уже в узле, а не аргумент
        вызова. Ошибку записи отдаёт вызывающему."""
        if not new_location:
            return None, _map_name(active) or ""
        if self.waypoint_store is None:
            return None, name
        _keep_legacy_reachable(self, active, maps)
        map_id = self.waypoint_store.create_map(name or None, db_path=target_path)
        self.log_info(f"📍 Новая карта создана: {map_id[:8]}... файл {target_path}")
        return map_id, name


class ContinueMappingTool(MCPTool):
    """Инструмент для продолжения картографирования."""

    event_source = "srv:/rtabmap/rtabmap/set_mode_mapping"

    def __init__(self, node):
        super().__init__(node)
        self._service_cb_group = ReentrantCallbackGroup() if ReentrantCallbackGroup is not None else None
        # Динамический импорт во время выполнения
        from std_srvs.srv import Empty

        self.set_mode_mapping_client = _create_service_client(
            node, Empty, "/rtabmap/rtabmap/set_mode_mapping", self._service_cb_group
        )

    @property
    def name(self) -> str:
        return "continue_mapping"

    @property
    def description(self) -> str:
        return "Продолжить картографирование территории (режим SLAM). Используй для добавления новых областей к карте."

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return []

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.MEDIUM  # Переключение режима 2-10s

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: SLAM, personality.
        return "personality"

    def execute(self) -> MCPToolResult:
        """Продолжить картографирование."""
        self.log_info("Продолжение картографирования")

        from std_srvs.srv import Empty

        # Успех — только по ответу сервиса переключения режима (#3789).
        switched = _call_service(self.set_mode_mapping_client, Empty.Request(), 10.0, "RTABMap set_mode_mapping")
        if not switched.success:
            return _failed_call(self, switched, "Не удалось продолжить картографирование: режим не включился")

        self.log_info("Режим mapping активирован")

        return MCPToolResult(success=True, message="Продолжаю исследование территории", data={"outcome": "continued"})


class FinishMappingTool(MCPTool):
    """Инструмент для завершения картографирования."""

    event_source = "srv:/rtabmap/rtabmap/set_mode_localization"

    def __init__(self, node, waypoint_store: Optional["WaypointAdapter"] = None, mapping_state=None,
                 map_graph: Optional[MapGraph] = None):
        super().__init__(node)
        self.waypoint_store = waypoint_store
        self.mapping_state = mapping_state
        self.map_graph = map_graph
        self._service_cb_group = ReentrantCallbackGroup() if ReentrantCallbackGroup is not None else None
        # Динамический импорт во время выполнения
        from std_srvs.srv import Empty
        try:
            from rtabmap_msgs.srv import PublishMap  # type: ignore
        except ImportError:
            PublishMap = None

        self.set_mode_localization_client = _create_service_client(
            node, Empty, "/rtabmap/rtabmap/set_mode_localization", self._service_cb_group
        )
        self.publish_map_client = (
            _create_service_client(node, PublishMap, "/rtabmap/rtabmap/publish_map", self._service_cb_group)
            if PublishMap is not None
            else None
        )
        self._publish_map_request = PublishMap.Request() if PublishMap is not None else None

    @property
    def name(self) -> str:
        return "finish_mapping"

    @property
    def description(self) -> str:
        return (
            "Завершить картографирование и перейти в режим навигации по готовой карте (локализация). "
            "Можно указать имя карты (например 'квартира', 'офис')."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="map_name",
                type="string",
                description="Название карты (опционально, например 'квартира')",
                required=False,
            )
        ]

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.MEDIUM

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: SLAM, personality.
        return "personality"

    def execute(self, map_name: str = "") -> MCPToolResult:
        """Завершить картографирование."""
        self.log_info("Завершение картографирования")

        # Имя карты (если указано) — до переключения, пока ещё знаем map_id
        active_map_id = None
        if self.waypoint_store:
            try:
                active_map_id = self.waypoint_store.get_active_map_id()
                if map_name and active_map_id:
                    self.waypoint_store.rename_map(active_map_id, map_name.strip())
                    self.log_info(f"📍 Карта названа: '{map_name}'")
            except Exception as e:
                self.log_warning(f"⚠️ Не удалось назвать карту: {e}")

        from std_srvs.srv import Empty

        # Успех — только по ответу сервиса переключения режима (#3789).
        switch = _call_service(self.set_mode_localization_client, Empty.Request(), 10.0, "RTABMap set_mode_localization")
        if not switch.success:
            return _failed_call(
                self, switch, "Не удалось завершить картографирование: режим локализации не включился"
            )
        self.log_info("Режим localization активирован")

        points = _listed(_settle_points(self))

        # Публикация карты вторична: режим уже переключён, но о провале говорим честно.
        publish = _call_service(self.publish_map_client, self._publish_map_request, 15.0, "RTABMap publish_map")
        if publish.success:
            self.log_info("Опубликована occupancy grid карта")
        else:
            self.log_warning(f"⚠️ {publish.error}")

        # Обновить FSM состояние → localization
        if self.mapping_state is not None:
            self.mapping_state.set_localization()
            self.log_info(f"🗺️  MappingState → localization (map='{map_name}')")

        # Имя сохранённой карты - из владельца (после переименования), без него - названное в вызове.
        saved_name = _active_name(self.waypoint_store) if self.waypoint_store else (map_name or "").strip()
        suffix = f" Карта: '{saved_name}'." if saved_name else ""
        known = f" Точки на ней: {points}." if points else ""
        note = "" if publish.success else " Но карту на экран опубликовать не удалось."
        return MCPToolResult(
            success=True,
            message=f"Заканчиваю исследование. Переключаюсь в режим навигации.{suffix}{known}{note}",
            data={kn.MAP_NAME_FIELD: saved_name or None, kn.MAP_POINTS_FIELD: points},
        )


class OptimizeMapTool(MCPTool):
    """Постобработка карты: loop closures + bundle adjustment + cleanup + backup."""

    event_source = "srv:/rtabmap/rtabmap/detect_more_loop_closures"

    def __init__(self, node, waypoint_store: Optional["WaypointAdapter"] = None, map_graph: Optional[MapGraph] = None):
        super().__init__(node)
        self.waypoint_store = waypoint_store
        self.map_graph = map_graph
        self._service_cb_group = ReentrantCallbackGroup() if ReentrantCallbackGroup is not None else None
        from std_srvs.srv import Empty
        try:
            from rtabmap_msgs.srv import CleanupLocalGrids, DetectMoreLoopClosures, GlobalBundleAdjustment, PublishMap  # type: ignore
        except ImportError:
            CleanupLocalGrids = None
            DetectMoreLoopClosures = None
            GlobalBundleAdjustment = None
            PublishMap = None

        self.loop_closures_client = (
            _create_service_client(
                node, DetectMoreLoopClosures, "/rtabmap/rtabmap/detect_more_loop_closures", self._service_cb_group
            )
            if DetectMoreLoopClosures is not None
            else None
        )
        self.bundle_adjustment_client = (
            _create_service_client(
                node, GlobalBundleAdjustment, "/rtabmap/rtabmap/global_bundle_adjustment", self._service_cb_group
            )
            if GlobalBundleAdjustment is not None
            else None
        )
        self.cleanup_client = (
            _create_service_client(
                node, CleanupLocalGrids, "/rtabmap/rtabmap/cleanup_local_grids", self._service_cb_group
            )
            if CleanupLocalGrids is not None
            else None
        )
        self.backup_client = _create_service_client(
            node, Empty, "/rtabmap/rtabmap/backup", self._service_cb_group
        )
        self.publish_map_client = (
            _create_service_client(node, PublishMap, "/rtabmap/rtabmap/publish_map", self._service_cb_group)
            if PublishMap is not None
            else None
        )

        self._detect_more_loop_closures_request = DetectMoreLoopClosures.Request() if DetectMoreLoopClosures is not None else None
        self._global_bundle_adjustment_request = GlobalBundleAdjustment.Request() if GlobalBundleAdjustment is not None else None
        self._cleanup_local_grids_request = CleanupLocalGrids.Request() if CleanupLocalGrids is not None else None
        self._backup_request = Empty.Request()
        self._publish_map_request = PublishMap.Request() if PublishMap is not None else None

    @property
    def name(self) -> str:
        return "optimize_map"

    @property
    def description(self) -> str:
        return (
            "Оптимизировать карту после завершения картографирования: "
            "поиск дополнительных loop closures, bundle adjustment, очистка occupancy grid, backup."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return []

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG  # Может занять 30-120+s

    def execute(self) -> MCPToolResult:
        """Запустить постобработку карты и дождаться завершения сервисов."""
        completed = []
        failed = []
        reasons = []
        details = []

        for client, request, svc_name, ok_msg, step_label, timeout_sec in [
            (
                self.loop_closures_client,
                self._detect_more_loop_closures_request,
                "detect_more_loop_closures",
                "🔄 Поиск loop closures завершён",
                "loop closures",
                30.0,
            ),
            (
                self.bundle_adjustment_client,
                self._global_bundle_adjustment_request,
                "global_bundle_adjustment",
                "📐 Bundle adjustment завершён",
                "bundle adjustment",
                60.0,
            ),
            (
                self.cleanup_client,
                self._cleanup_local_grids_request,
                "cleanup_local_grids",
                "🧹 Очистка occupancy grid завершена",
                "cleanup grids",
                30.0,
            ),
            (
                self.publish_map_client,
                self._publish_map_request,
                "publish_map",
                "🗺️ Публикация карты завершена",
                "publish map",
                15.0,
            ),
            (
                self.backup_client,
                self._backup_request,
                "backup",
                "💾 Backup завершён",
                "backup",
                15.0,
            ),
        ]:
            # Успех шага — только по ответу сервиса (#3789, ADR-0148): непустой ответ с
            # success=false — отказ, а не «оптимизировал». Исход разбирает _call_service.
            step = _call_service(client, request, timeout_sec, f"RTABMap {svc_name}")
            if not step.success:
                self.log_warning(f"⚠️ {step.error}")
                failed.append(svc_name)
                reasons.append(step.kind)
                details.append(step.error)
                continue

            self.log_info(ok_msg)
            completed.append(step_label)

        if not completed:
            # Причина для фразы кода — одна, из MAP_FAILURE_REASONS, по худшему шагу.
            rank = ("service_error", "timeout", "no_response", "unavailable")
            reason = next((k for k in rank if k in reasons), "unavailable")
            detail = "; ".join(d for d in details if d)
            return MCPToolResult(
                success=False,
                error=f"RTABMap оптимизация не выполнена. Проблемные сервисы: {', '.join(failed)}. {detail}",
                data={"outcome": reason, "reason": reason, "failed": failed},
            )

        _settle_points(self)
        result_msg = f"Оптимизация карты завершена: {', '.join(completed)}."
        if failed:
            result_msg += f" Не удалось: {', '.join(failed)}."
        return MCPToolResult(
            success=True, message=result_msg, data={kn.MAP_PARTIAL_FIELD: bool(failed), "failed": failed}
        )


class LoadMapTool(MCPTool):
    """Загрузить карту по имени (или перезагрузить текущую) и перейти в режим локализации."""

    event_source = "srv:/rtabmap/rtabmap/load_database"

    def __init__(self, node, waypoint_store: Optional["WaypointAdapter"] = None, mapping_state=None):
        super().__init__(node)
        self.waypoint_store = waypoint_store
        self.mapping_state = mapping_state
        self._service_cb_group = ReentrantCallbackGroup() if ReentrantCallbackGroup is not None else None
        from std_srvs.srv import Empty

        # rtabmap_msgs может отсутствовать на Vision Pi: тогда клиентов нет и тул честно отказывает
        self.load_database_client = _load_database_client(node, self._service_cb_group)
        try:
            from rtabmap_msgs.srv import GetMap  # type: ignore

            self.get_map_client = _create_service_client(
                node, GetMap, "/rtabmap/rtabmap/get_map_data", self._service_cb_group
            )
        except ImportError:
            self.get_map_client = None
        self.set_mode_localization_client = _create_service_client(
            node, Empty, "/rtabmap/rtabmap/set_mode_localization", self._service_cb_group
        )

    @property
    def name(self) -> str:
        return "load_map"

    @property
    def description(self) -> str:
        return (
            "Загрузить сохранённую карту по имени и перейти в режим локализации (навигации); "
            "без имени — перезагрузить текущую. У каждой карты свой файл. "
            "Если карты с таким именем нет или она не сохранилась, тул честно ответит отказом."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="map_name",
                type="string",
                description="Название карты (например 'квартира'). Если не указано — перезагружает текущую.",
                required=False,
            )
        ]

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    def _refuse(self, wanted: str, active_name: Optional[str], reason: str, message: str,
                error: Optional[str] = None) -> MCPToolResult:
        """Честный отказ: причину и фразу строит код (#4392). В узле и в реестре - прежняя карта."""
        self.log_warning(f"⚠️ load_map('{wanted}'): {reason}, загружена карта '{active_name or ''}'")
        return MCPToolResult(
            success=False,
            error=error or message,
            message=message,
            data={"outcome": reason, "reason": reason, kn.MAP_NAME_FIELD: wanted or None,
                  kn.MAP_ACTIVE_FIELD: active_name},
        )

    def _lookup_failed(self, wanted: str, error: Optional[str] = None) -> MCPToolResult:
        """Реестр карт не прочитался: неизвестно, какая карта в узле и есть ли названная - ничего не загружаем."""
        if not wanted:
            message = "Не смог прочитать реестр карт, ничего не загружал"
            return self._refuse(wanted, None, MAP_REGISTRY_REASON, message, error=error)
        return self._refuse(wanted, None, "map_lookup_failed",
                            f"Не удалось проверить карту «{wanted}», ничего не загружал", error=error)

    def _check_request(self, wanted: str) -> Tuple[Optional[MCPToolResult], Optional[Dict], Optional[Dict]]:
        """Что загружать: ``(отказ или None, строка загруженной карты, строка другой карты или None)``. Вторая строка
        ``None`` - перезагрузка загруженной карты. Узел и активную строку не трогает; перед уходом с карты без своего
        файла записывает ей наследие (:func:`_keep_legacy_reachable`)."""
        if self.waypoint_store is None:
            return (self._lookup_failed(wanted) if wanted else None), None, None
        try:
            active, maps = _registry(self.waypoint_store)
        except Exception as exc:  # noqa: BLE001 - нельзя подтвердить имя = нельзя говорить «загружена»
            return self._lookup_failed(wanted, f"Не удалось прочитать реестр карт WaypointStore: {exc}"), None, None
        active_name = _map_name(active)
        verdict = resolve_map_request(wanted, active, maps)
        if verdict == MAP_NOT_STORED:
            where = f" Сейчас загружена «{active_name}»." if active_name else ""
            return self._refuse(
                wanted, active_name, kn.MAP_NOT_STORED_REASON,
                f"Карты «{wanted}» у меня не осталось: поверх неё записана другая.{where} Ничего не загружал",
            ), active, None
        if verdict == MAP_UNKNOWN:
            return self._refuse(wanted, active_name, "map_not_found",
                                f"Карты «{wanted}» нет, ничего не загружал"), active, None
        if verdict == MAP_STORED:
            _keep_legacy_reachable(self, active, maps)
            return None, active, stored_map(wanted, maps)
        return None, active, None

    def _switch(self, wanted: str, active: Optional[Dict], target: Dict) -> Optional[MCPToolResult]:
        """Загрузить базу другой карты и сделать её активной; ``None`` - получилось.

        Отказ - в узел возвращена прежняя база, активная строка не менялась. Активной карта становится только после
        проверки графа: ответ ``load_database`` пуст и тогда, когда файла не было и узел создал его пустым.
        """
        previous_path, target_path = _loaded_path(active), target["db_path"]
        active_name = _map_name(active)
        loaded = _load_database(self, target_path, clear=False)
        if not loaded.success:
            _restore_database(self, previous_path, loaded)
            return _failed_call(self, loaded, "Не удалось загрузить карту")
        checked, nodes = _graph_size(self)
        if not checked.success:
            _restore_database(self, previous_path)
            return _failed_call(self, checked, f"Не смог проверить карту «{wanted}», вернул прежнюю")
        if nodes == 0:
            restored = _restore_database(self, previous_path)
            if not restored.success:
                return _failed_call(self, restored, f"Карта «{wanted}» пустая, а прежняя не вернулась")
            return self._refuse(wanted, active_name, MAP_EMPTY_REASON,
                                f"Карта «{wanted}» пустая, загружать нечего. Вернул прежнюю карту")
        try:
            activated = self.waypoint_store.set_active_map(target["map_id"])
        except Exception as exc:  # noqa: BLE001 - реестр не записался: в узле должна остаться карта из реестра
            _restore_database(self, previous_path)
            return self._lookup_failed(wanted, f"Не удалось записать активную карту в WaypointStore: {exc}")
        if not activated:
            _restore_database(self, previous_path)
            return self._lookup_failed(wanted, f"Строка карты '{wanted}' пропала из реестра карт")
        self.log_info(f"🗺️ Загружена карта '{wanted}': {target_path}, узлов графа {nodes}")
        return None

    def execute(self, map_name: str = "") -> MCPToolResult:
        """Загрузить карту (по имени или текущую) и переключиться в режим локализации."""
        # Нет клиента (rtabmap_msgs не собран на этой Pi) — понятная ошибка, не исключение (#3789).
        if self.load_database_client is None:
            return MCPToolResult(
                success=False,
                error="RTABMap load_database service недоступен (нет rtabmap_msgs)",
                message="Сервис карт недоступен",
                data={"outcome": "unavailable", "reason": "unavailable"},
            )

        from std_srvs.srv import Empty

        # Имя карты без своего файла или незнакомое - честный отказ, ничего не загружаем (#4392).
        wanted = (map_name or "").strip()
        refusal, active, target = self._check_request(wanted)
        if refusal is not None:
            return refusal

        if target is None:
            # Перезагрузка загруженной карты (clear=False — не стирать, просто перечитать файл)
            loaded_path = _loaded_path(active)
            loaded = _load_database(self, loaded_path, clear=False)
            if not loaded.success:
                return _failed_call(self, loaded, "Не удалось загрузить карту")
            loaded_name = _map_name(active)
        else:
            refusal = self._switch(wanted, active, target)
            if refusal is not None:
                return refusal
            loaded_path, loaded_name = target["db_path"], _map_name(target)

        # Переключить в режим локализации
        switched = _call_service(
            self.set_mode_localization_client, Empty.Request(), MODE_TIMEOUT_S, "RTABMap set_mode_localization"
        )
        if not switched.success:
            return _failed_call(self, switched, "Карта загружена, но режим навигации не включился")
        self.log_info("🧭 Режим локализации активирован")

        if self.mapping_state is not None:
            self.mapping_state.set_localization()
            self.log_info(f"🗺️  MappingState → localization via load_map (map='{loaded_name or ''}')")

        # Имя в фразе - карты, что реально в узле (из ``maps``), а не аргумент вызова.
        suffix = f" Карта: '{loaded_name}'." if loaded_name else ""
        return MCPToolResult(
            success=True,
            message=f"Карта загружена, переключаюсь в режим навигации.{suffix}",
            data={kn.MAP_NAME_FIELD: loaded_name, "db_path": loaded_path},
        )


def _distinct_names(maps: List[Dict], skip: Iterable[Optional[str]] = ()) -> List[str]:
    """Имена карт без повторов (по :func:`map_name_key`), кроме имён ``skip`` и безымянных, в порядке ``maps``."""
    seen = {map_name_key(name) for name in skip if name}
    names = []
    for m in maps:
        name = (m.get("name") or "").strip()
        if name and map_name_key(name) not in seen:
            seen.add(map_name_key(name))
            names.append(name)
    return names


def _maps_failed(error: str) -> MCPToolResult:
    return MCPToolResult(success=False, error=error, message="Не смог посмотреть карты",
                         data={"reason": "map_lookup_failed"})


class ListMapsTool(MCPTool):
    """Какие карты робот хранит (#4346, #4392): загруженная, с файлом (можно загрузить) и имена без карты."""

    event_source = "inproc:waypoint_store"

    def __init__(self, node, waypoint_store: Optional["WaypointAdapter"] = None):
        super().__init__(node)
        self.waypoint_store = waypoint_store

    @property
    def name(self) -> str:
        return "list_maps"

    @property
    def description(self) -> str:
        return (
            "Какие карты помещений робот хранит: «какие карты знаешь», «на какой ты карте». "
            "Отвечай по данным тула: какая карта загружена сейчас, какие ещё можно загрузить, "
            "какие названия остались без карты."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return []

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.INSTANT

    def execute(self) -> MCPToolResult:
        if self.waypoint_store is None:
            return _maps_failed("WaypointStore недоступен")
        try:
            active, maps = _registry(self.waypoint_store)
        except Exception as exc:  # noqa: BLE001 - не прочли БД карт: так и говорим
            return _maps_failed(f"WaypointStore: {exc}")
        active_name = _map_name(active)
        others = [m for m in maps if not m.get("is_active")]
        stored = _distinct_names([m for m in others if _stored_path(m)], [active_name])
        stale = _distinct_names([m for m in others if not _stored_path(m)], [active_name, *stored])
        if active is None:
            head = "Загруженной карты у меня нет."
        elif active_name:
            head = f"Сейчас загружена карта «{active_name}»."
        else:
            head = "Сейчас загружена карта без имени."
        also = " ещё" if active is not None else ""
        more = f" Могу загрузить{also}: {', '.join(stored)}." if stored else ""
        tail = f" Старые названия без карты: {', '.join(stale)}." if stale else ""
        return MCPToolResult(
            success=True,
            message=head + more + tail,
            data={kn.MAP_NAME_FIELD: active_name, "has_map": active is not None, "stored_names": stored,
                  "stale_names": stale},
        )


class DeleteMapTool(MCPTool):
    """Забыть карту по имени (#4392): строки карт удаляются, загруженную карту удалить нельзя."""

    event_source = "inproc:waypoint_store"

    def __init__(self, node, waypoint_store: Optional["WaypointAdapter"] = None):
        super().__init__(node)
        self.waypoint_store = waypoint_store

    @property
    def name(self) -> str:
        return "delete_map"

    @property
    def description(self) -> str:
        return (
            "Забыть (удалить) карту по имени: «удали карту офис», «забудь карту». "
            "Карту, что загружена сейчас, удалить нельзя — сначала загрузи или запиши другую."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(name="map_name", type="string", description="Название карты, которую забыть",
                             required=True),
        ]

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.INSTANT

    @property
    def slice(self) -> str:
        return "personality"

    def _fail(self, wanted: str, reason: str, message: str, error: Optional[str] = None) -> MCPToolResult:
        return MCPToolResult(success=False, error=error or message, message=message,
                             data={"reason": reason, kn.MAP_NAME_FIELD: wanted or None})

    def execute(self, map_name: str = "") -> MCPToolResult:
        wanted = (map_name or "").strip()
        if not wanted:
            return self._fail(wanted, "map_not_found", "Какую карту забыть? Назови её")
        if self.waypoint_store is None:
            return self._fail(wanted, "map_lookup_failed", f"Не смог удалить карту «{wanted}»")
        try:
            active = _active_map(self.waypoint_store)
            if active is not None and map_name_key(active.get("name")) == map_name_key(wanted):
                return self._fail(wanted, kn.MAP_DELETE_ACTIVE_REASON,
                                  f"Карту «{wanted}» удалить не могу: она сейчас загружена. "
                                  "Сначала загрузи или запиши другую")
            removed = self.waypoint_store.delete_inactive_maps_by_name(wanted)
        except Exception as exc:  # noqa: BLE001 - БД карт упала: не говорим «удалил»
            return self._fail(wanted, "map_lookup_failed", f"Не смог удалить карту «{wanted}»",
                              error=f"WaypointStore: {exc}")
        if removed == 0:
            return self._fail(wanted, "map_not_found", f"Карты «{wanted}» у меня нет, удалять нечего")
        # Файл базы забытой карты остаётся на томе карт Main Pi (#4346): отсюда его не удалить.
        self.log_info(f"🗑️ Забыта карта '{wanted}' ({removed} строк maps)")
        return MCPToolResult(success=True, message=f"Забыл карту «{wanted}».",
                             data={kn.MAP_NAME_FIELD: wanted, "removed": removed})
