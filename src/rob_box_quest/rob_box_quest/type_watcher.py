"""Сверка типов тем узла консоли с графом ROS (правило — ``core/type_watch.py``, #6302).

Раз в ``PERIOD_S`` узел спрашивает у графа, кто ещё издаёт темы, на которые он подписан, и кто слушает темы, которые
он издаёт, и сравнивает их типы со своими. Итог — список тем в ``/healthz`` консоли (``robot.type_mismatch``) и
строка журнала на перемену. Сверка только читает граф: ничего не публикует и подписок не создаёт.

Службы, которые узел вызывает, сверяются там, где граф это умеет (rclpy с ``get_servers_info_by_service`` — Lyrical;
в Humble такого запроса нет). При другом типе клиент службу не видит: «служба руля не видна» (#5817) говорит, что
её нет, сверка — почему. Действие Nav2 сюда не входит: его клиент не числится среди клиентов узла, при другом типе
цель получает отказ ``nav2_unavailable``.
"""

from __future__ import annotations

from typing import Any, Callable, Iterable

from .core.type_watch import (
    FROM_ROBOT,
    SERVICE,
    TO_ROBOT,
    Endpoint,
    TypeMismatch,
    TypeWatch,
    describe,
    find_mismatch,
)

#: Как часто сверять, с. Типы меняются только с заменой образа, чаще незачем.
PERIOD_S: float = 15.0
#: Служебные темы самого ROS: их типы от наших образов не зависят.
SKIPPED_TOPICS: tuple[str, ...] = ("/rosout", "/parameter_events")


def hash_text(type_hash: Any) -> str:
    """Хеш типа из графа шестнадцатеричной строкой; пусто — хеша нет (Humble) или он не задан (версия 0)."""
    value = getattr(type_hash, "value", None)
    if value is not None:
        return bytes(value).hex() if getattr(type_hash, "version", 0) else ""
    if isinstance(type_hash, str):
        return type_hash.split("_", 1)[-1] if type_hash.startswith("RIHS") else type_hash
    return ""


def _node_of(info: Any) -> str:
    namespace = str(getattr(info, "node_namespace", "") or "").rstrip("/")
    return f"{namespace}/{info.node_name}"


def endpoint_of(info: Any) -> Endpoint:
    """``TopicEndpointInfo`` графа → конец темы. Хеша в графе Humble нет — остаётся пустым."""
    return Endpoint(
        node=_node_of(info),
        type_name=str(info.topic_type),
        type_hash=hash_text(getattr(info, "topic_type_hash", None)),
    )


def service_endpoint_of(info: Any) -> Endpoint:
    """``ServiceEndpointInfo`` графа → клиент или сервер службы."""
    return Endpoint(
        node=_node_of(info),
        type_name=str(info.service_type),
        type_hash=hash_text(getattr(info, "service_type_hash", None)),
    )


class TypeWatcher:
    """Таймер на узле консоли: сверяет типы и отдаёт темы с расхождением в ``on_topics``."""

    def __init__(
        self,
        node: Any,
        on_topics: Callable[[tuple[str, ...]], None],
        period_s: float = PERIOD_S,
    ) -> None:
        self._node = node
        self._on_topics = on_topics
        self._log = node.get_logger()
        self._watch = TypeWatch()
        self._scan_failed = False
        self._timer = node.create_timer(period_s, self.tick)

    def tick(self) -> None:
        """Одна сверка. Граф недоступен — строка журнала один раз, узел работает дальше."""
        try:
            found = self.scan()
        except Exception as error:  # noqa: BLE001 — сверка справочная, ронять из-за неё узел нельзя
            if not self._scan_failed:
                self._log.warning(f"quest: сверка типов тем не удалась: {type(error).__name__}: {error}")
            self._scan_failed = True
            return
        self._scan_failed = False
        event = self._watch.observe(found)
        if event is None:
            return
        self._on_topics(self._watch.topics)
        if event.appeared:
            self._log.warning(
                "quest: у консоли и робота разные версии сообщений — эти темы и службы молча не работают: "
                + "; ".join(describe(mismatch) for mismatch in event.appeared)
                + ". Образ консоли и платы робота собраны с разных определений сообщений — соберите образ консоли "
                "с коммита робота (docs/runbooks/quest-site-probe.md, раздел 6)"
            )
        if event.cleared:
            self._log.info("quest: версии сообщений снова совпадают: " + ", ".join(event.cleared))

    def scan(self) -> list[TypeMismatch]:
        """Все темы узла, по которым он и встречные узлы разошлись по типу."""
        node = self._node
        found: list[TypeMismatch] = []
        sides = (
            (FROM_ROBOT, node.subscriptions, node.get_subscriptions_info_by_topic, node.get_publishers_info_by_topic),
            (TO_ROBOT, node.publishers, node.get_publishers_info_by_topic, node.get_subscriptions_info_by_topic),
        )
        for direction, entities, own_infos, other_infos in sides:
            for topic in sorted({entity.topic_name for entity in entities}):
                if topic.startswith(SKIPPED_TOPICS):
                    continue
                own = [endpoint_of(info) for info in own_infos(topic) if self._is_own(info)]
                others = [endpoint_of(info) for info in other_infos(topic) if not self._is_own(info)]
                found.extend(self._mismatches(topic, direction, own, others))
        found.extend(self._scan_services())
        return found

    def _scan_services(self) -> list[TypeMismatch]:
        """Службы, которые узел вызывает и у сервера которых другой тип. Граф Humble об этом не спросить — пусто."""
        node = self._node
        servers_info = getattr(node, "get_servers_info_by_service", None)
        clients_info = getattr(node, "get_clients_info_by_service", None)
        if servers_info is None or clients_info is None:
            return []
        found: list[TypeMismatch] = []
        names = {getattr(client, "service_name", None) or client.srv_name for client in node.clients}
        for name in sorted(names):
            own = [service_endpoint_of(info) for info in clients_info(name) if self._is_own(info)]
            others = [service_endpoint_of(info) for info in servers_info(name) if not self._is_own(info)]
            found.extend(self._mismatches(name, SERVICE, own, others))
        return found

    @staticmethod
    def _mismatches(
        topic: str, direction: str, own: Iterable[Endpoint], others: list[Endpoint]
    ) -> list[TypeMismatch]:
        candidates = (find_mismatch(topic, direction, endpoint, others) for endpoint in own)
        return [mismatch for mismatch in candidates if mismatch is not None][:1]

    def _is_own(self, info: Any) -> bool:
        return info.node_name == self._node.get_name() and info.node_namespace == self._node.get_namespace()


__all__ = ["PERIOD_S", "SKIPPED_TOPICS", "TypeWatcher", "endpoint_of", "hash_text", "service_endpoint_of"]
