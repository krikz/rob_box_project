#!/usr/bin/env python3
"""
operator_admin.py - Операторские инструменты супервизора (ТАРС).

Срез ``operator.admin`` в каталоге — диагностика ROS-системы и контейнеров
без ``docker.sock`` (см. ADR-0051 §6 + docs/architecture/target-operator-agent-and-dialogue.md §6),
а также «межпроцессные» тулзы, которые прокидывают запрос оператора
в другие ноды (issue #2113, TARS 2 metrics panel).

Инструменты:

* :class:`Ros2NodeStatusTool` — состояние критичных ROS2-нод
  (``active``/``missing``) по графу ноды-владельца
  (``get_node_names_and_namespaces``): без процесса ``ros2 node list`` и без
  демона ros2cli. Граф не прочитан — отказ, а не «все ноды missing» (#5528).
* :class:`ReadLogsTool` — логи конкретной ноды из ``/rosout`` (ROS-side)
  плюс HTTP-запрос к Loki ``/loki/api/v1/query_range`` для контейнеров.
  Через :func:`rob_box_voice.utils.redact.redact_upstream_body` —
  обязательная санитизация перед выдачей агенту.
* :class:`ContainerStatusTool` — restart-count/CPU/RAM/uptime контейнеров
  через Prometheus ``/api/v1/query`` (cAdvisor уже отдаёт метрики).
* :class:`ShowMetricsTool` (issue #2113, #2184) — публикует запрос в топик
  ``/avatar/tars/panel_request``, на который подписан
  :class:`rob_box_supervisor.tars_panel.TarsPanelDispatcher`, и ЖДЁТ ответа
  в ``/avatar/tars/panel_data``: dispatcher выполняет запрос в
  Prometheus/Loki и отдаёт реальные ряды точек (их же рисует Quest-клиент
  на экране TARS 2). Тул возвращает LLM последние значения, чтобы ТАРС
  называл числа, а не рапортовал об открытии панели.

Все четыре ``execution_type = ToolExecutionType.MEDIUM`` (2-10s): зависят от
сетевых вызовов и ROS-discovery. ``read_only=True``.
"""

from __future__ import annotations

import json
import logging
import os
import re
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from typing import Any, Dict, List, Optional, Sequence, Tuple

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType

# Локальный TYPE_CHECKING-импорт ROS-типов, чтобы unit-тесты на CI без
# rclpy не падали на этапе импорта модуля. Сам импорт для создания
# publisher'а / String() сообщения делается в ``__init__`` и ``execute``
# соответственно.
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from std_msgs.msg import String

# ----------------------------------------------------------------------------
# Module-level logger (не зависит от ROS 2 — грейсфул degrade в юнит-тестах).
# ----------------------------------------------------------------------------

_LOG = logging.getLogger(__name__)


# ----------------------------------------------------------------------------
# Defaults — overridable через env / конфиг.
# ----------------------------------------------------------------------------

# Стек мониторинга (docker/monitoring/docker-compose.yaml) живёт НЕ рядом с
# нодами: Prometheus/Loki/Grafana подняты на build-машине katana (192.168.2.122)
# в host-сети, а voice-assistant / avatar-supervisor крутятся на Vision Pi
# тоже в host-сети. Docker-DNS между ними нет — старые дефолты
# ``http://prometheus:9090`` / ``http://loki:3100`` с робота не резолвились
# вообще (проверено 08.09.2026: env PROMETHEUS_URL/LOKI_URL в контейнерах не
# задан ни одной строкой compose), из-за чего молча не работали ещё
# ``container_status`` и ``read_logs(source=loki)``. Прямой адрес katana
# отвечает из контейнера avatar-supervisor: /-/healthy → 200.
_DEFAULT_LOKI_URL = os.environ.get("LOKI_URL", "http://192.168.2.122:3100")
_DEFAULT_PROM_URL = os.environ.get("PROMETHEUS_URL", "http://192.168.2.122:9090")
# Таймаут HTTP-запросов — на Pi4 локальные сервисы отвечают <200ms,
# ставим 2s (запас на cold-cache PromQL и медленный Loki).
_HTTP_TIMEOUT_SEC = float(os.environ.get("OPERATOR_ADMIN_HTTP_TIMEOUT", "2.0"))
# Объём ``read_logs`` (PR-13b #3708, решение Шифу 23.10 «регаем»): ответ ТАРС уходит в шлем и в Telegram (сообщение
# ≤ 4096 символов) — не больше ``LOG_LINES_MAX`` строк, строка ≤ ``LOG_LINE_CHARS_MAX``, всего ≤ ``LOG_TOTAL_CHARS_MAX``
# (при переполнении отбрасываются старые строки).
LOG_LINES_MAX = 30
LOG_LINE_CHARS_MAX = 300
LOG_TOTAL_CHARS_MAX = 3000
#: Текст строки, когда редактор секретов недоступен: логи без редакции до LLM не уходят (fail closed).
LOG_REDACTION_UNAVAILABLE = "[строка скрыта: редакция секретов недоступна]"
#: Окно ``read_logs`` в минутах: по умолчанию и предел. Владелец 16.12.2026 (TG 15:07Z «дать доступ к логам тарсу»):
#: «почему ты меня не услышал» - это четверть часа назад, а окно было жёстко 5 минут.
LOG_WINDOW_MIN_DEFAULT = 5
LOG_WINDOW_MIN_MAX = 60
#: Фильтр ``contains``: слов не больше, букв в слове не больше (на каждое слово - свой LogQL-фильтр строк).
LOG_FILTER_WORDS_MAX = 5
LOG_FILTER_WORD_CHARS_MAX = 40
#: Метасимволы RE2 (регулярки Loki): в слове фильтра экранируются - слово ищется буквально.
_RE2_META = frozenset("\\.+*?()|[]{}^$")

# Дефолтный список нод — синхронизирован с
# rob_box_perception/utils/node_monitor.py::NodeAvailabilityMonitor.__init__.
# Когда обе ноды (ТАРС и monitor) стартуют в одном контейнере — operator.admin
# должен отдавать тот же список, что и monitor.
_DEFAULT_EXPECTED_NODES: List[str] = [
    "/audio_node",
    "/stt_node",
    "/tts_node",
    "/dialog_node",
    "/context_aggregator",
    "/camera/camera",
    "/lslidar_driver_node",
    "/rtabmap/rtabmap",
]
# ----------------------------------------------------------------------------
# Helpers (HTTP + rclpy probe)
# ----------------------------------------------------------------------------


def _http_get_json(url: str, params: Optional[Dict[str, str]] = None) -> Optional[Dict[str, Any]]:
    """Минимальный HTTP-GET c JSON-ответом, без requests (уменьшаем зависимости).

    Возвращает ``None`` при любой сетевой/HTTP-ошибке: вызывающий код отдаёт
    оператору честный ``unavailable`` вместо hardcoded ответа.
    """
    target = url
    if params:
        # ``urlencode`` с ``doseq=True`` поддерживает list-valued params
        # (Loki принимает несколько ``{label=...}`` в одном query).
        target = f"{url}?{urllib.parse.urlencode(params, doseq=True)}"
    try:
        req = urllib.request.Request(target, headers={"Accept": "application/json"})
        with urllib.request.urlopen(req, timeout=_HTTP_TIMEOUT_SEC) as resp:  # noqa: S310 — operator.env only
            raw = resp.read()
    except (urllib.error.URLError, TimeoutError, OSError) as exc:
        _LOG.debug("HTTP %s failed: %s", target, exc)
        return None
    try:
        return json.loads(raw.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        _LOG.debug("HTTP %s: bad JSON: %s", target, exc)
        return None


def _probe_ros_node_names(node: Any) -> Optional[List[str]]:
    """Полные имена ROS2-нод из графа ноды-владельца, как их печатает ``ros2 node list``.

    Возвращает ``None``, если графа нет: нода не передана, у неё нет
    ``get_node_names_and_namespaces`` или вызов упал. Тогда тул отвечает отказом
    «граф не прочитан»: о нодах сказать нечего.

    До #5528 здесь стоял вызов ``rclpy.get_node_names(node=node)``. Такой функции в
    ``rclpy`` нет (она в ``ros2node.api``): ``AttributeError`` гасился, и тул всегда
    уходил в запасную ветку. Формула полного имени — та же, что в ``ros2node.api``.
    """
    if node is None:
        return None
    try:
        pairs = node.get_node_names_and_namespaces()
        return [namespace + ("" if namespace.endswith("/") else "/") + name for name, namespace in pairs]
    except Exception as exc:  # noqa: BLE001 — rclpy бросает разное
        _LOG.debug("get_node_names_and_namespaces failed: %s", exc)
        return None


# ----------------------------------------------------------------------------
# ros2_node_status
# ----------------------------------------------------------------------------


class Ros2NodeStatusTool(MCPTool):
    """Статус ROS2-нод из operator-среза.

    Возвращает категории ``active``/``missing`` для каждой ожидаемой ноды
    (``failed`` всегда пуст: один снимок графа падение от отсутствия не отличает).
    Список ожидаемых нод — параметр ``nodes`` (опционально), иначе берётся дефолт
    из константы ``_DEFAULT_EXPECTED_NODES``.
    """

    @property
    def name(self) -> str:
        return "ros2_node_status"

    @property
    def llm_visible(self) -> bool:
        # ТАРС-только (ADR-0051 §6, #2001): личность эти тулы не видит.
        return False

    @property
    def telegram_visible(self) -> bool:
        # #4516: пульт Telegram - админка (решение Шифу 06.11): те же тулы чтения, что у ТАРС
        return True

    @property
    def slice(self) -> str:
        # срез ``operator.admin`` (slice_policy.yaml): по нему тул виден оператору (ADR-0150 §9.3, PR-13b)
        return "operator.admin"

    @property
    def description(self) -> str:
        return (
            "Получить статус ROS2-нод робота (active/missing/failed). "
            "Используй когда нужно понять, поднялась ли нода (например, "
            "'нода stt_node не работает' или 'проверь audio_node')."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="nodes",
                type="array",
                description=(
                    "Опциональный список ROS2-нод для проверки. Если пусто — "
                    "используется дефолтный список критичных нод системы."
                ),
                required=False,
                items=MCPToolParameter(
                    name="node",
                    type="string",
                    description="Полное имя ROS2-ноды с ведущим слэшем.",
                ),
            ),
        ]

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.MEDIUM

    @property
    def read_only(self) -> bool:
        return True

    def execute(self, nodes: Optional[List[str]] = None) -> MCPToolResult:
        self.log_info("Запрос статуса ROS2-нод")
        expected = list(nodes) if nodes else list(_DEFAULT_EXPECTED_NODES)

        # Граф ноды-владельца: без subprocess и без демона ros2cli.
        live = _probe_ros_node_names(self.node)
        if live is None:
            # Граф не прочитан: о нодах сказать нечего. До #5528 здесь стоял ответ из кеша
            # ``node._node_availability_monitor``. Этот атрибут никто не ставит, и тул отвечал
            # success=True, «active=0, missing=N»: оператор слышал «все ноды пропали», когда
            # их просто не удалось спросить.
            return MCPToolResult(
                success=False,
                data={"graph_unavailable": True},
                error="Граф ROS2 не прочитан: список нод недоступен, состояние нод неизвестно.",
            )

        # Построить статус по live-списку: всё что есть — active,
        # чего нет — missing (без 'failed', т.к. один снапшот не отличает).
        live_set = set(live)
        active = [n for n in expected if n in live_set]
        missing = [n for n in expected if n not in live_set]
        summary = {
            "total": len(expected),
            "active": len(active),
            "missing": len(missing),
            "failed": 0,  # требует серии снапшотов
            "active_list": active,
            "missing_list": missing,
            "failed_list": [],
        }
        return MCPToolResult(
            success=True,
            data=summary,
            message=(
                f"ROS2-ноды: active={len(active)}/{len(expected)}, "
                f"missing={len(missing)}"
            ),
        )


# ----------------------------------------------------------------------------
# read_logs
# ----------------------------------------------------------------------------


class ReadLogsTool(MCPTool):
    """Читать логи контейнера или ROS2-ноды (Loki) либо кеш ``/rosout``.

    Два источника:

    * ``source="loki"`` (по умолчанию): HTTP-запрос ``/loki/api/v1/query_range`` — строки контейнера за
      ``minutes`` минут (по умолчанию :data:`LOG_WINDOW_MIN_DEFAULT`, не больше :data:`LOG_WINDOW_MIN_MAX`),
      ``contains`` - только строки со всеми этими словами (без учёта регистра). ``node`` - подстрока имени
      контейнера; контейнера с таким именем нет - ищется ROS-нода по строкам всех контейнеров (``[stt_node``),
      нет и её - отказ со списком контейнеров (``known_containers``), чтобы ТАРС повторил с верным именем
      (16.12.2026: ТАРС спросил «personality» и получил «0 строк»).
    * ``source="rosout"``: локальный кеш
      :class:`rob_box_perception.health_monitor.HealthMonitor` — даёт
      точно-по-ноде ERROR/WARN за последние ~20 событий.

    Перед возвратом — обязательный прогон через ``redact_upstream_body``
    (DEEPSEEK_API_KEY и др. лежат рядом, deepseek.py:190 дампит контекст
    в stderr — Issue #6 архитектуры §6.3).
    """

    @property
    def name(self) -> str:
        return "read_logs"

    @property
    def llm_visible(self) -> bool:
        # ТАРС-только (ADR-0051 §6, #2001): личность эти тулы не видит.
        return False

    @property
    def telegram_visible(self) -> bool:
        # #4516: пульт Telegram - админка (решение Шифу 06.11): те же тулы чтения, что у ТАРС
        return True

    @property
    def slice(self) -> str:
        # срез ``operator.admin`` (slice_policy.yaml): по нему тул виден оператору (ADR-0150 §9.3, PR-13b)
        return "operator.admin"

    @property
    def description(self) -> str:
        return (
            "Прочитать логи (журнал) контейнера или ROS2-ноды из Loki: свежие строки за последние minutes минут, "
            "contains - только строки с этими словами. Звать на 'покажи логи stt_node', 'что в логах "
            "voice-assistant за 10 минут', 'почему ты меня не услышал - глянь в логах' (node='voice-assistant', "
            "contains='operator-вейка', minutes=15). Где что: голос, STT, слова вызова, Личность, mcp_server - "
            "контейнер voice-assistant; ТАРС - avatar-supervisor; навигация - nav2; лица - vision-face. "
            "Отказ с known_containers - такого имени нет: повтори с именем из списка. Строки пересказывай "
            "коротко, не зачитывай подряд."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="node",
                type="string",
                description="Имя ROS2-ноды или контейнера для чтения логов.",
                required=True,
            ),
            MCPToolParameter(
                name="source",
                type="string",
                description=(
                    "'loki' (по умолчанию) — логи контейнера через Loki; "
                    "'rosout' — локальный кеш /rosout health_monitor'а."
                ),
                required=False,
                enum=["rosout", "loki"],
            ),
            MCPToolParameter(
                name="limit",
                type="integer",
                description="Максимум строк (по умолчанию и не больше 30).",
                required=False,
            ),
            MCPToolParameter(
                name="minutes",
                type="integer",
                description="За сколько последних минут читать (по умолчанию 5, не больше 60). Только для loki.",
                required=False,
            ),
            MCPToolParameter(
                name="contains",
                type="string",
                description=(
                    "Только строки, где есть все эти слова (через пробел, без учёта регистра): "
                    "'operator-вейка', 'error', 'personality_task'. Только для loki."
                ),
                required=False,
            ),
        ]

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.MEDIUM

    @property
    def read_only(self) -> bool:
        return True

    def execute(
        self,
        node: str,
        source: str = "loki",
        limit: Optional[int] = None,
        minutes: Optional[int] = None,
        contains: Optional[str] = None,
    ) -> MCPToolResult:
        self.log_info(f"Чтение логов: node={node} source={source} minutes={minutes} contains={contains!r}")
        try:
            lines = max(1, min(int(limit or LOG_LINES_MAX), LOG_LINES_MAX))
        except (TypeError, ValueError):
            lines = LOG_LINES_MAX
        if source == "rosout":
            return self._read_rosout(node, lines)
        return self._read_loki(node, lines, _log_window_minutes(minutes), _log_filter_words(contains))

    # ------------------------------------------------------------------

    def _read_rosout(self, node: str, limit: int) -> MCPToolResult:
        """Локальный кеш health_monitor'а — ERROR/WARN для указанной ноды."""
        # Ищем HealthMonitor по известному атрибуту — воркер тула регистрирует
        # его в ``self.node._health_monitor`` (см. operator_node main()).
        monitor = None
        if self.node is not None and hasattr(self.node, "_health_monitor"):
            monitor = getattr(self.node, "_health_monitor", None)

        if monitor is None:
            # честный отказ, а не «успех без строк»: в mcp_server HealthMonitor никто не регистрирует (PR-13b)
            return MCPToolResult(
                success=False,
                data={
                    "node": node,
                    "source": "rosout",
                    "lines": [],
                    "monitor_unavailable": True,
                },
                error=(
                    f"Нет доступа к /rosout на этом узле (HealthMonitor не подключён) — "
                    f"логи {node} так не прочитать; есть source=loki."
                ),
            )

        all_lines = list(getattr(monitor, "errors", [])) + list(getattr(monitor, "warnings", []))
        # Фильтр по имени (msg.name — полное имя ROS2-ноды)
        filtered = [
            entry for entry in all_lines if entry.get("node") == node
        ]
        filtered.sort(key=lambda e: e.get("time", 0), reverse=True)
        lines = filtered[:limit]
        # Санитизация обязательна (§6.3): даже /rosout может нести сообщения
        # от провайдеров LLM, которые любят дампить headers.
        sanitized = _fit_entries([_sanitize_entry(entry) for entry in lines], "msg")
        return MCPToolResult(
            success=True,
            data={
                "node": node,
                "source": "rosout",
                "lines": sanitized,
                "count": len(sanitized),
            },
            message=f"/rosout для {node}: найдено {len(sanitized)} записей",
        )

    def _read_loki(self, service: str, limit: int, minutes: int = 5, words: Sequence[str] = ()) -> MCPToolResult:
        """Строки контейнера (или ROS-ноды по строкам всех контейнеров) из Loki за ``minutes`` минут."""
        # имя - только безопасные символы: в LogQL-селектор не попадёт чужой синтаксис
        name = re.sub(r"[^A-Za-z0-9_.-]", "", service or "")
        if not name:
            return MCPToolResult(success=False, data={"service": service, "lines": []},
                                 error="Не указано имя контейнера для логов")
        end = int(time.time())
        span = ((end - minutes * 60) * 1_000_000_000, end * 1_000_000_000)
        filters = _logql_line_filters(words)
        body = _loki_query(f'{{container=~".*{name}.*"}}' + filters, span, limit)
        if body is None:
            return MCPToolResult(
                success=False,
                data={"service": service, "lines": []},
                error=(
                    f"Loki недоступен ({_DEFAULT_LOKI_URL}); "
                    f"невозможно получить логи контейнера {service}"
                ),
            )
        lines, matched, known = _loki_lines(body, service, limit), "container", None
        if not lines:
            lines, matched, known = _loki_node_fallback(name, filters, span, limit, service)
        data: Dict[str, Any] = {"service": service, "source": "loki", "lines": lines, "count": len(lines),
                                "minutes": minutes, "matched": matched}
        said = f" со словами «{' '.join(words)}»" if words else ""
        if words:
            data["contains"] = " ".join(words)
        if known is not None:
            data["known_containers"] = known
            return MCPToolResult(success=False, data=data, error=(
                f"В Loki нет контейнера или ROS-ноды «{service}»; контейнеры: {', '.join(known)}"))
        return MCPToolResult(success=True, data=data,
                             message=f"Loki {service}: {len(lines)} строк за {minutes} мин{said}")


# ----------------------------------------------------------------------------
# container_status
# ----------------------------------------------------------------------------


class ContainerStatusTool(MCPTool):
    """Метрики контейнеров через Prometheus (cAdvisor backend).

    Запрашивает restart-count, CPU, RAM, uptime для каждого контейнера
    через PromQL. Параллелит три запроса — каждый ~50ms на локальном
    Prometheus'е, суммарно укладывается в MEDIUM-бюджет.

    ``name`` — подстрока имени контейнера/сервиса (используем ``=~``).
    Пусто = все контейнеры (summary).
    """

    @property
    def name(self) -> str:
        return "container_status"

    @property
    def llm_visible(self) -> bool:
        # ТАРС-только (ADR-0051 §6, #2001): личность эти тулы не видит.
        return False

    @property
    def telegram_visible(self) -> bool:
        # #4516: пульт Telegram - админка (решение Шифу 06.11): те же тулы чтения, что у ТАРС
        return True

    @property
    def slice(self) -> str:
        # срез ``operator.admin`` (slice_policy.yaml): по нему тул виден оператору (ADR-0150 §9.3, PR-13b)
        return "operator.admin"

    @property
    def description(self) -> str:
        return (
            "Получить статус контейнеров (restart-count, CPU, RAM, uptime) "
            "через Prometheus/cAdvisor. Используй когда нужно проверить "
            "здоровье контейнеров ('покажи состояние voice-assistant')."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="name",
                type="string",
                description=(
                    "Имя (или подстрока имени) контейнера. Пусто — все контейнеры."
                ),
                required=False,
            ),
        ]

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.MEDIUM

    @property
    def read_only(self) -> bool:
        return True

    def execute(self, name: Optional[str] = None) -> MCPToolResult:
        self.log_info(f"container_status: name={name or '<all>'}")

        # Три независимых PromQL-запроса: restart count, CPU rate, memory.
        # Uptime выводим из time() - container_start_time_seconds.
        container_filter = f'name=~".*{name}.*"' if name else 'name=~".+"'

        restart_q = (
            f'sum by (name) (kube_pod_container_status_restarts_total{{{container_filter}}})'
        )
        # Окно 2m — четыре опроса: Prometheus спрашивает робота раз в 30 с (ADR-0180).
        cpu_q = (
            f'sum by (name) (rate(container_cpu_usage_seconds_total{{{container_filter}}}[2m]))'
        )
        mem_q = (
            f'sum by (name) (container_memory_usage_bytes{{{container_filter}}})'
        )
        start_q = (
            f'min by (name) (container_start_time_seconds{{{container_filter}}})'
        )

        url = f"{_DEFAULT_PROM_URL.rstrip('/')}/api/v1/query"
        restart_body = _http_get_json(url, {"query": restart_q})
        cpu_body = _http_get_json(url, {"query": cpu_q})
        mem_body = _http_get_json(url, {"query": mem_q})
        start_body = _http_get_json(url, {"query": start_q})

        # Любой None — частичный успех (Prometheus может отвечать, но один
        # из метрик отсутствует). Возвращаем то что есть + список unavailable.
        unavailable: List[str] = []
        if restart_body is None:
            unavailable.append("restart_count")
        if cpu_body is None:
            unavailable.append("cpu_rate")
        if mem_body is None:
            unavailable.append("memory_usage")
        if start_body is None:
            unavailable.append("start_time")

        # Полностью недоступен Prometheus — fail честно.
        if len(unavailable) == 4:
            return MCPToolResult(
                success=False,
                data={"containers": []},
                error=(
                    f"Prometheus недоступен ({_DEFAULT_PROM_URL}); "
                    f"container_status невозможно получить"
                ),
            )

        containers = _containers_from((
            ("restart_count", restart_body),
            ("cpu_rate_per_sec", cpu_body),
            ("memory_bytes", mem_body),
            ("start_time_unix", start_body),
        ), time.time())
        containers.sort(key=lambda c: c["name"])
        if not containers:
            # Prometheus ответил, но рядов нет (cAdvisor не скрейпится, профиль monitoring выключен) — не «0 контейнеров»
            return MCPToolResult(
                success=False,
                data={"containers": [], "unavailable_metrics": unavailable},
                error=f"Prometheus ({_DEFAULT_PROM_URL}) не знает метрик контейнеров{f' {name}' if name else ''}",
            )

        return MCPToolResult(
            success=True,
            data={
                "containers": containers,
                "count": len(containers),
                "unavailable_metrics": unavailable,
            },
            message=(
                f"container_status: {len(containers)} контейнеров, "
                f"недоступно метрик: {len(unavailable)}"
            ),
        )


def _containers_from(bodies: Any, now: float) -> List[Dict[str, Any]]:
    """Ряды PromQL по контейнерам (``(ключ, тело ответа)``) → записи контейнеров: метрики сливаются по ``name``."""
    by_name: Dict[str, Dict[str, Any]] = {}
    for metric_key, body in bodies:
        if body is None:
            continue
        for series in body.get("data", {}).get("result", []):
            metric_name = series["metric"].get("name", "<unknown>")
            bucket = by_name.setdefault(metric_name, {"name": metric_name})
            value_raw = series.get("value", [None, "0"])[1]
            try:
                bucket[metric_key] = float(value_raw)
            except (TypeError, ValueError):
                bucket[metric_key] = None
    containers: List[Dict[str, Any]] = []
    for cname, metrics in by_name.items():
        start_ts = metrics.get("start_time_unix")
        restarts = metrics.get("restart_count")
        containers.append({
            "name": cname,
            "restart_count": int(restarts) if restarts is not None else None,
            "cpu_rate_per_sec": metrics.get("cpu_rate_per_sec"),
            "memory_bytes": metrics.get("memory_bytes"),
            "uptime_sec": max(0.0, now - start_ts) if start_ts else None,
        })
    return containers


# ----------------------------------------------------------------------------
# Sanitization — обязательная (§6.3 архитектуры).
# ----------------------------------------------------------------------------


def _sanitize_text(text: str) -> str:
    """Прогнать текст через redact-цепочку, fallback на regex passthrough.

    Issue #1998 §6.3: даже /rosout и Loki-контейнерные логи могут
    нести ``DEEPSEEK_API_KEY=...`` / ``Authorization: Bearer ...`` /
    bare JWT. Поэтому прогоняем **обе** функции:

    1. :func:`redact_upstream_body` — заголовки и JSON-поля (LLM-стек).
    2. :func:`redact_log_text` — env-var ``KEY=VALUE`` / CLI ``--flag=``
       / bare JWT и vendor-prefixed токены (``sk-``, ``ghp_``, ``xoxb-``).

    Идемпотентно: повторный прогон по уже реднутому тексту даёт тот же
    результат (важно — некоторые upstream-и уже маскируют часть полей
    сами, наш слой должен быть устойчив к этому).
    """
    try:
        # Локальный импорт — утилита живёт в rob_box_voice, чтобы не
        # зависеть от него жёстко на уровне тула.
        from rob_box_voice.utils.redact import (
            redact_log_text,
            redact_upstream_body,
        )
        return redact_log_text(redact_upstream_body(text))
    except ImportError:
        # без редактора строка до LLM не уходит: ответ ТАРС читается в шлеме и в Telegram (PR-13b)
        return LOG_REDACTION_UNAVAILABLE


def _fit_entries(entries: List[Dict[str, Any]], field: str) -> List[Dict[str, Any]]:
    """Строки лога в объём ответа: каждая ≤ ``LOG_LINE_CHARS_MAX``, всего ≤ ``LOG_TOTAL_CHARS_MAX`` (свежие — первые,
    при переполнении отбрасываются старые)."""
    out: List[Dict[str, Any]] = []
    total = 0
    for entry in entries[:LOG_LINES_MAX]:
        text = str(entry.get(field, ""))
        if len(text) > LOG_LINE_CHARS_MAX:
            text = text[: LOG_LINE_CHARS_MAX - 1] + "…"
        if total + len(text) > LOG_TOTAL_CHARS_MAX:
            break
        total += len(text)
        out.append({**entry, field: text})
    return out


def _sanitize_entry(entry: Dict[str, Any]) -> Dict[str, Any]:
    """Санитизировать одну запись из health_monitor'а (не трогаем node/level/ts)."""
    out = dict(entry)
    if "msg" in out and isinstance(out["msg"], str):
        out["msg"] = _sanitize_text(out["msg"])
    return out


def _log_window_minutes(minutes: Any) -> int:
    """Окно ``read_logs`` в минутах: пусто или мусор - :data:`LOG_WINDOW_MIN_DEFAULT`, всегда 1..:data:`LOG_WINDOW_MIN_MAX`."""
    try:
        value = int(minutes or LOG_WINDOW_MIN_DEFAULT)
    except (TypeError, ValueError):
        value = LOG_WINDOW_MIN_DEFAULT
    return max(1, min(value, LOG_WINDOW_MIN_MAX))


def _log_filter_words(contains: Any) -> List[str]:
    """Слова фильтра ``contains``: без обратных кавычек и непечатных символов, не больше :data:`LOG_FILTER_WORDS_MAX`
    слов по :data:`LOG_FILTER_WORD_CHARS_MAX` букв."""
    words = []
    for raw in str(contains or "").split():
        word = "".join(ch for ch in raw if ch != "`" and ch.isprintable())[:LOG_FILTER_WORD_CHARS_MAX]
        if word:
            words.append(word)
    return words[:LOG_FILTER_WORDS_MAX]


def _logql_line_filters(words: Sequence[str]) -> str:
    """LogQL-фильтры строк: на каждое слово ``|~ `(?i)слово` `` - строка со всеми словами, без учёта регистра.
    Метасимволы RE2 экранированы (слово ищется буквально), сырая строка в обратных кавычках: кавычки и слэши слова
    синтаксис запроса не ломают, а самих обратных кавычек в словах нет (:func:`_log_filter_words`)."""
    return "".join(
        " |~ `(?i)" + "".join("\\" + ch if ch in _RE2_META else ch for ch in word) + "`" for word in words
    )


def _loki_url(path: str) -> str:
    return f"{_DEFAULT_LOKI_URL.rstrip('/')}{path}"


def _loki_query(query: str, span: Tuple[int, int], limit: int) -> Optional[Dict[str, Any]]:
    """``query_range`` за ``span`` (нс), свежие строки первыми; ``None`` - Loki недоступен."""
    params = {"query": query, "start": str(span[0]), "end": str(span[1]), "limit": str(limit), "direction": "backward"}
    return _http_get_json(_loki_url("/loki/api/v1/query_range"), params)


def _loki_lines(body: Dict[str, Any], service: str, limit: int) -> List[Dict[str, Any]]:
    """Строки ответа ``query_range`` (``data.result[*].values``): санитизированы, свежие первыми, в объёме ответа."""
    lines: List[Dict[str, Any]] = []
    for stream in body.get("data", {}).get("result", []):
        container = stream.get("stream", {}).get("container", service)
        for ts_ns, raw in stream.get("values", []):  # срез - после общей сортировки: свежие из всех потоков
            lines.append({"ts": ts_ns, "service": service, "container": container, "line": _sanitize_text(raw)})
    lines.sort(key=lambda x: x["ts"], reverse=True)
    return _fit_entries(lines[:limit], "line")


def _loki_containers(span: Tuple[int, int]) -> Optional[List[str]]:
    """Имена контейнеров, что писали в Loki за ``span``; ``None`` - список не получен."""
    body = _http_get_json(_loki_url("/loki/api/v1/label/container/values"), {"start": str(span[0]), "end": str(span[1])})
    values = body.get("data") if isinstance(body, dict) else None
    return sorted(str(value) for value in values) if isinstance(values, list) else None


def _loki_node_fallback(
    name: str, filters: str, span: Tuple[int, int], limit: int, service: str
) -> Tuple[List[Dict[str, Any]], str, Optional[List[str]]]:
    """Контейнер не дал строк: ``(строки, matched, known_containers)``. Контейнер с таким именем есть или список
    не получен - строк в окне просто нет. Нет - ``name`` как ROS-нода: её строки (``[stt_node-5] [stt_node]: …``)
    во всех контейнерах; нет и их - список контейнеров для повтора с верным именем."""
    containers = _loki_containers(span)
    if containers is None or any(name.lower() in container.lower() for container in containers):
        return [], "container", None
    body = _loki_query(f'{{container=~".+"}} |= "[{name}"' + filters, span, limit)
    lines = _loki_lines(body, service, limit) if body is not None else []
    return (lines, "node", None) if lines else ([], "none", containers)


# ----------------------------------------------------------------------------
# show_metrics (issue #2113 / TARS 2 metrics panel)
# ----------------------------------------------------------------------------
#
# Контракт входа/выхода зафиксирован в
# ``rob_box_supervisor.tars_panel.TarsPanelDispatcher`` (issue #2113):
#
# * ``/avatar/tars/panel_request`` (sub) — JSON ``{"request_id": str,
#   "query": str, "datasource": "prometheus"|"loki"}``;
# * ``/avatar/tars/panel_url`` (pub) — JSON ``{"request_id": str,
#   "url": str, "status": "ok"|"error", "error": str?}``.
#
# Этот тул — MCP-обёртка первой части конвейера: публикует запрос, и
# сразу возвращает LLM короткий текстовый статус («Опубликовал запрос»).
# Сам URL собирает ``TarsPanelDispatcher`` и публикует в ``/avatar/tars/panel_url``
# отдельно — Quest-клиент уже подписан на этот топик.
#
# Грейсфул degrade: если нода не ROS (юнит-тесты без rclpy) —
# ``execute()`` возвращает ``success=False`` с понятным сообщением,
# вместо AttributeError. Это согласуется с ADR-0018 (честный FAIL).


# Поддерживаемые datasource'ы — те же, что и в TarsPanelDispatcher
# (см. _DATASOURCE_PATH в ``rob_box_supervisor.tars_panel``). Дублируем
# список здесь, чтобы тул умел валидировать ``datasource`` ДО публикации
# (TARS panel dispatcher всё равно их проверит и опубликует status=error
# при неизвестном — но мы экономим round-trip и не шумим в логе
# ``/avatar/tars/panel_request`` с заведомо битыми запросами).
_SHOW_METRICS_DATASOURCES = ("prometheus", "loki")

# Сколько ждём ответ супервизора на ``/avatar/tars/panel_data``.
# TarsPanelDispatcher ходит в Prometheus по HTTP (таймаут 5s) в отдельном
# потоке, так что 8s покрывают худший случай с запасом на ROS-доставку.
# Ожидание — не роскошь: без него LLM получал «опубликовал запрос» и бодро
# сообщал оператору «открыл дрейф CPU», даже когда метрики не существует и
# панель оставалась пустой (issue #2184, ADR-0018).
_SHOW_METRICS_TIMEOUT_SEC = float(
    os.environ.get("SHOW_METRICS_TIMEOUT", "8.0")
)


def _latest_values(series: Any) -> Dict[str, Any]:
    """Последнее значение каждого ряда — то, что ТАРС называет голосом.

    Для Loki рядов нет, есть строки: тогда отдаём пусто, а LLM опирается на
    ``message``. Формат ряда — контракт ``/avatar/tars/panel_data``
    (``{"name", "labels", "points": [[ts, value], …]}``).
    """
    out: Dict[str, Any] = {}
    if not isinstance(series, list):
        return out
    for item in series[:6]:
        if not isinstance(item, dict):
            continue
        points = item.get("points")
        if not isinstance(points, list) or not points:
            continue
        last = points[-1]
        try:
            out[str(item.get("name") or "series")] = float(last[1])
        except (TypeError, ValueError, IndexError):
            continue
    return out


class ShowMetricsTool(MCPTool):
    """Публикация LLM tool-call ``show_metrics`` в ``/avatar/tars/panel_request``.

    Используется оператором (ТАРС, через ``/mcp/execute``) — показать
    операторский мониторинг (Grafana) на боковом экране TARS 2
    (Captain Bridge в Quest-клиенте). Тонкая обёртка над двумя топиками:

    * in:  ``query`` (PromQL/LogQL) + опциональный ``datasource``;
    * out: запрос в ``/avatar/tars/panel_request``, ответ с URL — в
      ``/avatar/tars/panel_url`` (в Quest).

    Сама сборка URL — в :class:`rob_box_supervisor.tars_panel.TarsPanelDispatcher`
    (его публикация в ``/avatar/tars/panel_url`` уже подписана
    Quest-клиентом, см. ADR-0060). Этот тул ничего не знает про
    Grafana/Prometheus — только шлёт запрос и ждёт ответа через ROS-шину.
    """

    @property
    def name(self) -> str:
        return "show_metrics"

    @property
    def llm_visible(self) -> bool:
        # ТАРС-только (#2113/#2184): личность эти тулы не видит.
        return False

    @property
    def description(self) -> str:
        return (
            "Показать телеметрию робота на боковом экране TARS 2 "
            "(Captain Bridge) и получить её значения. Тул выполняет запрос "
            "в Prometheus (метрики) или Loki (логи) и возвращает последние "
            "значения — отвечай оператору ИМИ, а не фразой «открыл панель». "
            "Используй когда просят показать графики, метрики, логи, CPU, "
            "память, latency, ошибки ('покажи дрейф CPU', 'открой ошибки "
            "stt_node'). Рабочие запросы: "
            "'rate(process_cpu_seconds_total[5m])' — CPU, "
            "'process_resident_memory_bytes' — RAM, 'up' — живость "
            "экспортеров, 'rate(voice_llm_request_duration_seconds_sum[5m]) "
            "/ rate(voice_llm_request_duration_seconds_count[5m])' — "
            "задержка LLM. Простые слова ('cpu', 'память', 'latency') тоже "
            "принимаются — они резолвятся по живому каталогу метрик."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="query",
                type="string",
                description=(
                    "PromQL-выражение (напр. "
                    "'rate(process_cpu_seconds_total[5m])'), LogQL-запрос "
                    "(напр. '{job=\"voice\"}') или простое слово-метрика "
                    "('cpu', 'память', 'latency'). Обязательный."
                ),
                required=True,
            ),
            MCPToolParameter(
                name="datasource",
                type="string",
                description=(
                    "Источник телеметрии: 'prometheus' (default) или 'loki'."
                ),
                required=False,
                enum=list(_SHOW_METRICS_DATASOURCES),
                default="prometheus",
            ),
        ]

    @property
    def telegram_visible(self) -> bool:
        # #4516: пульт Telegram - админка (решение Шифу 06.11): те же тулы чтения, что у ТАРС
        return True

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2 + issue #2113 (TARS 2 metrics).
        # Диагностика/визуализация для оператора — operator.admin.
        return "operator.admin"

    @property
    def execution_type(self) -> ToolExecutionType:
        # Не FAST: тул ждёт, пока супервизор реально сходит в Prometheus/Loki
        # и вернёт данные в ``/avatar/tars/panel_data`` (до
        # _SHOW_METRICS_TIMEOUT_SEC). Это цена честного ответа оператору.
        return ToolExecutionType.MEDIUM

    @property
    def read_only(self) -> bool:
        return True

    def __init__(self, node: Optional[Any] = None) -> None:
        super().__init__(node)
        # Publisher создаём ТОЛЬКО если есть ROS-нода. В юнит-тестах
        # передают ``node=Mock()`` без ``create_publisher`` — поэтому
        # сначала проверяем, что у node есть соответствующий атрибут.
        # Если нет — ``self._panel_request_pub`` останется ``None``,
        # и ``execute()`` вернёт честный ``success=False`` вместо
        # падения (ADR-0018).
        self._panel_request_pub: Optional[Any] = None
        # request_id → результат из /avatar/tars/panel_data. Ключи чистим
        # сразу после чтения — словарь не растёт (одна запись на вызов).
        self._pending: Dict[str, Dict[str, Any]] = {}
        self._pending_events: Dict[str, threading.Event] = {}
        self._pending_lock = threading.Lock()
        if node is not None and hasattr(node, "create_publisher"):
            from std_msgs.msg import String  # noqa: PLC0415 — локальный импорт

            self._panel_request_pub = node.create_publisher(
                String, "/avatar/tars/panel_request", 10
            )
            # Обратный канал: супервизор публикует сюда данные, которые
            # реально приехали из Prometheus/Loki. Подписка — в СВОЕЙ
            # ReentrantCallbackGroup: execute() блокируется на Event, и с
            # MultiThreadedExecutor (см. mcp_server._make_executor) callback
            # должен уметь отработать в другом потоке, иначе получим дедлок.
            if hasattr(node, "create_subscription"):
                try:
                    group = None
                    try:
                        from rclpy.callback_groups import (  # noqa: PLC0415
                            ReentrantCallbackGroup,
                        )

                        group = ReentrantCallbackGroup()
                    except ImportError:
                        pass  # стенд без rclpy — подписка всё равно нужна
                    kwargs = {"callback_group": group} if group is not None else {}
                    node.create_subscription(
                        String,
                        "/avatar/tars/panel_data",
                        self._on_panel_data,
                        10,
                        **kwargs,
                    )
                except Exception as exc:  # noqa: BLE001
                    # Без обратного канала тул продолжает работать — просто
                    # честно сообщит о таймауте вместо конкретных чисел.
                    _LOG.warning(
                        f"show_metrics: panel_data subscription failed: {exc}"
                    )

    def _on_panel_data(self, msg: Any) -> None:
        """Результат от TarsPanelDispatcher → разбудить ждущий execute()."""
        try:
            payload = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError, AttributeError):
            return
        if not isinstance(payload, dict):
            return
        request_id = str(payload.get("request_id") or "")
        if not request_id:
            return
        with self._pending_lock:
            event = self._pending_events.get(request_id)
            if event is None:
                return  # чужой/протухший запрос — не наш вызов
            self._pending[request_id] = payload
        event.set()

    def _arm_panel_data(self, request_id: str) -> "threading.Event":
        """Подписаться на свой ``request_id`` ДО публикации запроса.

        Порядок важен: супервизор на быстром кэше отвечает раньше, чем
        execute() успевает дойти до ожидания, — если регистрировать Event
        после publish, ответ уходит в никуда и тул врёт про таймаут.
        """
        event = threading.Event()
        with self._pending_lock:
            self._pending_events[request_id] = event
        return event

    def _await_panel_data(
        self, request_id: str, event: "threading.Event", timeout: float
    ) -> Optional[Dict[str, Any]]:
        """Дождаться ``panel_data`` с нашим ``request_id`` (или None)."""
        try:
            if not event.wait(timeout):
                return None
            with self._pending_lock:
                return self._pending.get(request_id)
        finally:
            with self._pending_lock:
                self._pending_events.pop(request_id, None)
                self._pending.pop(request_id, None)

    def execute(
        self,
        query: str,
        datasource: str = "prometheus",
    ) -> MCPToolResult:
        """Опубликовать запрос в ``/avatar/tars/panel_request``.

        Возвращает короткий статус — LLM проговорит его оператору
        («Готово, открыл панель на TARS 2»). Сам URL собирает
        ``TarsPanelDispatcher`` в ``rob_box_supervisor.tars_panel``
        и публикует в ``/avatar/tars/panel_url`` (на этот топик уже
        подписан Quest-клиент).
        """
        query = (query or "").strip()
        datasource = (datasource or "prometheus").strip().lower() or "prometheus"

        # Валидация — ДО публикации, чтобы не зашумлять шину заведомо
        # битыми запросами. TarsPanelDispatcher их всё равно отвергнет,
        # но мы экономим round-trip и держим поведение консистентным
        # с ``MCPTool.validate_parameters`` (тул уже проверил, что
        # ``query`` непустой).
        if not query:
            return MCPToolResult(
                success=False,
                error="query is required",
            )
        if datasource not in _SHOW_METRICS_DATASOURCES:
            return MCPToolResult(
                success=False,
                error=f"unsupported datasource: {datasource!r}",
            )

        self.log_info(
            f"show_metrics: datasource={datasource}, query={query[:64]!r}"
        )

        # 8-hex request_id — совпадает с TarsPanelDispatcher (uuid4 hex).
        # Корреляция между запросом и публикацией URL в
        # ``/avatar/tars/panel_url`` нужна только для дедупа в
        # Quest-клиенте (issue #2113 §«request_id»).
        request_id = uuid.uuid4().hex[:8]
        if self._panel_request_pub is None:
            # Нода без ROS (юнит-тест без rclpy.create_publisher) — честный
            # отказ вместо AttributeError. ADR-0018: «честный FAIL лучше
            # красивого PASS».
            return MCPToolResult(
                success=False,
                data={"request_id": request_id},
                error=(
                    "ROS publisher недоступен: /avatar/tars/panel_request "
                    "не опубликован (node без create_publisher)"
                ),
            )

        event = self._arm_panel_data(request_id)
        try:
            from std_msgs.msg import String  # noqa: PLC0415 — локальный импорт

            payload = String()
            payload.data = json.dumps(
                {
                    "request_id": request_id,
                    "query": query,
                    "datasource": datasource,
                },
                ensure_ascii=False,
            )
            self._panel_request_pub.publish(payload)
        except Exception as exc:  # noqa: BLE001
            self._await_panel_data(request_id, event, 0.0)  # снять регистрацию
            return MCPToolResult(
                success=False,
                data={"request_id": request_id},
                error=f"publish failed: {exc}",
            )

        result = self._await_panel_data(
            request_id, event, _SHOW_METRICS_TIMEOUT_SEC
        )
        if result is None:
            # Супервизор не ответил: либо avatar-supervisor лежит, либо
            # TarsPanelDispatcher не поднялся. Врать «открыл» нельзя —
            # оператор будет смотреть в пустой экран (ADR-0018).
            return MCPToolResult(
                success=False,
                data={
                    "request_id": request_id,
                    "datasource": datasource,
                    "query": query,
                },
                error=(
                    f"avatar_supervisor не ответил за {_SHOW_METRICS_TIMEOUT_SEC:.0f}s "
                    "(/avatar/tars/panel_data). Панель TARS 2 не обновилась."
                ),
            )

        status = str(result.get("status") or "error")
        summary = str(result.get("summary") or "")
        series = result.get("series") or result.get("lines") or []
        data = {
            "request_id": request_id,
            "datasource": datasource,
            "query": result.get("query") or query,
            "status": status,
            "series_count": len(series) if isinstance(series, list) else 0,
            "url": result.get("url", ""),
            "note": result.get("note", ""),
            "available": result.get("available", []),
            # Последние значения — чтобы LLM мог назвать числа голосом, а не
            # пересказывать факт открытия панели.
            "latest": _latest_values(series),
        }
        if status == "error":
            return MCPToolResult(
                success=False,
                data=data,
                error=str(result.get("error") or summary or "unknown error"),
            )
        # status == "empty" — это не сбой тракта, а честный «данных нет»:
        # success=True, но message прямо говорит об этом, чтобы LLM не
        # придумал цифры.
        return MCPToolResult(success=True, data=data, message=summary)