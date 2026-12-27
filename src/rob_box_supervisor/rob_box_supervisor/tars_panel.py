"""Панель метрик TARS 2: запрос оператора → данные из Prometheus и Loki → шлем (ADR-0085).

Топики, все ``std_msgs/String`` с JSON:

* ``/avatar/tars/panel_request`` (подписка) - запрос тула ``show_metrics`` (``rob_box_mcp_tools``): ``{"request_id",
  "query", "datasource": "prometheus"|"loki"}``.
* ``/avatar/tars/panel_data`` - ответ: ``{"request_id", "status": "ok"|"empty"|"error", "datasource", "query", "title",
  "note", "summary", "series": [{"name", "labels", "points": [[ts, val], …]}], "lines": [{"ts", "line", "labels"}],
  "available", "range_minutes", "url", "error"}``. Шлем рисует ряды сам (``tars2_metrics_panel.ts``), тул отдаёт модели
  последние значения.
* ``/avatar/tars/panel_url`` - только ссылка на тот же запрос в Grafana, для старых сборок шлема.

Что спрашивать, решает :mod:`rob_box_supervisor.metrics_source`; здесь - топики, поток и ответ при любом исходе.
"""

from __future__ import annotations

import json
import logging
import threading
from typing import Any, Callable, Mapping

from std_msgs.msg import String

from rob_box_supervisor.metrics_source import (
    DEFAULT_GRAFANA_URL,
    DEFAULT_LOKI_URL,
    DEFAULT_PROMETHEUS_URL,
    MetricsSource,
    MetricsUnavailable,
    summarize_for_speech,
)

#: Поддерживаемые datasource'ы. Держится в синхроне с
#: ``_SHOW_METRICS_DATASOURCES`` в ``rob_box_mcp_tools.tools.operator_admin``.
SUPPORTED_DATASOURCES: frozenset[str] = frozenset({"prometheus", "loki"})


class TarsPanelDispatcher:
    """Подписка / запрос данных / публикация для TARS 2; один на ноду супервизора."""

    def __init__(
        self,
        node: Any,
        *,
        base_url: str = DEFAULT_GRAFANA_URL,
        prometheus_url: str = DEFAULT_PROMETHEUS_URL,
        loki_url: str = DEFAULT_LOKI_URL,
        panel_request_topic: str = "/avatar/tars/panel_request",
        panel_url_topic: str = "/avatar/tars/panel_url",
        panel_data_topic: str = "/avatar/tars/panel_data",
        metrics: MetricsSource | None = None,
        spawn: Callable[[Callable[[], None]], None] | None = None,
        logger: logging.Logger | None = None,
    ) -> None:
        self._node = node
        self._base_url = base_url.rstrip("/")
        self._request_topic = panel_request_topic
        self._url_topic = panel_url_topic
        self._data_topic = panel_data_topic
        self._log = logger or node.get_logger() if hasattr(node, "get_logger") else logging.getLogger(__name__)
        self._metrics = metrics or MetricsSource(
            prometheus_url=prometheus_url,
            loki_url=loki_url,
            grafana_url=self._base_url,
            logger=self._log if isinstance(self._log, logging.Logger) else None,
        )
        # HTTP к Prometheus/Loki занимает до _HTTP_TIMEOUT_S — в callback'е
        # подписки это заблокировало бы поток executor'а супервизора (а на
        # Pi их немного). Поэтому работа уезжает в отдельный поток; тесты
        # подменяют spawn на синхронный вызов.
        self._spawn = spawn or _spawn_thread
        self._panel_url_pub = node.create_publisher(String, panel_url_topic, 10)
        self._panel_data_pub = node.create_publisher(String, panel_data_topic, 10)
        # Своя ReentrantCallbackGroup, НЕ дефолтная группа ноды. LLM-ход
        # оператора идёт внутри callback'а дефолтной MutuallyExclusive-группы
        # (_on_avatar_command → _agent_runner) и синхронно
        # ждёт результат show_metrics, который mcp_server гонит через
        # panel_request → panel_data. В дефолтной группе panel_request не
        # мог стартовать до конца хода → mcp_server ловил таймаут 8 с, а
        # ТАРС жаловался «avatar_supervisor не отвечает». Тот же класс бага,
        # что #2131 для /mcp/result (supervisor_node.main). Reentrant: callback короткий
        # (валидация + spawn потока), параллельные запросы не должны
        # выстраиваться друг за другом.
        sub_kwargs: dict[str, Any] = {}
        try:
            from rclpy.callback_groups import (  # noqa: PLC0415
                ReentrantCallbackGroup,
            )

            self._callback_group = ReentrantCallbackGroup()
            sub_kwargs["callback_group"] = self._callback_group
        except ImportError:
            self._callback_group = None  # стенд без rclpy
        node.create_subscription(
            String,
            panel_request_topic,
            self._on_panel_request,
            10,
            **sub_kwargs,
        )

    # ─── Wire-level: обработка /avatar/tars/panel_request ──────────────

    def _on_panel_request(self, msg: String) -> None:
        """Пришёл запрос от LLM tool call. Валидируем и уходим за данными.

        Битый JSON молча дропаем (это не запрос оператора, а мусор на шине).
        Пустой query / неизвестный datasource — публикуем ``status="error"``
        сразу, без похода в Prometheus.
        """
        try:
            payload = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError) as exc:
            self._log.warning(
                f"[tars_panel] /avatar/tars/panel_request: bad JSON: {exc}"
            )
            return
        if not isinstance(payload, dict):
            self._log.warning(
                f"[tars_panel] /avatar/tars/panel_request: not a dict, "
                f"got {type(payload).__name__}"
            )
            return

        request_id = str(payload.get("request_id", "") or "")
        query = str(payload.get("query", "") or "").strip()
        datasource = str(payload.get("datasource", "prometheus") or "prometheus").lower()

        if not query:
            self._publish_result(
                request_id=request_id,
                datasource=datasource,
                result={"status": "error", "error": "empty query"},
                url="",
            )
            return
        if datasource not in SUPPORTED_DATASOURCES:
            self._publish_result(
                request_id=request_id,
                datasource=datasource,
                result={
                    "status": "error",
                    "error": f"unknown datasource: {datasource!r}",
                },
                url="",
            )
            return

        self._spawn(lambda: self._fetch_and_publish(request_id, datasource, query))

    def _fetch_and_publish(
        self, request_id: str, datasource: str, query: str
    ) -> None:
        """Сходить в Prometheus/Loki и опубликовать результат.

        Крутится в рабочем потоке — сюда нельзя пускать исключения, иначе
        поток умрёт молча, а оператор так и будет смотреть в пустую панель.
        """
        try:
            result: dict[str, Any] = self._query(datasource, query)
        except MetricsUnavailable as exc:
            result = {"status": "error", "error": str(exc), "query": query}
        except Exception as exc:  # noqa: BLE001 — рабочий поток, падать нельзя
            self._log.warning(f"[tars_panel] fetch failed: {exc}")
            result = {"status": "error", "error": f"{type(exc).__name__}: {exc}"}

        url = self._metrics.explore_url(datasource, result.get("query") or query)
        self._publish_result(
            request_id=request_id, datasource=datasource, result=result, url=url
        )

    def _query(self, datasource: str, query: str) -> dict[str, Any]:
        """Один вход в источник данных — Prometheus или Loki."""
        if datasource == "loki":
            return self._metrics.query_logs(query)
        return self._metrics.query_range(query)

    def _publish_result(
        self,
        *,
        request_id: str,
        datasource: str,
        result: Mapping[str, Any],
        url: str,
    ) -> None:
        """Опубликовать ``panel_data`` (+ legacy ``panel_url``)."""
        status = str(result.get("status") or "error")
        summary = summarize_for_speech(result)
        data = {
            "request_id": request_id,
            "status": status,
            "datasource": datasource,
            "query": result.get("query", ""),
            "title": result.get("title", ""),
            "note": result.get("note", ""),
            "summary": summary,
            "series": result.get("series", []),
            "lines": result.get("lines", []),
            "available": result.get("available", []),
            "range_minutes": result.get("range_minutes", 0),
            "url": url,
            "error": str(result.get("error") or ""),
        }
        series_count = len(data["series"]) + len(data["lines"])
        self._log.info(
            f"[tars_panel] panel_data published: request_id={request_id[:8]}, "
            f"datasource={datasource}, status={status}, series={series_count}"
        )
        # ПОРЯДОК ВАЖЕН: сначала legacy-URL, потом данные. Клиент обрабатывает
        # события в порядке прихода, а `setPanelUrl` сбрасывает нарисованный
        # график (ссылка сама по себе данных не несёт). Опубликуй мы URL
        # вторым — он затёр бы только что показанные метрики.
        self._publish(
            self._panel_url_pub,
            self._url_topic,
            {
                "request_id": request_id,
                # На error URL пуст — клиент показывает честную ошибку, а не
                # ссылку, за которой ничего нет.
                "url": url if status != "error" else "",
                "status": "ok" if status == "ok" else "error",
                "error": data["error"] or ("" if status == "ok" else summary),
            },
        )
        self._publish(self._panel_data_pub, self._data_topic, data)

    def _publish(self, publisher: Any, topic: str, payload: Mapping[str, Any]) -> None:
        """Публикация String JSON. Не падает на ROS-ошибках."""
        try:
            msg = String()
            msg.data = json.dumps(payload, ensure_ascii=False)
            publisher.publish(msg)
        except Exception as exc:  # noqa: BLE001
            self._log.warning(f"[tars_panel] {topic} publish failed: {exc}")


def _spawn_thread(fn: Callable[[], None]) -> None:
    threading.Thread(target=fn, name="tars-panel-fetch", daemon=True).start()


__all__ = [
    "SUPPORTED_DATASOURCES",
    "TarsPanelDispatcher",
]
