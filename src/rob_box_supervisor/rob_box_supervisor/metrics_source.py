"""Данные для панели метрик TARS 2: Prometheus и Loki → ряды точек и строки журнала (ADR-0085).

Слово оператора («загрузка», «память», «контейнеры») код сам превращает в запрос (:data:`METRIC_DICTIONARY`), спрашивает
Prometheus или Loki по HTTP (без авторизации и плагинов) и отдаёт ряды; рисует их шлем на своём холсте. Grafana -
только ссылка «открыть на компьютере»: страницу внутрь шлема не встроить (шапка ``tars2_metrics_panel.ts``).

Без ROS: чистые функции и HTTP, тесты идут без rclpy. Топики - в :mod:`tars_panel`.
"""

from __future__ import annotations

import difflib
import json
import logging
import os
import re
import time
import urllib.error
import urllib.parse
import urllib.request
from typing import Any, Callable, Mapping, Sequence

_LOG = logging.getLogger(__name__)

# ─────────────────────────── адреса стенда ───────────────────────────
#
# Мониторинг (Prometheus/Loki/Grafana, docker/monitoring/docker-compose.yaml) крутится на машине площадки katana,
# 192.168.2.122, все три сервиса в host-сети. Другой адрес - переменными PROMETHEUS_URL, LOKI_URL, GRAFANA_URL.

DEFAULT_PROMETHEUS_URL = os.getenv("PROMETHEUS_URL", "http://192.168.2.122:9090")
DEFAULT_LOKI_URL = os.getenv("LOKI_URL", "http://192.168.2.122:3100")
DEFAULT_GRAFANA_URL = os.getenv("GRAFANA_URL", "http://192.168.2.122:3000")

# Окно по умолчанию для query_range: 15 минут — достаточно, чтобы увидеть
# «дрейф», и достаточно мало, чтобы 60 точек хватило на панель 1280 px.
DEFAULT_RANGE_MINUTES = 15
DEFAULT_MAX_POINTS = 120

# Сколько рядов и точек максимум уезжает в Quest. Панель 4.8 × 2.7 м читается
# оператором с расстояния ~2 м: больше 6 линий там превращается в кашу, а
# JSON по WebSocket на Pi не хочется раздувать (ADR-0060 — payload'ы TARS
# идут тем же каналом, что и телеметрия).
MAX_SERIES = 6
MAX_LOG_LINES = 40

_HTTP_TIMEOUT_S = 5.0

# ───────────────────────── каталог запросов ──────────────────────────
#
# Модель пишет PromQL по памяти и промахивается: на «покажи дрейф CPU» приехало ``rate(network_latency_ms[5m])`` -
# такой метрики в Prometheus нет и не было. Поэтому оператору и модели хватает слова из словаря, а чужое имя код ведёт
# на словарь или на похожее имя живого каталога; не вышло - честное «данных нет» и список того, что есть (ADR-0018).
#
# Нагрузку плат и контейнеров отдаёт cAdvisor каждой платы: ярлык ``host`` - плата (main-pi, vision-pi, sound-pi),
# ряд ``id="/"`` - вся плата, ``name`` - контейнер. ``process_*`` - это только сами узлы на питоне: по ним «загрузка
# процессора» выходила долями процента, пока плата стояла на 40 % (#7297). Запросы сверены с живым Prometheus
# 27.12.2026.


def _mean_rate(family: str) -> str:
    """Среднее значение наблюдений гистограммы за 5 минут: rate(sum)/rate(count)."""
    return f"rate({family}_sum[5m]) / rate({family}_count[5m])"


def _board_share(used: str, whole: str, by: str) -> str:
    """Доля платы в процентах: ``used`` по ярлыкам ``by`` к ``whole`` той же платы."""
    return f"100 * sum by ({by}) ({used}) / on (host) group_left sum by (host) ({whole})"


_BOARD_CPU = _board_share('rate(container_cpu_usage_seconds_total{id="/"}[5m])', "machine_cpu_cores", "host")
_BOARD_MEMORY = _board_share('container_memory_working_set_bytes{id="/"}', "machine_memory_bytes", "host")
_CONTAINER_CPU = _board_share(
    'rate(container_cpu_usage_seconds_total{name!=""}[5m])', "machine_cpu_cores", "host, name")
_CONTAINER_MEMORY = _board_share(
    'container_memory_working_set_bytes{name!=""}', "machine_memory_bytes", "host, name")
_LLM_LATENCY = _mean_rate("voice_llm_request_duration_seconds")
_STT_LATENCY = _mean_rate("voice_stt_recognize_duration_seconds")
_TTS_LATENCY = _mean_rate("voice_tts_synthesize_duration_seconds")
_BARGE_IN = "rate(voice_barge_in_total[5m])"
_VOICE_CONFIDENCE = _mean_rate("voice_speaker_recognize_confidence")
#: Одна строка на цель: у голосового стека пять узлов, хватает худшего. Самого Prometheus и сборщика трасс нет - они на
#: машине мониторинга, а не на роботе, и место на панели занимали вместо голоса и Telegram.
_SERVICES_UP = 'min by (job) (up{job!~"prometheus|otel-collector"})'

#: Словарь человеческих имён для ``show_metrics``: (имя для модели, что это, единица, PromQL, синонимы). Имя из этой
#: таблицы модель передаёт в ``query`` как есть - писать PromQL самой ей не нужно (#3298). Подсказка ТАРС строится из
#: неё же (:func:`metric_dictionary_text`), название и единица - заголовок панели (:func:`metric_title`).
METRIC_DICTIONARY: tuple[tuple[str, str, str, str, tuple[str, ...]], ...] = (
    ("cpu", "загрузка процессоров плат", "проценты", _BOARD_CPU,
     ("цпу", "процессор", "процессоры", "загрузка", "загрузка процессора", "нагрузка", "cpu_usage", "cpu_percent",
      "node_cpu_seconds_total")),
    ("memory", "занятая память плат", "проценты", _BOARD_MEMORY,
     ("mem", "ram", "память", "озу", "node_memory_memavailable_bytes")),
    ("container_cpu", "какие контейнеры грузят процессор", "проценты платы", _CONTAINER_CPU,
     ("контейнеры", "загрузка контейнеров", "кто грузит процессор", "container_cpu_usage_seconds_total")),
    ("container_memory", "какие контейнеры занимают память", "проценты платы", _CONTAINER_MEMORY,
     ("память контейнеров", "кто ест память", "container_memory_usage_bytes", "container_memory_working_set_bytes")),
    ("llm_latency", "задержка LLM", "секунды", _LLM_LATENCY,
     ("latency", "задержка", "задержка llm", "network_latency_ms")),
    ("stt_latency", "задержка распознавания речи", "секунды", _STT_LATENCY,
     ("задержка stt",)),
    ("tts_latency", "задержка синтеза речи", "секунды", _TTS_LATENCY,
     ("задержка tts",)),
    ("barge_in", "перебивания робота голосом", "событий в секунду", _BARGE_IN,
     ("перебивания", "barge-in", "barge_in_rate")),
    ("voice_confidence", "уверенность распознавания голоса", "от 0 до 1",
     _VOICE_CONFIDENCE, ("уверенность", "уверенность голоса", "speaker_confidence")),
    ("services_up", "отвечают ли цели метрик (1 — да, 0 — Prometheus не достучался)", "0 или 1", _SERVICES_UP,
     ("up", "uptime", "health", "живость", "сервисы", "статус сервисов")),
)

#: Имя или синоним (строчными) → PromQL словаря.
QUERY_ALIASES: Mapping[str, str] = {
    name.lower(): expr
    for key, _title, _unit, expr, synonyms in METRIC_DICTIONARY
    for name in (key, *synonyms)
}

_TITLES: Mapping[str, str] = {expr: f"{title}, {unit}" for _key, title, unit, expr, _syn in METRIC_DICTIONARY}


def metric_title(expr: str) -> str:
    """Что показывает запрос словаря, человеческими словами; для своего PromQL - пусто."""
    return _TITLES.get(expr, "")


def metric_dictionary_text() -> str:
    """Перечень имён словаря для описания инструмента ``show_metrics``."""
    return "; ".join(
        f"'{key}' — {title} ({unit})"
        for key, title, unit, _expr, _syn in METRIC_DICTIONARY
    )


# Слова PromQL, которые НЕ являются именами метрик: их нельзя резолвить по
# каталогу. Список закрытый — всё, что реально встречается в наших запросах.
_PROMQL_KEYWORDS: frozenset[str] = frozenset(
    {
        "by",
        "without",
        "on",
        "ignoring",
        "group_left",
        "group_right",
        "offset",
        "bool",
        "and",
        "or",
        "unless",
        "inf",
        "nan",
        "start",
        "end",
    }
)

# Имя метрики: PromQL допускает [a-zA-Z_:][a-zA-Z0-9_:]*. Функции отсекаем
# по следующей за именем '(' — их резолвить не надо.
_METRIC_TOKEN_RE = re.compile(r"[a-zA-Z_:][a-zA-Z0-9_:]*")

#: Где в PromQL имён метрик нет: ярлыки ``{...}``, списки ярлыков после by/on/…, окна ``[5m]`` (иначе «m» - метрика)
#: и строки в кавычках.
_NOT_METRICS_RE = re.compile(
    r"""\{[^}]*\}|\b(?:by|without|on|ignoring|group_left|group_right)\s*\([^)]*\)|\[[^\]]*\]|"[^"]*"|'[^']*'""")
_RUSSIAN_RE = re.compile(r"[а-яё]", re.IGNORECASE)


class MetricsUnavailable(RuntimeError):
    """Prometheus/Loki недоступны или ответили не тем.

    Отдельный тип нужен, чтобы :mod:`tars_panel` отличал «сервис не отвечает»
    (оператору стоит сказать «мониторинг лежит») от «запрос пустой» (оператору
    стоит сказать «такой метрики нет»).
    """


# Инъекция для тестов: подменяем сетевой слой, а не urllib целиком.
HttpGet = Callable[[str], bytes]


def _default_http_get(url: str) -> bytes:
    try:
        with urllib.request.urlopen(url, timeout=_HTTP_TIMEOUT_S) as resp:  # noqa: S310
            return resp.read()
    except urllib.error.HTTPError as exc:
        # Prometheus и Loki отвечают на битый запрос кодом 400 и JSON'ом
        # ``{"status":"error","error":"parse error: …"}``. urllib превращает
        # это в исключение и тело теряется — а именно оно и объясняет
        # оператору, что не так с запросом. Возвращаем тело: разбор ошибки
        # уровня приложения — дело query_range/query_logs, а не транспорта.
        body = exc.read()
        if body:
            return body
        raise


class MetricsSource:
    """Prometheus + Loki: запрос → ряды точек, готовые к отрисовке.

    Один объект на ноду. Кэширует каталог имён метрик (TTL 60 с), чтобы
    резолв неизвестного имени не стоил лишнего round-trip'а на каждый
    tool call.
    """

    #: TTL кэша ``/api/v1/label/__name__/values``.
    CATALOG_TTL_S = 60.0

    def __init__(
        self,
        *,
        prometheus_url: str = DEFAULT_PROMETHEUS_URL,
        loki_url: str = DEFAULT_LOKI_URL,
        grafana_url: str = DEFAULT_GRAFANA_URL,
        http_get: HttpGet | None = None,
        logger: logging.Logger | None = None,
    ) -> None:
        self._prom = prometheus_url.rstrip("/")
        self._loki = loki_url.rstrip("/")
        self._grafana = grafana_url.rstrip("/")
        self._http_get = http_get or _default_http_get
        self._log = logger or _LOG
        self._catalog: tuple[str, ...] = ()
        self._catalog_at = 0.0

    # ─── HTTP ───────────────────────────────────────────────────────

    def _get_json(self, url: str) -> dict[str, Any]:
        try:
            raw = self._http_get(url)
        except (urllib.error.URLError, OSError, TimeoutError) as exc:
            raise MetricsUnavailable(f"{url.split('?', 1)[0]}: {exc}") from exc
        try:
            payload = json.loads(raw)
        except (json.JSONDecodeError, TypeError, ValueError) as exc:
            raise MetricsUnavailable(f"{url.split('?', 1)[0]}: bad JSON: {exc}") from exc
        if not isinstance(payload, dict):
            raise MetricsUnavailable(
                f"{url.split('?', 1)[0]}: expected object, got "
                f"{type(payload).__name__}"
            )
        return payload

    # ─── каталог метрик ─────────────────────────────────────────────

    def metric_names(self, *, force: bool = False) -> tuple[str, ...]:
        """Имена метрик из Prometheus (кэш ``CATALOG_TTL_S``).

        Пустой кортеж — если Prometheus недоступен: резолв в этом случае
        просто не сработает, а сам запрос всё равно уйдёт как есть.
        """
        now = time.monotonic()
        if not force and self._catalog and (now - self._catalog_at) < self.CATALOG_TTL_S:
            return self._catalog
        url = f"{self._prom}/api/v1/label/__name__/values"
        try:
            payload = self._get_json(url)
        except MetricsUnavailable as exc:
            self._log.warning(f"[metrics] catalog fetch failed: {exc}")
            return self._catalog
        names = payload.get("data")
        if not isinstance(names, list):
            return self._catalog
        self._catalog = tuple(str(n) for n in names)
        self._catalog_at = now
        return self._catalog

    # ─── резолв запроса ─────────────────────────────────────────────

    def resolve_query(self, query: str) -> tuple[str, str]:
        """``(запрос, заметка)``: слово словаря → его PromQL, чужое имя метрики → словарь или похожее имя каталога
        (difflib, 0.75), остальное - как есть.

        Заметка непуста, только когда показано не то, что просили: в запросе было имя, которого в Prometheus нет. Слово
        словаря заметки не даёт - что на панели, говорит заголовок (:func:`metric_title`).
        """
        query = (query or "").strip()
        if not query:
            return "", ""

        # Голое слово - самый частый случай («cpu»): за каталогом не ходим, иначе вызов платит два круга HTTP вместо
        # одного (#2272). Имя настоящего счётчика без выражения («container_cpu_usage_seconds_total») тоже ведём на
        # словарь: сам по себе растущий счётчик на графике ничего не говорит.
        if query.lower() in QUERY_ALIASES:
            return QUERY_ALIASES[query.lower()], ""

        known = set(self.metric_names())
        if not known:
            # Prometheus не ответил — резолвить не по чему, шлём как есть.
            return query, ""

        replacements: list[tuple[str, str]] = []
        result = query
        for token in self._metric_tokens(query):
            if token in known or token in _PROMQL_KEYWORDS:
                continue
            expr = QUERY_ALIASES.get(token.lower())
            if expr is not None:
                # В словаре целое ВЫРАЖЕНИЕ, а не имя: внутрь чужого запроса его не вставить -
                # «rate(rate(a[5m]) / rate(b[5m])[5m])» Prometheus отвергает с 400. Меняем запрос целиком и говорим
                # об этом.
                return expr, f"«{token}» в Prometheus нет, вместо него — {metric_title(expr)}"
            close = difflib.get_close_matches(token, known, n=1, cutoff=0.75)
            if not close:
                continue
            # Целое слово: без границ «cpu» съел бы «cpu_total».
            result = re.sub(rf"(?<![a-zA-Z0-9_:]){re.escape(token)}(?![a-zA-Z0-9_:])", close[0], result)
            replacements.append((token, close[0]))

        if not replacements:
            return query, ""
        note = ", ".join(f"«{was}» → {now}" for was, now in replacements)
        return result, note

    @staticmethod
    def _metric_tokens(query: str) -> list[str]:
        """Имена метрик из PromQL: без функций, ярлыков, строк и окон."""
        stripped = _NOT_METRICS_RE.sub(" ", query)
        tokens: list[str] = []
        for match in _METRIC_TOKEN_RE.finditer(stripped):
            token = match.group(0)
            after = stripped[match.end() : match.end() + 1]
            if after == "(":  # функция: rate, sum, histogram_quantile…
                continue
            if token in tokens:
                continue
            tokens.append(token)
        return tokens

    # ─── Prometheus: ряды точек ─────────────────────────────────────

    def query_range(
        self,
        query: str,
        *,
        minutes: int = DEFAULT_RANGE_MINUTES,
        max_points: int = DEFAULT_MAX_POINTS,
        now: float | None = None,
    ) -> dict[str, Any]:
        """PromQL → ряды ``{name, labels, points: [[ts, value], …]}``.

        Возвращает dict, а не бросает: пустой результат — это не ошибка, а
        отдельное состояние (``status="empty"``), про которое оператору
        нужно сказать другими словами, чем про «Prometheus лежит».
        """
        end = time.time() if now is None else now
        start = end - minutes * 60
        step = max(1, int((end - start) // max(1, max_points)))
        resolved, note = self.resolve_query(query)
        if not resolved:
            return {"status": "error", "error": "empty query", "series": []}
        if _RUSSIAN_RE.search(_NOT_METRICS_RE.sub(" ", resolved)):
            # Русское слово вне словаря («температура») - не PromQL: отвечаем словарём, а не ошибкой разбора.
            return _nothing_found(resolved, note, minutes)

        params = urllib.parse.urlencode(
            {
                "query": resolved,
                "start": f"{start:.3f}",
                "end": f"{end:.3f}",
                "step": str(step),
            }
        )
        payload = self._get_json(f"{self._prom}/api/v1/query_range?{params}")
        if payload.get("status") != "success":
            # Prometheus отвечает 400 с человекочитаемым error на битый
            # PromQL — отдаём его как есть, оператору это полезнее, чем
            # «что-то пошло не так».
            return {
                "status": "error",
                "error": str(payload.get("error") or "prometheus rejected the query"),
                "query": resolved,
                "note": note,
                "series": [],
            }

        found = [
            self._series_from_matrix(item)
            for item in (payload.get("data") or {}).get("result") or []
            if isinstance(item, dict)
        ]
        series = _most_telling([s for s in found if s["points"]], resolved)
        if not series:
            return _nothing_found(resolved, note, minutes)
        return {
            "status": "ok",
            "query": resolved,
            "title": metric_title(resolved),
            "note": note,
            "series": series,
            "truncated": len(found) > MAX_SERIES,
            "range_minutes": minutes,
        }

    @staticmethod
    def _series_from_matrix(item: Mapping[str, Any]) -> dict[str, Any]:
        labels = {
            str(k): str(v)
            for k, v in (item.get("metric") or {}).items()
            if k != "__name__"
        }
        points: list[list[float]] = []
        for pair in item.get("values") or []:
            try:
                ts, value = pair[0], float(pair[1])
            except (TypeError, ValueError, IndexError):
                continue  # NaN/Inf/битая точка — Prometheus такое отдаёт
            if value != value:  # NaN не переживает JSON round-trip
                continue
            points.append([float(ts), value])
        return {
            "name": _series_name(item.get("metric") or {}),
            "labels": labels,
            "points": points,
        }

    # ─── Loki: строки логов ─────────────────────────────────────────

    def query_logs(
        self,
        query: str,
        *,
        minutes: int = DEFAULT_RANGE_MINUTES,
        limit: int = MAX_LOG_LINES,
        now: float | None = None,
    ) -> dict[str, Any]:
        """LogQL → последние строки ``{ts, line, labels}`` (новые сверху)."""
        query = (query or "").strip()
        if not query:
            return {"status": "error", "error": "empty query", "lines": []}
        end = time.time() if now is None else now
        start = end - minutes * 60
        params = urllib.parse.urlencode(
            {
                "query": query,
                "start": str(int(start * 1e9)),
                "end": str(int(end * 1e9)),
                "limit": str(limit),
                "direction": "backward",
            }
        )
        payload = self._get_json(f"{self._loki}/loki/api/v1/query_range?{params}")
        if payload.get("status") != "success":
            return {
                "status": "error",
                "error": str(payload.get("error") or "loki rejected the query"),
                "query": query,
                "lines": [],
            }
        lines = sorted(_log_lines(payload), key=lambda item: item["ts"], reverse=True)[:limit]
        if not lines:
            return {"status": "empty", "query": query, "lines": []}
        return {"status": "ok", "query": query, "lines": lines}

    # ─── Grafana: ссылка «открыть на десктопе» ──────────────────────

    def explore_url(self, datasource: str, query: str) -> str:
        """Explore-URL Grafana для того же запроса.

        Explore — единственная страница Grafana, которая принимает
        произвольный запрос из URL (дашборд ``?query=`` игнорирует). В
        ``left`` кладём ИМЯ datasource, а не UID: UID генерируется при
        provisioning'е и на разных инсталляциях разный (на katana сейчас
        ``PBFA97CFB590B2093``), а имя фиксировано в
        ``docker/monitoring/config/grafana/provisioning/datasources``.

        В Quest панель эту ссылку не открывает (iframe в immersive-WebXR не
        работает) — она едет рядом с данными, чтобы оператор мог доглядеть
        подробности с ноутбука.
        """
        name = "Loki" if datasource == "loki" else "Prometheus"
        left = json.dumps(
            {
                "datasource": name,
                "queries": [{"refId": "A", "expr": query}],
                "range": {"from": "now-15m", "to": "now"},
            },
            ensure_ascii=False,
            separators=(",", ":"),
        )
        return f"{self._grafana}/explore?orgId=1&left={urllib.parse.quote(left, safe='')}"


def _log_lines(payload: Mapping[str, Any]) -> list[dict[str, Any]]:
    """Строки всех потоков ответа Loki: ``{ts, line, labels}``; битую запись пропускаем."""
    lines: list[dict[str, Any]] = []
    for stream in (payload.get("data") or {}).get("result") or []:
        labels = {str(k): str(v) for k, v in (stream.get("stream") or {}).items()}
        for entry in stream.get("values") or []:
            try:
                lines.append({"ts": int(entry[0]) / 1e9, "line": str(entry[1]), "labels": labels})
            except (TypeError, ValueError, IndexError):
                continue
    return lines


def _nothing_found(query: str, note: str, minutes: int) -> dict[str, Any]:
    """Данных нет. У слова словаря это бывает само собой: робот 15 минут молчал - задержек речи нет. На чужой запрос
    ответом идёт и сам словарь."""
    title = metric_title(query)
    return {
        "status": "empty",
        "query": query,
        "title": title,
        "note": note,
        "series": [],
        "available": [] if title else [f"{key} — {name}" for key, name, *_rest in METRIC_DICTIONARY],
        "range_minutes": minutes,
    }


def _most_telling(series: list[dict[str, Any]], query: str) -> list[dict[str, Any]]:
    """Больше :data:`MAX_SERIES` линий на панели - каша: остаются самые большие сейчас, а у живости целей - самые
    маленькие (не ответившая цель важнее шести ответивших). Влезли все - порядок Prometheus."""
    if len(series) <= MAX_SERIES:
        return series
    return sorted(series, key=lambda s: _last_value(s) or 0.0, reverse=query != _SERVICES_UP)[:MAX_SERIES]


def _series_name(metric: Mapping[str, Any]) -> str:
    """Короткая подпись ряда для легенды: контейнер, провайдер речи или модели, плата, иначе - цель метрик.

    У пяти голосовых узлов ``job`` общий, поэтому к цели добавляется порт: без него легенда читалась
    «voice-assistant, voice-assistant, voice-assistant».
    """
    own = metric.get("name") or metric.get("provider")
    if own:
        return str(own)
    if set(metric) == {"host"}:
        return str(metric["host"]).replace("-", " ").title()
    label = ""
    for key in ("service", "job", "__name__"):
        value = metric.get(key)
        if value:
            label = str(value)
            break
    instance = str(metric.get("instance") or "")
    port = instance.rsplit(":", 1)[-1] if ":" in instance else ""
    if label and port:
        return f"{label}:{port}"
    return label or instance or "series"


def _values_phrase(series: Sequence[Mapping[str, Any]]) -> str:
    """Первые три ряда с последними значениями: «Main Pi: 39.45, …»."""
    return ", ".join(f"{s.get('name')}: {_fmt(_last_value(s))}" for s in series[:3])


def _targets_phrase(series: Sequence[Mapping[str, Any]]) -> str:
    """Живость целей: сколько отвечает и кто нет.

    ADR-0148/#4285: фразу про «не отвечает» строит код. ``up == 0`` - это «Prometheus не достучался», а не «контейнер
    упал»: цель могла уехать на другую плату (ADR-0159)."""
    silent = [str(s.get("name")) for s in series if _last_value(s) == 0]
    if not silent:
        return f"отвечают все цели метрик, их {len(series)}."
    return (f"не ответили Prometheus: {', '.join(silent)}. Что контейнер упал, это не доказывает — сверь "
            "container_status или docker ps.")


def _logs_phrase(lines: Sequence[Mapping[str, Any]]) -> str:
    """Журнал на панели: сколько строк и какая свежая."""
    if not lines:
        return "Вывел на TARS 2."
    return f"Вывел на TARS 2: строк журнала — {len(lines)}, свежая: {str(lines[0].get('line') or '').strip()[:200]}"


def _window_phrase(result: Mapping[str, Any]) -> str:
    """« за последние 15 минут» - если окно запроса известно."""
    minutes = result.get("range_minutes")
    return f" за последние {minutes} минут" if minutes else ""


def summarize_for_speech(result: Mapping[str, Any]) -> str:
    """Одна строка для ТАРСа: что он должен сказать оператору вслух.

    Модель получает её итогом тула и повторяет. Без неё она говорила «панель открыта» и тогда, когда данных нет, - а
    оператор смотрел на пустой экран (ADR-0018).
    """
    status = result.get("status")
    if status == "ok":
        series: Sequence[Mapping[str, Any]] = result.get("series") or ()
        note = f"({result['note']}) " if result.get("note") else ""
        if not series:
            return _logs_phrase(result.get("lines") or ())
        if result.get("query") == _SERVICES_UP:
            return f"{note}Вывел на TARS 2: {_targets_phrase(series)}"
        title = f"{result['title']} — " if result.get("title") else ""
        return f"{note}Вывел на TARS 2: {title}{_values_phrase(series)}"
    if status == "empty":
        available = ", ".join(result.get("available") or [])
        tail = f" Есть: {available}." if available else ""
        return f"По запросу «{result.get('title') or result.get('query')}» данных нет{_window_phrase(result)}.{tail}"
    return f"Метрики не пришли: {result.get('error') or 'unknown error'}"


def _last_value(series: Mapping[str, Any]) -> float | None:
    points: Sequence[Sequence[float]] = series.get("points") or ()
    return float(points[-1][1]) if points else None


def _fmt(value: float | None) -> str:
    if value is None:
        return "—"
    if abs(value) >= 1e9:
        return f"{value / 1e9:.2f}G"
    if abs(value) >= 1e6:
        return f"{value / 1e6:.2f}M"
    if abs(value) >= 1e3:
        return f"{value / 1e3:.2f}k"
    if abs(value) >= 1:
        return f"{value:.2f}"
    return f"{value:.4f}".rstrip("0").rstrip(".") or "0"


__all__ = [
    "DEFAULT_GRAFANA_URL",
    "DEFAULT_LOKI_URL",
    "DEFAULT_PROMETHEUS_URL",
    "MAX_LOG_LINES",
    "MAX_SERIES",
    "MetricsSource",
    "MetricsUnavailable",
    "METRIC_DICTIONARY",
    "QUERY_ALIASES",
    "metric_dictionary_text",
    "metric_title",
    "summarize_for_speech",
]
