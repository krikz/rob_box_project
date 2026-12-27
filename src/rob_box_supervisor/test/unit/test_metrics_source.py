"""Юнит-тесты MetricsSource (issue #2184).

Сеть недопустима: ``http_get`` подменяется фейком, который отдаёт заранее
записанные ответы Prometheus/Loki. Формы ответов сняты с живого стенда
(katana, 08.09.2026) — ``/api/v1/query_range``, ``/api/v1/label/__name__/values``
и ``/loki/api/v1/query_range``.

Запуск::

    PYTHONPATH=. pytest -v test/unit/test_metrics_source.py
"""

from __future__ import annotations

import json
import re
import urllib.error
import urllib.parse
from pathlib import Path
from typing import Any, Callable

import pytest

from rob_box_supervisor.metrics_source import (
    MAX_SERIES,
    METRIC_DICTIONARY,
    QUERY_ALIASES,
    MetricsSource,
    MetricsUnavailable,
    metric_title,
    summarize_for_speech,
)

BOARD_CPU = QUERY_ALIASES["cpu"]
BOARD_MEMORY = QUERY_ALIASES["memory"]
SERVICES_UP = QUERY_ALIASES["services_up"]

# ── фейковый HTTP ──────────────────────────────────────────────────

_CATALOG = ["up", "process_cpu_seconds_total", "process_resident_memory_bytes",
            "voice_llm_request_total"]


def _matrix(*series: tuple[dict[str, str], list[list[Any]]]) -> bytes:
    return json.dumps(
        {
            "status": "success",
            "data": {
                "resultType": "matrix",
                "result": [
                    {"metric": metric, "values": values} for metric, values in series
                ],
            },
        }
    ).encode()


def _fake_http(
    *,
    catalog: list[str] | None = None,
    range_body: bytes | None = None,
    loki_body: bytes | None = None,
) -> Callable[[str], bytes]:
    def _get(url: str) -> bytes:
        if "/label/__name__/values" in url:
            return json.dumps(
                {"status": "success", "data": _CATALOG if catalog is None else catalog}
            ).encode()
        if "/loki/api/v1/query_range" in url:
            assert loki_body is not None, f"unexpected loki call: {url}"
            return loki_body
        if "/api/v1/query_range" in url:
            assert range_body is not None, f"unexpected prom call: {url}"
            return range_body
        raise AssertionError(f"unexpected URL: {url}")

    return _get


# ── каталог и резолв запросов ──────────────────────────────────────


def test_metric_names_are_cached() -> None:
    """Каталог тянется один раз на TTL — не по запросу на каждый tool call."""
    calls: list[str] = []

    def _get(url: str) -> bytes:
        calls.append(url)
        return json.dumps({"status": "success", "data": _CATALOG}).encode()

    src = MetricsSource(http_get=_get)
    assert src.metric_names() == tuple(_CATALOG)
    assert src.metric_names() == tuple(_CATALOG)
    assert len(calls) == 1


def test_resolve_query_keeps_known_metric_untouched() -> None:
    """Валидный PromQL не трогаем — резолв только для несуществующих имён."""
    src = MetricsSource(http_get=_fake_http())
    resolved, note = src.resolve_query("rate(process_cpu_seconds_total[5m])")
    assert resolved == "rate(process_cpu_seconds_total[5m])"
    assert note == ""


def test_resolve_query_rewrites_hallucinated_metric() -> None:
    """``network_latency_ms`` из логов #2184 резолвится в живую метрику.

    Именно этот запрос LLM прислал на «покажи дрейф CPU» — метрики с таким
    именем в Prometheus нет и не было.
    """
    src = MetricsSource(http_get=_fake_http())
    resolved, note = src.resolve_query("rate(network_latency_ms[5m])")
    assert "network_latency_ms" not in resolved
    assert "voice_llm_request_duration_seconds" in resolved
    # Заметка говорит словами: чего нет и что показано вместо него.
    assert "network_latency_ms" in note and "задержка LLM" in note
    assert "rate(" not in note


def test_resolve_query_label_names_are_not_metrics() -> None:
    """``by (cpu)`` - ярлык, а не слово «cpu»: свой запрос модели не подменяется словарём."""
    src = MetricsSource(http_get=_fake_http(catalog=["container_cpu_usage_seconds_total"]))
    query = "sum by (cpu) (rate(container_cpu_usage_seconds_total[5m]))"
    assert src.resolve_query(query) == (query, "")


def test_resolve_query_never_nests_an_alias_expression() -> None:
    """Алиас-ВЫРАЖЕНИЕ заменяет весь запрос, а не подставляется внутрь.

    Регрессия, пойманная на живом Prometheus (katana, 08.09.2026): подстановка
    ``rate(a[5m]) / rate(b[5m])`` в позицию имени внутри ``rate(X[5m])`` даёт
    ``rate(rate(a[5m]) / rate(b[5m])[5m])`` — Prometheus отвечает 400.
    """
    src = MetricsSource(http_get=_fake_http())
    resolved, _ = src.resolve_query("rate(network_latency_ms[5m])")
    assert resolved.count("rate(") == 2  # два rate() рядом, а не вложенные
    assert "[5m])[5m]" not in resolved
    assert resolved.startswith("rate(voice_llm_request_duration_seconds_sum")


def test_resolve_query_ignores_duration_suffix_as_metric() -> None:
    """``[5m]`` не должен читаться как метрика ``m``."""
    assert "m" not in MetricsSource._metric_tokens("rate(up[5m])")


def test_http_error_body_is_returned_not_swallowed(monkeypatch) -> None:
    """Prometheus объясняет 400 в теле ответа — не теряем его.

    Живой стенд (katana, 08.09.2026): битый PromQL → HTTP 400 с телом
    ``{"status":"error","error":"parse error: …"}``. urllib поднимает
    HTTPError, и без обработки тела оператор получал бы «Prometheus
    недоступен» вместо разбора причины.
    """
    import io
    import urllib.request

    from rob_box_supervisor.metrics_source import _default_http_get

    body = json.dumps({"status": "error", "error": "parse error: bad"}).encode()

    def _raise(url: str, timeout: float | None = None) -> Any:
        raise urllib.error.HTTPError(url, 400, "Bad Request", {}, io.BytesIO(body))  # type: ignore[arg-type]

    monkeypatch.setattr(urllib.request, "urlopen", _raise)
    assert _default_http_get("http://prom/api/v1/query_range?x=1") == body


def test_query_range_reports_prometheus_400_as_query_error() -> None:
    """400 с телом от Prometheus → status=error с текстом, а не «сервис лёг»."""
    src = MetricsSource(
        http_get=_fake_http(
            range_body=json.dumps(
                {"status": "error", "error": "parse error: unexpected ["}
            ).encode()
        )
    )
    out = src.query_range("up[")
    assert out["status"] == "error"
    assert "parse error" in out["error"]


def test_resolve_query_bare_word() -> None:
    """Оператор сказал «cpu» — уходит рабочее выражение, а не голое слово. Подмены тут нет - нет и заметки."""
    src = MetricsSource(http_get=_fake_http())
    assert src.resolve_query("CPU ") == (BOARD_CPU, "")


def test_resolve_query_bare_alias_skips_catalog_fetch() -> None:
    """Регрессия #2272: ``resolve_query("cpu")`` НЕ ходит в /api/v1/label/__name__/values.

    Старый код ``bare in QUERY_ALIASES and bare not in self.metric_names()``
    платил за каждый «холодный» (>60s TTL) tool call полный HTTP round-trip
    к Prometheus — плюс ещё один на ``query_range``. Клиент ждал до 10s
    (5+5s), а закладывался на 8s, и при просадке хоста получал
    ложный «не ответил за 8s». QUERY_ALIASES хранит ОВЕРРАЙДЫ, а не
    «предложения», так что для баре-имени резолв должен быть локальным.
    """
    calls: list[str] = []

    def _get(url: str) -> bytes:
        calls.append(url)
        raise AssertionError(
            f"resolve_query() leaked an HTTP call for known alias: {url}"
        )

    src = MetricsSource(http_get=_get)
    assert src.resolve_query("cpu")[0] == BOARD_CPU
    # То же для русских слов — самый частый вход от оператора.
    assert src.resolve_query("память")[0] == BOARD_MEMORY
    assert calls == [], f"unexpected HTTP calls: {calls}"


# ── словарь ────────────────────────────────────────────────────────


def test_load_and_memory_are_about_boards_not_python_processes() -> None:
    """На «загрузку процессора» ТАРС показывал питоновские узлы (``process_cpu_seconds_total``: 0,37 %), пока плата
    стояла на 40 %. Плату целиком отдаёт cAdvisor: ряд ``id="/"``, ярлык ``host``."""
    for expr in (BOARD_CPU, BOARD_MEMORY):
        assert expr.startswith("100 * sum by (host) (")
        assert 'id="/"' in expr and "process_" not in expr
    assert "machine_cpu_cores" in BOARD_CPU and "machine_memory_bytes" in BOARD_MEMORY


def test_containers_are_measured_in_shares_of_their_board() -> None:
    for word in ("container_cpu", "контейнеры", "container_memory", "память контейнеров"):
        expr = QUERY_ALIASES[word]
        assert "sum by (host, name)" in expr and 'name!=""' in expr
        assert "/ on (host) group_left" in expr


def test_every_dictionary_word_has_a_human_title() -> None:
    for _key, title, unit, expr, _synonyms in METRIC_DICTIONARY:
        assert metric_title(expr) == f"{title}, {unit}"
        assert len(metric_title(expr)) <= 78, "длиннее строки заголовка панели (tars2_metrics_panel.ts)"
    assert metric_title("rate(up[5m])") == ""


def test_tool_description_names_the_dictionary_words() -> None:
    """Тул живёт в другом пакете и словарь не импортирует: его описание называет те же слова."""
    catalog = Path(__file__).resolve().parents[4] / "docker/sound/config/tool_catalog.json"
    if not catalog.is_file():
        pytest.skip("каталог тулов - вне пакета")
    tools = json.loads(catalog.read_text(encoding="utf-8"))["tools"]
    text = next(tool["description"] for tool in tools if tool["name"] == "show_metrics")
    named = set(re.findall(r"'([a-z_]+)'", text)) - {"loki"}
    assert named == {key for key, *_rest in METRIC_DICTIONARY}


def test_resolve_query_fuzzy_match_typo() -> None:
    """Опечатка в имени метрики чинится по каталогу (difflib)."""
    src = MetricsSource(http_get=_fake_http())
    resolved, note = src.resolve_query("process_resident_memory_byte")
    assert resolved == "process_resident_memory_bytes"
    assert note


def test_resolve_query_leaves_unknown_when_catalog_unavailable() -> None:
    """Prometheus не ответил → шлём запрос как есть, а не пустоту."""

    def _boom(url: str) -> bytes:
        raise urllib.error.URLError("down")

    src = MetricsSource(http_get=_boom)
    resolved, note = src.resolve_query("whatever_metric")
    assert resolved == "whatever_metric"
    assert note == ""


def test_metric_tokens_ignores_functions_and_labels() -> None:
    """Имена функций и значения лейблов не путаются с именами метрик."""
    tokens = MetricsSource._metric_tokens(
        'sum(rate(voice_llm_request_total{job="voice-assistant"}[5m])) by (job)'
    )
    assert "voice_llm_request_total" in tokens
    for name in ("sum", "rate", "voice-assistant"):
        assert name not in tokens


# ── query_range ────────────────────────────────────────────────────


def test_query_range_returns_points() -> None:
    src = MetricsSource(
        http_get=_fake_http(
            range_body=_matrix(
                (
                    {"__name__": "up", "service": "voice-assistant"},
                    [[1788893900, "1"], [1788893960, "1"]],
                )
            )
        )
    )
    out = src.query_range("up", minutes=15, now=1788893960.0)
    assert out["status"] == "ok"
    assert out["series"][0]["name"] == "voice-assistant"
    assert out["series"][0]["points"] == [[1788893900.0, 1.0], [1788893960.0, 1.0]]


def test_series_name_disambiguates_by_instance_port() -> None:
    """Пять voice-нод делят один job — легенда обязана их различать.

    На живом стенде (08.09.2026) без порта легенда читалась как
    «voice-assistant, voice-assistant, voice-assistant».
    """
    src = MetricsSource(
        http_get=_fake_http(
            range_body=_matrix(
                (
                    {"service": "voice-assistant", "instance": "10.1.1.11:9100"},
                    [[1788893900, "1"]],
                ),
                (
                    {"service": "voice-assistant", "instance": "10.1.1.11:9110"},
                    [[1788893900, "2"]],
                ),
            )
        )
    )
    out = src.query_range("up")
    assert [s["name"] for s in out["series"]] == [
        "voice-assistant:9100",
        "voice-assistant:9110",
    ]


def test_query_range_strips_name_label() -> None:
    src = MetricsSource(
        http_get=_fake_http(
            range_body=_matrix(
                ({"__name__": "up", "service": "voice-assistant"}, [[1788893900, "1"]])
            )
        )
    )
    out = src.query_range("up")
    # __name__ в лейблах не дублируем — он и так в имени ряда.
    assert "__name__" not in out["series"][0]["labels"]


_NOTHING = json.dumps({"status": "success", "data": {"resultType": "matrix", "result": []}}).encode()


def test_query_range_empty_lists_the_dictionary() -> None:
    """Своё выражение ничего не нашло — не ошибка: в ответ идёт словарь, а не первые имена каталога."""
    src = MetricsSource(http_get=_fake_http(range_body=_NOTHING))
    out = src.query_range("process_cpu_seconds_total")
    assert out["status"] == "empty"
    assert "cpu — загрузка процессоров плат" in out["available"]


def test_a_russian_word_outside_the_dictionary_gets_the_dictionary() -> None:
    """«температура» - не PromQL: Prometheus ответил бы ошибкой разбора, а оператору нужны слова, что есть."""
    out = MetricsSource(http_get=_fake_http()).query_range("температура")
    assert out["status"] == "empty"
    assert summarize_for_speech(out).startswith(
        "По запросу «температура» данных нет за последние 15 минут. Есть: cpu — загрузка процессоров плат, memory — ")


def test_dictionary_word_without_data_is_just_quiet() -> None:
    """Задержки речи нет, пока робот молчит: слово верное, подсказывать другие незачем."""
    out = MetricsSource(http_get=_fake_http(range_body=_NOTHING)).query_range("llm_latency")
    assert (out["status"], out["available"]) == ("empty", [])
    assert summarize_for_speech(out) == "По запросу «задержка LLM, секунды» данных нет за последние 15 минут."


def test_query_range_propagates_prometheus_error_text() -> None:
    """Битый PromQL: Prometheus объясняет причину — отдаём её дословно."""
    src = MetricsSource(
        http_get=_fake_http(
            range_body=json.dumps(
                {"status": "error", "error": "parse error: unexpected ]"}
            ).encode()
        )
    )
    out = src.query_range("up[")
    assert out["status"] == "error"
    assert "parse error" in out["error"]


def test_query_range_caps_series_count() -> None:
    """Широкий селектор не завалит WebSocket Quest'а десятками рядов."""
    many = _matrix(
        *[
            ({"instance": f"10.1.1.11:{9100 + i}"}, [[1788893900, str(i)]])
            for i in range(12)
        ]
    )
    src = MetricsSource(http_get=_fake_http(range_body=many))
    out = src.query_range("process_cpu_seconds_total")
    assert len(out["series"]) == MAX_SERIES
    assert out["truncated"] is True


def _loads(*values: tuple[str, str]) -> bytes:
    return _matrix(*[({"host": "main-pi", "name": name}, [[1788893900, value]]) for name, value in values])


def test_when_not_all_fit_the_heaviest_stay() -> None:
    """Контейнеров на роботе за тридцать: на панель идут те, кто грузит, а не первые в ответе."""
    body = _loads(("a", "0.1"), ("b", "0.2"), ("nav2", "7.6"), ("c", "0.3"), ("rtabmap", "11"), ("d", "0.4"),
                  ("e", "0.5"), ("oak-d", "10"))
    out = MetricsSource(http_get=_fake_http(range_body=body)).query_range("контейнеры")
    assert [s["name"] for s in out["series"]] == ["rtabmap", "oak-d", "nav2", "e", "d", "c"]
    assert summarize_for_speech(out) == (
        "Вывел на TARS 2: какие контейнеры грузят процессор, проценты платы — rtabmap: 11.00, oak-d: 10.00, nav2: 7.60")


def test_when_not_all_fit_a_silent_target_stays() -> None:
    """Среди целей важнее та, что не ответила."""
    body = _matrix(*[({"job": f"t{i}"}, [[1788893900, "0" if i == 7 else "1"]]) for i in range(8)])
    out = MetricsSource(http_get=_fake_http(range_body=body)).query_range("services_up")
    assert out["series"][0]["name"] == "t7"


def test_boards_keep_the_order_and_are_named_like_people_do() -> None:
    body = _matrix(*[({"host": host}, [[1788893900, value]])
                     for host, value in (("main-pi", "39.4"), ("sound-pi", "9.2"), ("vision-pi", "33.1"))])
    out = MetricsSource(http_get=_fake_http(range_body=body)).query_range("загрузка")
    assert [s["name"] for s in out["series"]] == ["Main Pi", "Sound Pi", "Vision Pi"]
    assert out["title"] == "загрузка процессоров плат, проценты"
    assert summarize_for_speech(out) == (
        "Вывел на TARS 2: загрузка процессоров плат, проценты — Main Pi: 39.40, Sound Pi: 9.20, Vision Pi: 33.10")


def test_latency_is_named_by_its_provider() -> None:
    body = _matrix(({"job": "voice-assistant", "instance": "10.1.1.12:9110", "provider": "deepseek"},
                    [[1788893900, "1.2"]]))
    out = MetricsSource(http_get=_fake_http(range_body=body)).query_range("llm_latency")
    assert out["series"][0]["name"] == "deepseek"


def test_query_range_skips_nan_points() -> None:
    """NaN не переживает JSON round-trip — точку выкидываем, ряд остаётся."""
    src = MetricsSource(
        http_get=_fake_http(
            range_body=_matrix(
                ({"job": "voice"}, [[1788893900, "NaN"], [1788893960, "0.5"]])
            )
        )
    )
    out = src.query_range("up")
    assert out["series"][0]["points"] == [[1788893960.0, 0.5]]


def test_query_range_unavailable_raises() -> None:
    """Сеть легла → MetricsUnavailable, а не тихий пустой результат."""

    def _boom(url: str) -> bytes:
        if "/label/" in url:
            return json.dumps({"status": "success", "data": _CATALOG}).encode()
        raise urllib.error.URLError("connection refused")

    src = MetricsSource(http_get=_boom)
    with pytest.raises(MetricsUnavailable):
        src.query_range("up")


# ── Loki ───────────────────────────────────────────────────────────


def test_query_logs_returns_newest_first() -> None:
    body = json.dumps(
        {
            "status": "success",
            "data": {
                "resultType": "streams",
                "result": [
                    {
                        "stream": {"container": "voice-assistant"},
                        "values": [
                            ["1788893900000000000", "older"],
                            ["1788893960000000000", "newer"],
                        ],
                    }
                ],
            },
        }
    ).encode()
    src = MetricsSource(http_get=_fake_http(loki_body=body))
    out = src.query_logs('{container="voice-assistant"}')
    assert out["status"] == "ok"
    assert [line["line"] for line in out["lines"]] == ["newer", "older"]


def test_query_logs_empty_query_is_error() -> None:
    src = MetricsSource(http_get=_fake_http())
    assert src.query_logs("  ")["status"] == "error"


# ── Explore URL ────────────────────────────────────────────────────


def test_explore_url_uses_datasource_name_not_uid() -> None:
    """UID генерируется при provisioning'е и на разных стендах разный."""
    src = MetricsSource(http_get=_fake_http(), grafana_url="http://g:3000/")
    url = src.explore_url("prometheus", "up")
    assert url.startswith("http://g:3000/explore?")
    assert "PBFA97CFB590B2093" not in url


def test_explore_url_carries_the_query_inside_left() -> None:
    """Explore - единственная страница Grafana, что берёт запрос из ссылки, и берёт его из JSON ``left``."""
    src = MetricsSource(http_get=_fake_http())
    url = urllib.parse.unquote(src.explore_url("loki", '{container="voice-assistant"}'))
    assert '"datasource":"Loki"' in url and "left=" in url
    assert r'{container=\"voice-assistant\"}' in url


# ── речь ТАРСа ─────────────────────────────────────────────────────


def test_summary_names_values() -> None:
    """ТАРС называет числа, а не факт открытия панели."""
    text = summarize_for_speech(
        {
            "status": "ok",
            "series": [{"name": "voice-assistant", "points": [[1.0, 0.0358]]}],
        }
    )
    assert "voice-assistant" in text
    assert "0.0358" in text


def test_summary_empty_mentions_alternatives() -> None:
    text = summarize_for_speech(
        {"status": "empty", "query": "network_latency_ms", "available": ["up"]}
    )
    assert "network_latency_ms" in text
    assert "up" in text


def test_summary_error_is_not_a_success_phrase() -> None:
    text = summarize_for_speech({"status": "error", "error": "connection refused"})
    assert "connection refused" in text
    assert "TARS 2" not in text


def _targets(**values: float) -> dict[str, Any]:
    series = [{"name": name, "points": [[1.0, value]]} for name, value in values.items()]
    return {"status": "ok", "query": SERVICES_UP, "title": metric_title(SERVICES_UP), "series": series}


def test_summary_up_zero_is_not_container_down() -> None:
    """#4285: up == 0 — скрейп не удался, а не «контейнер лежит»."""
    text = summarize_for_speech(_targets(telegram=1.0, voice=0.0))
    assert "не ответили Prometheus: voice." in text
    assert "не доказывает" in text
    assert "лежит" not in text and "лежат" not in text


def test_summary_up_one_has_no_warning() -> None:
    assert summarize_for_speech(_targets(telegram=1.0, voice=1.0)) == (
        "Вывел на TARS 2: отвечают все цели метрик, их 2.")


def test_summary_of_logs_quotes_the_newest_line() -> None:
    text = summarize_for_speech({"status": "ok", "lines": [{"ts": 2.0, "line": "[ERROR] нет звука "}, {"line": "x"}]})
    assert text == "Вывел на TARS 2: строк журнала — 2, свежая: [ERROR] нет звука"
