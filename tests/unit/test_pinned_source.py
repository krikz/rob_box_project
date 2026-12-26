"""Загрузчик закреплённых исходников: моргнувшая сеть - повтор, опечатка в адресе - сразу отказ."""

from __future__ import annotations

import http.client
import io
import urllib.error

import pytest

from tests.unit import pinned_source

URL = "https://raw.githubusercontent.com/owner/repo/0123abc/src/file.cpp"
MIRROR = "https://cdn.jsdelivr.net/gh/owner/repo@0123abc/src/file.cpp"


class _TornBody(io.BytesIO):
    """Соединение оборвалось посреди тела ответа."""

    def read(self, *_args):
        raise http.client.IncompleteRead(b"half")


def _http_error(code: int) -> urllib.error.HTTPError:
    return urllib.error.HTTPError(URL, code, "сбой", {}, None)


@pytest.fixture
def network(monkeypatch):
    """Ответы сети по порядку; возвращает журнал: адреса запросов и паузы между ними."""

    def _install(*answers):
        queue = list(answers)
        log: list = []

        def _open(url, timeout):
            assert timeout == pinned_source.TIMEOUT_S
            log.append(url)
            answer = queue.pop(0)
            if isinstance(answer, Exception):
                raise answer
            return answer if isinstance(answer, io.BytesIO) else io.BytesIO(answer)

        monkeypatch.setattr(pinned_source.urllib.request, "urlopen", _open)
        monkeypatch.setattr(pinned_source.time, "sleep", log.append)
        return log

    return _install


@pytest.mark.parametrize(
    "blink",
    [
        _http_error(503),
        _http_error(500),
        _http_error(429),
        _http_error(408),
        urllib.error.URLError("нет маршрута"),
        TimeoutError("нет ответа"),
        http.client.RemoteDisconnected("обрыв"),
        _TornBody(),
    ],
    ids=["503", "500", "429", "408", "нет маршрута", "тайм-аут", "обрыв", "обрыв тела"],
)
def test_a_blink_of_the_network_is_tried_again_on_the_mirror(network, blink):
    log = network(blink, "// ядро карты".encode("utf-8"))
    assert pinned_source.pinned_text(URL) == "// ядро карты"
    assert log == [URL, pinned_source.PAUSES_S[0], MIRROR]


def test_a_mirror_without_the_file_is_not_the_answer(network):
    """Зеркало отдаёт не всякий репозиторий: есть ли файл, знает только GitHub."""
    log = network(_http_error(503), _http_error(403), b"// core")
    assert pinned_source.pinned_bytes(URL) == b"// core"
    first, second, _third = pinned_source.PAUSES_S
    assert log == [URL, first, MIRROR, second, URL]


def test_a_dead_source_fails_after_the_last_try_and_names_the_reason(network):
    log = network(_http_error(503), TimeoutError("нет ответа"), _http_error(503), _http_error(502), b"never")
    with pytest.raises(pytest.fail.Exception, match=r"0123abc/src/file\.cpp \(attempt 4\).*502"):
        pinned_source.pinned_bytes(URL)
    first, second, third = pinned_source.PAUSES_S
    assert log == [URL, first, MIRROR, second, URL, third, MIRROR]
    assert first < second < third and 30 <= first + second + third <= 60


@pytest.mark.parametrize("code", [404, 400, 403])
def test_a_wrong_address_does_not_wait(network, code):
    log = network(_http_error(code), b"never")
    with pytest.raises(pytest.fail.Exception, match=f"attempt 1.*{code}"):
        pinned_source.pinned_bytes(URL)
    assert log == [URL]
