"""Сторож денег: предупредить, пока счёт сервиса не кончился (``docker/common/scripts/health/money_watch.py``).

23.12.2026 кончилась оплата распознавания речи, 28.12 — счёт DeepSeek; оба раза первым об этом узнал робот.
Сеть и часы подменены.
"""

from __future__ import annotations

import json
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "docker" / "common" / "scripts" / "health"))
import alert_rules as rules  # noqa: E402
import container_alert as alert  # noqa: E402
import money_watch as money  # noqa: E402

HOUR, DAY = 3600.0, 86400.0
#: 28.12.2026 12:00 по Москве.
NOON = 1_798_448_400.0
DEEPSEEK, KIE, MINIMAX = money.SERVICES


class Wallet:
    """Счета сервисов и хозяин: остатки меняет тест, сообщения копятся в ``sent``."""

    def __init__(self, now=NOON, **left):
        self.now, self.left, self.book, self.sent, self.telegram_up = now, left, {}, [], True

    def _send(self, text):
        if self.telegram_up:
            self.sent.append(text)
        return self.telegram_up

    def _asked(self, service):
        left = self.left.get(service.key)
        return left if left is None or isinstance(left, money.Left) else money.Left(left)

    def tick(self, **left):
        self.left.update(left)
        return money.tick(self.book, self.now, self._send, self._asked)

    def live(self, days, spend=0.0):
        """Прожить ``days`` суток, тратя ``spend`` долларов DeepSeek в сутки."""
        for _ in range(int(days * 48)):
            self.now += money.EVERY_S
            self.tick(deepseek=max(0.0, self.left["deepseek"] - spend / 48))


# --- ответы сервисов ------------------------------------------------------------------------------------------------


def test_deepseek_counts_dollars_and_ignores_the_old_debt_in_yuan():
    """Живой ответ 28.12.2026: пусто, а в юанях старый минус."""
    empty = {"is_available": False, "balance_infos": [
        {"currency": "CNY", "total_balance": "-1.02"}, {"currency": "USD", "total_balance": "-0.00"}]}
    paid = {"is_available": True, "balance_infos": [
        {"currency": "CNY", "total_balance": "-1.02"}, {"currency": "USD", "total_balance": "5.60"}]}
    yuan = {"is_available": True, "balance_infos": [{"currency": "CNY", "total_balance": "70.00"}]}
    assert [DEEPSEEK.read(body).value for body in (empty, paid, yuan)] == [0.0, 5.6, pytest.approx(10.0)]


def test_kie_and_minimax_answers():
    week = {"model_remains": [{"model_name": "general", "current_interval_used_percent": "4%",
                               "current_weekly_used_percent": "12%", "weekly_remains_time": 261271155}]}
    assert KIE.read({"code": 200, "msg": "success", "data": 392.0}) == money.Left(392.0)
    assert KIE.amount(392.0) == "392 кредита — 32 песни" and KIE.amount(21.0) == "21 кредит — 1 песня"
    assert MINIMAX.read(week) == money.Left(88.0, 261271.155) and MINIMAX.amount(88.0) == "88 % недельной нормы"


class _Bank(BaseHTTPRequestHandler):
    body, code, seen = b"{}", 200, None

    def do_GET(self):  # noqa: N802
        type(self).seen = self.headers.get("Authorization")
        self.send_response(self.code)
        self.end_headers()
        self.wfile.write(self.body)

    def log_message(self, *_args):
        pass


@pytest.fixture()
def bank():
    server = ThreadingHTTPServer(("127.0.0.1", 0), _Bank)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield DEEPSEEK._replace(url=f"http://127.0.0.1:{server.server_port}/user/balance")
    server.shutdown()


@pytest.mark.parametrize("body, code, left", [
    ({"is_available": True, "balance_infos": [{"currency": "USD", "total_balance": "4.10"}]}, 200, 4.1),
    ({"error": "нет такого ключа"}, 200, None),
    ("не словарь", 200, None),
    ({}, 503, None),
])
def test_a_strange_answer_is_not_an_empty_wallet(bank, monkeypatch, capsys, body, code, left):
    monkeypatch.setenv("DEEPSEEK_API_KEY", "sk-secret")
    monkeypatch.setattr(_Bank, "body", json.dumps(body).encode())
    monkeypatch.setattr(_Bank, "code", code)
    assert money.ask(bank) == (None if left is None else money.Left(left))
    assert _Bank.seen == "Bearer sk-secret" and "sk-secret" not in capsys.readouterr().out


def test_no_key_means_the_service_is_not_asked(monkeypatch):
    monkeypatch.delenv("DEEPSEEK_API_KEY", raising=False)
    assert money.ask(DEEPSEEK._replace(url="http://127.0.0.1:9/")) is None


@pytest.mark.parametrize("via, asked", [("minimax", False), (" MiniMax ", False), ("deepseek", True), ("", True)])
def test_the_deepseek_wallet_matters_only_while_the_robot_spends_it(bank, monkeypatch, via, asked):
    """28.12.2026: DeepSeek зовётся через подписку MiniMax, и пустой счёт DeepSeek роботу не мешает."""
    monkeypatch.setenv("DEEPSEEK_API_KEY", "sk-secret")
    monkeypatch.setenv("DEEPSEEK_VIA", via)
    monkeypatch.setattr(_Bank, "body", json.dumps({"balance_infos": []}).encode())
    assert money.ask(bank) == (money.Left(0.0) if asked else None)
    monkeypatch.setenv("MINIMAX_API_KEY", "sk-secret")
    assert money.ask(bank._replace(key="minimax", env="MINIMAX_API_KEY")) == money.Left(0.0)


# --- когда говорить -------------------------------------------------------------------------------------------------


def test_a_full_wallet_is_silent():
    wallet = Wallet(deepseek=20.0, kie=392.0, minimax=88.0)
    wallet.live(10, spend=0.2)
    assert wallet.sent == []


def test_three_days_ahead_one_warning_then_empty_then_refill():
    wallet = Wallet(deepseek=6.0)
    wallet.live(8, spend=0.5)
    assert wallet.sent == [], "осталось на четыре дня"
    wallet.live(2, spend=0.5)
    assert len(wallet.sent) == 1, wallet.sent
    assert wallet.sent[0].startswith("💳 DeepSeek: осталось 1,50 $, примерно на 3 дня. Им робот думает; без него — ")
    assert "platform.deepseek.com/top_up" in wallet.sent[0]
    wallet.live(5, spend=0.5)
    assert len(wallet.sent) == 2 and wallet.sent[1].startswith("💳 DeepSeek: кончилось. Им робот думает; без него — ")
    wallet.tick(deepseek=10.0)
    wallet.live(3, spend=0.5)
    assert len(wallet.sent) == 3 and wallet.sent[2].startswith("💳 DeepSeek: снова 10,00 $, примерно на ")


def test_a_wallet_found_empty_is_not_news_until_it_is_filled():
    """28.12.2026: счёт DeepSeek пуст, и хозяин решил его не пополнять — напоминать каждый набор незачем."""
    wallet = Wallet(deepseek=0.0, kie=392.0)
    wallet.live(3)
    assert wallet.sent == []
    assert wallet.tick(deepseek=5.0) == ["💳 DeepSeek: снова 5,00 $."]


def test_a_weekly_norm_that_lasts_till_its_renewal_is_silent():
    """Подписка MiniMax: осталось на два дня, а обновится завтра — всё в порядке; обновится через пять — нет."""
    def week(renews_days):
        wallet = Wallet(minimax=money.Left(100.0, renews_days * DAY))
        for part in range(8):
            wallet.now += DAY / 4
            wallet.tick(minimax=money.Left(100.0 - 8 * (part + 1), renews_days * DAY))
        return wallet.sent

    assert week(renews_days=1) == []
    assert week(renews_days=5) == [
        "💳 MiniMax: осталось 60 % недельной нормы, примерно на 2 дня. Это голос и мозг робота; без него он говорит "
        "голосом Яндекса и понимает только простые команды.\n"
        "Обновится само через 5 дней. Раньше — только сменой подписки: https://platform.minimax.io"
    ]


def test_without_history_a_small_rest_is_enough_to_warn():
    wallet = Wallet(deepseek=0.4, kie=48.0, minimax=7.0)
    assert [text.splitlines()[0].split(". ")[0] for text in wallet.tick()] == [
        "💳 DeepSeek: осталось 0,40 $",
        "💳 KIE (Suno): осталось 48 кредитов — 4 песни",
        "💳 MiniMax: осталось 7 % недельной нормы",
    ]


def test_night_waits_for_the_morning_and_a_lost_message_is_repeated():
    night = NOON + 14 * HOUR  # два часа ночи по Москве
    wallet = Wallet(now=night, deepseek=0.3)
    assert wallet.tick() == []
    wallet.now, wallet.telegram_up = night + 8 * HOUR, False
    assert wallet.tick() == []
    wallet.telegram_up = True
    assert len(wallet.tick()) == 1


def test_a_silent_service_changes_nothing():
    wallet = Wallet(deepseek=0.3)
    wallet.tick()
    wallet.tick(deepseek=None)
    assert len(wallet.sent) == 1 and wallet.book["deepseek"]["told"] == money.LOW


def test_a_busy_evening_is_not_a_habit():
    """Час стендовых прогонов не должен пугать «хватит на полдня»: расход считаем от суток."""
    wallet = Wallet(deepseek=5.0)
    wallet.tick()
    wallet.now += 5 * HOUR
    wallet.tick(deepseek=4.0)
    assert wallet.sent == [] and money.days_left(wallet.book["deepseek"], wallet.now) is None


def test_the_clock_of_the_board_may_jump():
    wallet = Wallet(deepseek=6.0)
    wallet.live(2, spend=0.5)
    before = money.days_left(wallet.book["deepseek"], wallet.now)
    money.shift(wallet.book, -40 * DAY)
    assert money.days_left(wallet.book["deepseek"], wallet.now - 40 * DAY) == pytest.approx(before)


# --- в цикле сторожа ------------------------------------------------------------------------------------------------


def _loop(tmp_path, ticks, asked):
    clock = iter(NOON + index * alert.PERIOD_S for index in range(10**6))
    steady = iter(index * alert.PERIOD_S for index in range(10**6))
    sent = []
    alert.run({}, str(tmp_path / "state.json"), lambda text: sent.append(text) or True, fetch=lambda _url: None,
              clock=lambda: next(clock), sleep=lambda _s: None, ticks=ticks, monotonic=lambda: next(steady),
              ask_money=asked)
    return sent


def test_the_watch_asks_twice_an_hour_and_remembers_what_it_said(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(alert, "HEARTBEAT_PATH", str(tmp_path / "beat"))
    asked = []

    def almost_empty(service):
        asked.append(service.key)
        return money.Left(0.3) if service is DEEPSEEK else None

    assert len(_loop(tmp_path, 121, almost_empty)) == 1  # час тактов
    assert asked.count("deepseek") == 3 and "DeepSeek 0,30 $" in capsys.readouterr().out
    assert _loop(tmp_path, 2, almost_empty) == [], "перезапуск сторожа не повторяет сказанное"


def test_how_much_is_left_in_one_command(monkeypatch, capsys):
    monkeypatch.setattr(money, "ask", lambda service: money.Left(392.0) if service is KIE else None)
    money.main()
    assert capsys.readouterr().out == "KIE (Suno) 392 кредита — 32 песни\n"


def test_a_state_written_before_the_money_watch_is_still_read(tmp_path):
    old = {key: value for key, value in rules.new_state().items() if key != "money"}
    (tmp_path / "state.json").write_text(json.dumps(old), encoding="utf-8")
    assert alert.load_state(str(tmp_path / "state.json"))["money"] == {}
