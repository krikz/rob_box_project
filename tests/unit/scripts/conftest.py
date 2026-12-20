"""Общее для тестов скриптов студии.

Ролик движком feed-studio (studio_feed_reel) возможен, только когда каталог движка есть на машине. Чтобы тесты
шли одинаково в CI и на хосте студии, по умолчанию он выключен; тест про ролик включает его сам.
"""

import pytest


@pytest.fixture(autouse=True)
def _no_feed_reel_by_default(monkeypatch):
    monkeypatch.setenv("STUDIO_FEED_REEL", "0")
