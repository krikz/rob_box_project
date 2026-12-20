"""Общее для тестов скриптов студии.

Ролик движком feed-studio (studio_feed_reel) возможен, только когда каталог движка есть на машине. Чтобы тесты
шли одинаково в CI и на хосте студии, по умолчанию он выключен; тест про ролик включает его сам. Так же разбор
кадров и речи файла Шифу (studio_file_look): на хосте есть whisper и ключ модели, в CI — нет.
"""

import pytest


@pytest.fixture(autouse=True)
def _no_feed_reel_by_default(monkeypatch):
    monkeypatch.setenv("STUDIO_FEED_REEL", "0")
    monkeypatch.setenv("STUDIO_FILE_LOOK", "0")
