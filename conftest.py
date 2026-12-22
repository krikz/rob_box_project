"""Корневой conftest для pytest-конфига, указанного в ./pytest.ini.

Назначение:

1. ``pytest_collection_modifyitems`` — auto-skip тестов с маркером
   ``network`` (``@pytest.mark.network`` или ``pytestmark = pytest.mark.network``),
   если в окружении нет нужных секретов. Это позволяет одной командой
   ``pytest -m 'not network'`` (default в CI) гарантированно работать
   без интернета и без MiniMax-ключа.

2. ``pytest_report_header`` — в начале прогона пишет в отчёт, какие
   секреты найдены / не найдены. Это ускоряет отладку «почему у меня
   integration-тесты skipped».

3. ``pytest_configure`` — гарантирует, что маркеры объявлены, даже если
   pytest.ini почему-то не подхватился (например, в IDE, которая
   подсовывает свой pytest.ini).

До #4932 здесь же жили путь и coverage-гейт пакета ``rob_box_harness``: копии ядра
диалога в монорепо больше нет, её тесты — в krikz/rob_box_dialog_core.
"""

from __future__ import annotations

import os

import pytest

# Список переменных окружения, без которых ``network``-тесты пропускаются.
# Держим плоский список, чтобы было легко grep-нуть.
NETWORK_REQUIRED_ENV_VARS: tuple[str, ...] = (
    "MINIMAX_API_KEY",
    # Расширяйте по мере добавления новых сетевых провайдеров.
    # Например: "DEEPSEEK_API_KEY", "OPENAI_API_KEY".
)


def _network_env_available() -> bool:
    """True, если в окружении есть хотя бы один из обязательных секретов.

    Намеренно возвращаем ``True`` при пустом списке — пусть разработчик
    сам решает, какие секреты обязательны для его network-тестов.
    """
    if not NETWORK_REQUIRED_ENV_VARS:
        return True
    return any(os.environ.get(var) for var in NETWORK_REQUIRED_ENV_VARS)


def _register_markers(config: pytest.Config) -> None:
    """Регистрирует маркеры ещё раз, чтобы IDE/чужой conftest не сломал это.

    Идемпотентно: ``addinivalue_line("markers", ...)`` уже мог быть
    зарегистрирован в pytest.ini — pytest сам дедуплицирует.
    """
    for name, desc in (
        ("unit", "fast unit tests (no I/O, no network, no hardware)"),
        ("harness", "tests for the harness framework itself"),
        ("integration", "integration tests requiring live network or hardware"),
        ("network", "tests that need real network access (MiniMax, etc.)"),
        ("slow", "tests taking >1 second"),
    ):
        try:
            config.addinivalue_line("markers", f"{name}: {desc}")
        except Exception:  # noqa: BLE001 — pytest сам бросает, если дубликат
            pass


def pytest_configure(config: pytest.Config) -> None:
    """Pytest hook: регистрирует маркеры (страховка от IDE/чужого pytest.ini)."""
    _register_markers(config)


def pytest_report_header(config: pytest.Config) -> str | list[str]:
    """Печатает в шапке отчёта статус сетевых секретов."""
    lines: list[str] = []
    if NETWORK_REQUIRED_ENV_VARS:
        present = [v for v in NETWORK_REQUIRED_ENV_VARS if os.environ.get(v)]
        missing = [v for v in NETWORK_REQUIRED_ENV_VARS if not os.environ.get(v)]
        if present:
            lines.append(f"network secrets present: {', '.join(present)}")
        if missing:
            lines.append(
                f"network secrets missing: {', '.join(missing)} "
                f"(network tests will be skipped)"
            )
    return lines


def pytest_collection_modifyitems(
    config: pytest.Config,
    items: list[pytest.Item],
) -> None:
    """Auto-skip ``network``-тестов, если секреты недоступны.

    Работает в трёх режимах:
    * явный ``-m network``         → решает пользователь; skip-аем всё равно,
                                     если секретов нет (CI без сети это и ждёт);
    * явный ``-m 'not network'``   → скип не нужен, не трогаем выборку;
    * без ``-m`` вообще            → при отсутствии секретов скипаем, чтобы
                                     ``pytest`` (который по умолчанию берёт всё)
                                     не падал из-за сети.
    """
    markexpr = config.getoption("-m", default="") or ""
    wants_network = "network" in markexpr and "not network" not in markexpr
    wants_no_network = "not network" in markexpr
    if wants_no_network:
        return  # пользователь явно попросил без сети — ничего не делаем
    if _network_env_available():
        return  # секреты есть — пусть тесты идут
    env_hint = ", ".join(NETWORK_REQUIRED_ENV_VARS) or "<none configured>"
    if wants_network:
        # Пользователь явно попросил network, но секретов нет — фейлим
        # честно, чтобы он не думал, что тесты «прошли».
        for item in items:
            if "network" in item.keywords:
                item.add_marker(
                    pytest.mark.skip(
                        reason=(
                            f"network test requested but no secrets available "
                            f"(need one of: {env_hint})"
                        )
                    )
                )
        return
    # Без -m: молча скипаем network-тесты.
    for item in items:
        if "network" in item.keywords:
            item.add_marker(
                pytest.mark.skip(
                    reason=(
                        "auto-skipped: no network secrets in env "
                        f"(need one of: {env_hint})"
                    )
                )
            )
