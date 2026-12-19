"""Наблюдатель F: Update Robot (action: status) на фейковом zenoh."""

from __future__ import annotations

import pytest
from chuangong import AGENT_VERSION
from chuangong import __main__ as cli
from chuangong import release_format as rf
from chuangong.registry import RegistryError
from chuangong.status import collect, registry_pointer, registry_release, release_images, render, verdict
from fakes import FakeZenoh


def _rec(node, state="available", available="2026.11.09-1", **kw):
    return {"node": node, "state": state, "available": available, "staged": None, "current": None, **kw}


KEY = "robots/RBXU100001/ops/chuangong/state/"


def test_all_nodes_from_subscription():
    z = FakeZenoh(stream=[(KEY + n, _rec(n)) for n in ("main", "vision", "sound")] + [(KEY + "main", "junk")])
    found, notes = collect(z, "RBXU100001", wait_s=5)
    assert set(found) == {"main", "vision", "sound"}
    ok, problems = verdict(found, "2026.11.09-1")
    assert ok and problems == []
    text = render("RBXU100001", found, ok, problems, notes)
    assert "| vision | available | 2026.11.09-1 |" in text
    assert "все узлы отчитались" in text


def test_missing_node_and_error_state_fail():
    z = FakeZenoh(
        stored=[(KEY + "main", _rec("main"))],
        stream=[(KEY + "vision", _rec("vision", state="fetch_error", reason="bad_signature: x"))],
    )
    found, _ = collect(z, "RBXU100001", wait_s=5)
    ok, problems = verdict(found, None)
    assert not ok
    assert "sound: нет отчёта агента" in problems
    assert any(p.startswith("vision: fetch_error") for p in problems)


def test_wrong_release_and_split_brain_fail():
    found = {"main": _rec("main"), "vision": _rec("vision", available="2026.11.08-3"), "sound": _rec("sound")}
    ok, problems = verdict(found, "2026.11.09-1")
    assert not ok
    assert any("vision: релиз 2026.11.09-1 не виден" in p for p in problems)
    assert any("разные релизы" in p for p in problems)


def test_no_wait_no_subscription():
    z = FakeZenoh(stream=[(KEY + "main", _rec("main"))])
    found, notes = collect(z, "RBXU100001", wait_s=0)
    assert found == {}
    assert len(notes) == 1


# --- подписка, оборванная раньше срока: 10.12.2026 пульт слушал 124 с из 360 (шёл деплой, роутер Main Pi
# перезапускался) и доложил «sound: нет отчёта агента» при исправно тикающем агенте.


def _clock(*moments):
    ticks = iter(moments)
    return lambda: next(ticks)


def test_subscription_cut_short_is_not_reported_as_a_silent_agent():
    z = FakeZenoh(stream=[(KEY + n, _rec(n)) for n in ("main", "vision")])
    found, notes = collect(z, "RBXU100001", wait_s=360, clock=_clock(1000.0, 1124.0))
    assert set(found) == {"main", "vision"}
    assert notes[-1].endswith("до 360 с: узлов 2; поток оборвался через 124 с — роутер закрыл соединение")

    ok, problems = verdict(found, None, notes=notes)
    assert not ok
    assert problems == [
        "sound: нет отчёта агента — подписку оборвали раньше срока, это не доказывает отказ агента; повторите запуск"
    ]
    assert "поток оборвался через 124 с" in render("RBXU100001", found, ok, problems, notes)


def test_subscription_that_lasted_its_time_reports_a_silent_agent():
    z = FakeZenoh(stream=[(KEY + n, _rec(n)) for n in ("main", "vision")])
    found, notes = collect(z, "RBXU100001", wait_s=360, clock=_clock(1000.0, 1358.0))
    assert "поток оборвался" not in notes[-1]
    assert verdict(found, None, notes=notes) == (False, ["sound: нет отчёта агента"])


def test_all_nodes_early_is_not_a_cut_subscription():
    z = FakeZenoh(stream=[(KEY + n, _rec(n)) for n in ("main", "vision", "sound")])
    found, notes = collect(z, "RBXU100001", wait_s=360, clock=_clock(1000.0, 1010.0))
    assert "поток оборвался" not in notes[-1]
    assert verdict(found, None, notes=notes) == (True, [])


# --- сверка с реестром: status проверяет весь путь доставки (сборка → реестр → три платы → пульт), #4375


def _all_nodes(available="2026.11.09-1"):
    return {n: _rec(n, available=available) for n in ("main", "vision", "sound")}


def test_registry_pointer_is_read_the_way_a_node_reads_it(world):
    assert registry_pointer(world.registry, "dev", world.pubkey) == ("2026.11.09-1", None)


def test_registry_pointer_gives_a_reason_instead_of_raising(world, tmp_path):
    tampered = rf.dumps(world.release).replace(b"abc1234", b"evil999")  # как в test_agent: подпись не сойдётся
    world.publish("2026.11.09-1", release_bytes=tampered)
    name, reason = registry_pointer(world.registry, "dev", world.pubkey)
    assert name is None and reason.startswith("bad_signature")

    world.publish("2026.11.09-1")
    name, reason = registry_pointer(world.registry, "dev", tmp_path / "нет-ключа.pub")
    assert name is None and reason.startswith("no_pubkey")

    world.transport.manifests.clear()
    assert registry_pointer(world.registry, "dev", world.pubkey) == (None, "нет указателя канала dev")


def test_unreachable_registry_is_a_problem_not_a_crash(world):
    class Down:
        def get_manifest(self, repo, reference):
            raise RegistryError("GET http://registry.test/v2/…: [Errno 113] No route to host")

    name, reason = registry_pointer(Down(), "dev", world.pubkey)
    assert name is None and reason.startswith("registry_unreachable")
    ok, problems = verdict(_all_nodes(), None, pointer=name, pointer_error=reason)
    assert not ok and problems == [f"реестр: {reason}"]


def test_path_is_closed_when_all_nodes_see_the_registry_pointer(world):
    pointer, error = registry_pointer(world.registry, "dev", world.pubkey)
    ok, problems = verdict(_all_nodes(), None, pointer=pointer, pointer_error=error)
    assert ok and problems == []
    text = render("RBXU100001", _all_nodes(), ok, problems, [], "канал `dev` → `2026.11.09-1`, подпись верна")
    assert "**Реестр:** канал `dev` → `2026.11.09-1`, подпись верна" in text
    assert text.index("**Реестр:**") < text.index("**Итог:**")


def test_node_behind_the_registry_pointer_is_named(world):
    """Сборка выложила новый релиз, а плата его не видит: раньше status был зелёным — узлы согласны между собой."""
    world.publish("2026.11.10-1")
    pointer, error = registry_pointer(world.registry, "dev", world.pubkey)
    assert (pointer, error) == ("2026.11.10-1", None)
    found = _all_nodes()  # все три видят вчерашний релиз
    assert verdict(found, None) == (True, [])  # без сверки с реестром отставания не видно
    ok, problems = verdict(found, None, pointer=pointer, pointer_error=error)
    assert not ok
    assert problems == [f"{n}: в реестре 2026.11.10-1, узел видит 2026.11.09-1" for n in ("main", "sound", "vision")]


def test_render_without_registry_is_unchanged():
    found = _all_nodes()
    assert "Реестр" not in render("RBXU100001", found, True, [], [])


# --- CLI


class _Zenoh:
    agent_version = AGENT_VERSION  # узлы со свежей установкой; тест про старый агент подменяет

    def __init__(self, url):
        self.url = url

    def get(self, selector):
        return [(KEY + n, _rec(n, agent_version=self.agent_version)) for n in ("main", "vision", "sound")]

    def subscribe(self, selector, timeout_s):
        return []


@pytest.fixture
def status_cli(world, monkeypatch):
    """`chuangong status` с подставными zenoh и реестром; возвращает функцию запуска."""
    import chuangong.registry as registry_module
    import chuangong.zenoh_rest as zenoh_module

    monkeypatch.setattr(zenoh_module, "ZenohRest", _Zenoh)
    monkeypatch.setattr(registry_module, "Registry", lambda url: world.registry)

    def run(*extra):
        return cli.main(
            ["status", "--robot-id", "RBXU100001", "--zenoh", "http://main.test:8000", "--wait-s", "0", *extra]
        )

    return run


def test_cli_without_registry_does_not_touch_it(status_cli, world, capsys):
    assert status_cli() == 0
    assert "Реестр" not in capsys.readouterr().out
    assert world.transport.calls == []


def test_cli_with_registry_checks_the_whole_path(status_cli, world, capsys, tmp_path):
    summary = tmp_path / "summary.md"
    args = ("--registry", "http://registry.test", "--pubkey", str(world.pubkey), "--summary", str(summary))
    assert status_cli(*args) == 0
    out = capsys.readouterr().out
    registry_line = "канал `dev` → `2026.11.09-1`, подпись верна, образы релиза в реестре: 6 из 6"
    assert f"**Реестр:** {registry_line} (http://registry.test)" in out
    assert (
        "реестр http://registry.test, канал dev: 2026.11.09-1; образы релиза в реестре: 6 из 6" in out
    )  # «как собирали»
    assert summary.read_text(encoding="utf-8") in out

    world.publish("2026.11.10-1")  # новый релиз в реестре, платы его ещё не видят
    assert status_cli(*args) == 1
    assert "main: в реестре 2026.11.10-1, узел видит 2026.11.09-1" in capsys.readouterr().out


def test_cli_reports_unreadable_pointer_and_fails(status_cli, world, capsys):
    world.transport.manifests.clear()
    assert status_cli("--registry", "http://registry.test", "--pubkey", str(world.pubkey)) == 1
    out = capsys.readouterr().out
    assert "**Реестр:** указатель канала `dev` не прочитан (http://registry.test)" in out
    assert "- реестр: нет указателя канала dev" in out


def test_status_pubkey_defaults_to_the_key_in_the_repo(tmp_path):
    assert cli._status_pubkey(str(tmp_path / "k.pub")) == tmp_path / "k.pub"
    in_repo = cli._status_pubkey("")
    assert in_repo.name == "release.pub" and in_repo.parent.name == "keys" and in_repo.is_file()


# --- версия агента на плате против кода пульта


# Что пульт советует, когда агент на плате отстал от репозитория (#4375).
AGENT_REMEDY = "его обновит деплой develop (scripts/deploy/sync_host_files.sh)"


def test_outdated_agent_on_a_node_is_named():
    """09.12: на платах агент 0.1.0 от 11.11 — без activate/rollback/cancel, а status был зелёным."""
    found = _all_nodes()
    for record in found.values():
        record["agent_version"] = "0.2.3"
    found["sound"]["agent_version"] = "0.1.0"
    assert verdict(found, None) == (True, [])  # без ожидаемой версии — как раньше
    ok, problems = verdict(found, None, expected_agent="0.2.3")
    assert not ok
    assert problems == [f"sound: агент 0.1.0, в репо 0.2.3 — {AGENT_REMEDY}"]
    text = render("RBXU100001", found, ok, problems, [])
    assert text.splitlines()[2].endswith("| reason | agent_version |")
    assert "| sound | available | 2026.11.09-1 |" in text and text.count("| 0.1.0 |") == 1


def test_cli_fails_while_nodes_run_an_older_agent(status_cli, monkeypatch, capsys):
    monkeypatch.setattr(_Zenoh, "agent_version", "0.1.0")
    assert status_cli() == 1
    out = capsys.readouterr().out
    for node in ("main", "vision", "sound"):
        assert f"- {node}: агент 0.1.0, в репо {AGENT_VERSION} — {AGENT_REMEDY}" in out


# --- образы релиза под указателем канала лежат в реестре (#4375) -----------------------------------------------
#
# release.yaml называет образы по digest, ночная чистка реестра считает их по тегам. Указатель канала двигает
# только полная сборка; после N сборок одного сервиса его образ из релиза вычищается. Подпись при этом верна.


def _drop_image(world, role, service):
    """Чистка реестра удалила манифест образа; release.yaml и указатель канала остались."""
    repo, digest = world.images[role][service].split("/", 1)[1].split("@")
    del world.transport.manifests[(repo, digest)]


def test_release_images_are_all_in_the_registry(world):
    release, error = registry_release(world.registry, "dev", world.pubkey)
    assert error is None
    assert release_images(world.registry, release) == (6, [], None)


def test_image_purged_from_the_registry_is_named_by_role_and_service(world):
    _drop_image(world, "main", "main-svc1")
    _drop_image(world, "sound", "sound-svc0")
    release, _ = registry_release(world.registry, "dev", world.pubkey)

    checked, missing, error = release_images(world.registry, release)

    assert (checked, missing, error) == (6, ["main/main-svc1", "sound/sound-svc0"], None)


def test_images_are_checked_without_downloading_them(world):
    """18 образов робота весят гигабайты: пульт спрашивает HEAD манифеста, блобы не трогает."""
    release, _ = registry_release(world.registry, "dev", world.pubkey)
    world.transport.calls.clear()

    release_images(world.registry, release)

    assert {method for method, _, _ in world.transport.calls} == {"HEAD"}
    assert all("/manifests/sha256:" in url for _, url, _ in world.transport.calls)


def test_external_images_are_not_looked_up_in_the_site_registry(world):
    """Сторонние образы плата берёт из их реестров: в реестре площадки их нет, и это не пропажа."""
    release, _ = registry_release(world.registry, "dev", world.pubkey)
    world.transport.calls.clear()

    release_images(world.registry, release)

    assert not [url for _, url, _ in world.transport.calls if "ab" * 32 in url or "zenoh" in url]


def test_registry_that_fails_midway_is_a_reason_not_a_crash(world):
    release, _ = registry_release(world.registry, "dev", world.pubkey)

    class Flaky:
        def manifest_exists(self, repo, digest):
            raise RegistryError("манифест krikz/rob_box:sha256:…: HTTP 502")

    checked, missing, error = release_images(Flaky(), release)

    assert checked == 0 and missing == []
    assert error.startswith("main/main-svc0: ") and "HTTP 502" in error


def test_path_is_not_closed_while_the_release_cannot_be_downloaded(world):
    """Три узла видят релиз, подпись верна — и всё же релиз не доставить: это не «всё хорошо»."""
    ok, problems = verdict(_all_nodes(), None, pointer="2026.11.09-1", missing_images=["main/main-svc1"])

    assert not ok
    assert problems == [
        "реестр: у релиза 2026.11.09-1 нет образов main/main-svc1 — релиз не скачать. "
        "Пересобрать (L: Build All Services) и проверить чистку реестра"
    ]


def test_unfinished_image_check_is_a_problem_too(world):
    ok, problems = verdict(_all_nodes(), None, pointer="2026.11.09-1", images_error="main/main-svc0: HTTP 502")

    assert not ok
    assert problems == ["реестр: образы релиза 2026.11.09-1 не проверены — main/main-svc0: HTTP 502"]


def test_cli_fails_and_names_the_purged_image(status_cli, world, capsys):
    _drop_image(world, "vision", "vision-svc0")

    assert status_cli("--registry", "http://registry.test", "--pubkey", str(world.pubkey)) == 1

    out = capsys.readouterr().out
    assert "подпись верна, образов релиза в реестре нет: 1 из 6 (http://registry.test)" in out
    assert "нет образов vision/vision-svc0 — релиз не скачать" in out
