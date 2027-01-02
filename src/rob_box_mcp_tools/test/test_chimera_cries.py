"""Крик зверя: «изобрази слона» (ADR-0175 §2.1, #5542).

Поставка - ``sound_pack/chimera``: крик объявляется, только если файл цел. Какой крик играть, решают слова человека; без
них - случай, но не тот же, что в прошлый раз. Успех тул сам не объявляет: крик зазвучал - ``pending``, итог приходит
событием ноды звука.
"""

from __future__ import annotations

import json
import shutil
import threading
from pathlib import Path

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.plan.cries import BEASTS
from rob_box_dialog_msgs.msg import SoundEvent
from rob_box_mcp_tools import chimera_package as package

from ._ros_stubs import RosStubs

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.tools import sound as sound_module
    from rob_box_mcp_tools.tools.chimera import ChimeraPerformTool
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit


def _repo_cries() -> Path:
    """Поставка лежит в чекауте. Идём вверх до profile.json: в CI и в чекауте число уровней разное."""
    return next(root / "sound_pack" / "chimera" for root in Path(__file__).resolve().parents
                if (root / "sound_pack" / "chimera" / "profile.json").is_file())


CRIES = package.read_cries(str(_repo_cries()))
ROW = package.Cry("слон", "труба", "elephant_trumpet.wav", ("труб",))
TOOT = package.Cry("слон", "гудок", "elephant_toot.wav", ("гуд",))
HISS = package.Cry("аллигатор", "шипение", "alligator_hiss.wav", ("шип",))


class _Node:
    """Нода-заглушка: ``answer(запрос)`` - что ответит нода звука (``None`` - молчит)."""

    def __init__(self, answer):
        self._answer, self.asked, self.subs = answer, [], {}

    def create_publisher(self, _type, topic, _depth):
        assert topic == sound_module.TRIGGER_TOPIC
        return self

    def publish(self, msg):
        body = json.loads(msg.data)
        self.asked.append(body)
        event = self._answer(body)
        if event is not None:
            threading.Thread(target=self.subs[sound_module.EVENT_TOPIC], args=(event,)).start()

    def create_subscription(self, _type, topic, callback, _depth):
        self.subs[topic] = callback

    def get_logger(self):
        return self

    def info(self, *_args, **_kwargs):
        pass

    warning = error = debug = info


def _says(kind, reason=""):
    def answer(body):
        event = SoundEvent()
        event.kind, event.request_id, event.reason, event.sound = kind, body["request_id"], reason, body["sound"]
        return event

    return answer


def _tool(answer=_says(SoundEvent.KIND_STARTED), cries=(ROW, TOOT, HISS)):
    node = _Node(answer)
    return ChimeraPerformTool(node, cries=cries), node


# --- поставка -------------------------------------------------------------------------------------------------------


def test_every_animal_has_several_cries_of_its_own():
    """Зверя узнаёт ядро: без крика в поставке — отказ на ровном месте. А один и тот же писк на каждую просьбу надоедает
    со второго раза."""
    by_creature: dict = {}
    for cry in CRIES:
        by_creature.setdefault(cry.creature, []).append(cry.name)
    assert set(by_creature) == set(kn.CREATURE_FORMS)
    assert all(len(names) == len(set(names)) >= 2 for names in by_creature.values()), by_creature
    assert len({cry.file for cry in CRIES}) == len(CRIES)


def test_the_profile_declares_every_file_of_the_folder():
    """Файл без строки профиля нода звука не загрузит, строка без файла - крик, которого нет."""
    folder = _repo_cries()
    rows = json.loads((folder / package.PROFILE_NAME).read_text(encoding="utf-8"))["calls"]
    assert {row["file"] for row in rows} == {path.name for path in folder.glob("*.wav")}
    assert len(CRIES) == len(rows), "у части криков sha256 или формат не сошлись"


@pytest.mark.parametrize("spoil", [
    lambda path: path.unlink(),
    lambda path: path.write_bytes(path.read_bytes()[:-1] + bytes([path.read_bytes()[-1] ^ 1])),
])
def test_a_missing_or_spoiled_file_is_not_offered(tmp_path, spoil):
    folder = tmp_path / "chimera"
    shutil.copytree(_repo_cries(), folder)
    victim = CRIES[0]
    spoil(folder / victim.file)
    left = package.read_cries(str(folder))
    assert victim.file not in {cry.file for cry in left} and len(left) == len(CRIES) - 1
    assert not package.verified_clip(str(folder), victim.file)
    assert package.verified_clip(str(folder), CRIES[-1].file)


@pytest.mark.parametrize("body", [None, "не json", "[]", '{"calls": null}', '{"calls": ["крик"]}'])
def test_a_broken_profile_is_no_cries_and_no_crash(tmp_path, body):
    if body is not None:
        (tmp_path / package.PROFILE_NAME).write_text(body, encoding="utf-8")
    assert package.read_cries(str(tmp_path)) == () and package.creatures(str(tmp_path)) == ()


def test_a_name_with_a_path_is_not_a_clip():
    assert not package.verified_clip(str(_repo_cries()), "../sound_catalog.json")


# --- какой крик -----------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("text, creature, names", [
    ("порычи аллигатором", "аллигатор", {"рык", "рёв"}),
    ("пореви крокодилом", "аллигатор", {"рык", "рёв"}),
    ("пошипи аллигатором", "аллигатор", {"шипение"}),
    ("протруби слоном", "слон", {"труба", "клич"}),
    ("полай как тюлень", "тюлень", {"лай", "короткий лай"}),
    ("пореви тюленем", "тюлень", {"рёв"}),
    ("почирикай птичкой", "птица", {"щебет"}),
    ("посвисти птичкой", "птица", {"свист"}),
    ("порычи львом", "медведь", {"рёв", "рык"}),
])
def test_words_choose_the_cry(text, creature, names):
    picked = {package.pick_cry(CRIES, creature, text, last="").name for _attempt in range(60)}
    assert picked == names
    only = next(iter(names))
    assert len(names) > 1 or package.pick_cry(CRIES, creature, text, last=only).name == only


@pytest.mark.parametrize("beast", BEASTS, ids=lambda beast: beast.caption)
def test_the_caption_of_a_tale_names_the_cry(beast):
    """Подпись, которую ставит сказка («(воет волк)»), выбирает крик зверя, а не любой: крокодил рычит, а не шипит."""
    own = [cry for cry in CRIES if cry.creature == beast.sound]
    said = beast.caption.replace("ё", "е").split()
    fit = {cry.name for cry in own if any(stem in word for stem in cry.words for word in said)}
    picked = {package.pick_cry(CRIES, beast.sound, beast.caption, last="").name for _attempt in range(40)}
    assert picked == (fit or {cry.name for cry in own})
    assert fit or beast.caption in ("(поёт птица)", "(кричит тюлень)"), "подпись крика не называет"


def test_without_such_words_the_cry_is_never_the_same_twice():
    last = ""
    heard = set()
    for _attempt in range(60):
        cry = package.pick_cry(CRIES, "слон", "изобрази слона", last)
        assert cry.creature == "слон" and cry.name != last
        heard.add(cry.name)
        last = cry.name
    assert heard == {cry.name for cry in CRIES if cry.creature == "слон"}


def test_the_only_cry_repeats_and_a_stranger_has_none():
    assert package.pick_cry((ROW,), "слон", "", last="труба") == ROW
    assert package.pick_cry((ROW,), "дракон", "", last="") is None


def test_no_cry_is_called_by_the_name_of_the_animal_itself():
    """Начало слова крика не должно найтись в «слоном» или «птичкой»: тогда выбирали бы не слова, а имя."""
    for cry in CRIES:
        assert cry.words, cry
        for form in kn.CREATURE_FORMS[cry.creature]:
            assert not [stem for stem in cry.words if stem in form], (cry.name, form)


# --- тул ------------------------------------------------------------------------------------------------------------


def test_the_schema_offers_the_animals_of_the_delivery():
    creature, text = _tool()[0].parameters
    assert (creature.name, creature.required, creature.enum) == ("creature", True, ["слон", "аллигатор"])
    assert (text.name, text.required, text.enum) == ("text", False, None)


def test_the_sound_node_is_asked_for_the_file_and_the_cry_is_still_going():
    tool, node = _tool()
    out = tool.execute(creature="слон", text="протруби слоном")
    [asked] = node.asked
    assert (asked["sound"], asked["source"]) == ("elephant_trumpet.wav", "chimera")
    assert out.data == {"status": "pending", "reason": "started", "call": "труба", "clip": "elephant_trumpet.wav",
                        "request_id": asked["request_id"]}
    assert out.message is None and out.error is None  # крик говорит за себя


def test_a_cry_that_is_going_is_not_logged_as_a_failed_tool():
    """#5542, сеанс Шифу 12.12: рык прозвучал, а в журнале - «❌ Инструмент chimera_perform завершился с ошибкой»."""
    from rob_box_mcp_tools.tool_outcome import tool_outcome

    out = _tool()[0].execute(creature="слон")
    assert tool_outcome("chimera_perform", out.success, out.data, out.error) == (
        "info", "⏳ Инструмент chimera_perform принят, исход придёт событием: started")


def test_two_requests_in_a_row_sound_different():
    tool, node = _tool()
    for _attempt in range(6):
        tool.execute(creature="слон", text="изобрази слона")
    files = [asked["sound"] for asked in node.asked]
    assert all(one != two for one, two in zip(files, files[1:])), files


@pytest.mark.parametrize("answer, status, reason, said", [
    (_says(SoundEvent.KIND_SKIPPED, "busy"), "rejected", "busy", "Не вышло изобразить."),
    (_says(SoundEvent.KIND_SKIPPED, "not_found"), "rejected", "missing_file", "Крик не нашёлся — изобразить нечем."),
    (_says(SoundEvent.KIND_SKIPPED), "rejected", "error", "Не вышло изобразить."),
    (_says(SoundEvent.KIND_FINISHED), "done", None, "Вот так."),  # начало потерялось, пришёл только конец
])
def test_the_answer_of_the_sound_node_is_the_outcome(answer, status, reason, said):
    out = _tool(answer)[0].execute(creature="слон")
    assert (out.data["status"], out.data["reason"], out.message) == (status, reason, said)
    assert out.success is (status == "done") and out.error == (None if out.success else said)


def test_a_silent_sound_node_is_a_timeout(monkeypatch):
    monkeypatch.setattr(sound_module, "sound_deadline_s", lambda: 0.05)
    out = _tool(lambda _body: None)[0].execute(creature="слон")
    assert out.data["status"] == "timeout" and out.message == "Не слышу, чтобы крик зазвучал."


def test_nothing_to_play_never_asks_the_sound_node():
    tool, node = _tool()
    out = tool.execute(creature="дракон")
    assert (out.data["status"], out.data["reason"]) == ("rejected", "unknown_creature")
    assert out.message == "Такого зверя изобразить не умею."
    empty, silent = _tool(cries=())
    assert empty.execute(creature="слон").data["reason"] == "missing_file"
    assert empty.parameters[0].enum is None
    assert node.asked == silent.asked == []
