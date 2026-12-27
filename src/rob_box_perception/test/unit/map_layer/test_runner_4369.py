"""Слой карты за работой: от сигналов ноды до файла и темы (ADR-0169 §2, #4369)."""

from __future__ import annotations

import json
import sqlite3
from dataclasses import replace
from pathlib import Path

import pytest

from rob_box_nav_common import localization_guard_status
from rob_box_nav_common.rtabmap_stats import MapUpdate
from rob_box_perception import people_names_topic
from rob_box_perception.active_map import MapId
from rob_box_perception.camera_frame import CameraFrame, Detection, Place, payload
from rob_box_perception.map_layer import CONFIRMED, MapItem, photos, portraits, store
from rob_box_perception.map_layer.runner import MapLayerRunner
from rob_box_perception.rtabmap_mode import LOCALIZATION, MAPPING

from .scene import free_grid

RECORD = json.loads((Path(__file__).parent / "workshop_2026_12_21.json").read_text(encoding="utf-8"))

HOME = MapId("/maps/home.db", 1797957123.5)
DACHA = MapId("/maps/dacha.db", 1797960000.0)
HERE = (0.0, 0.0, 0.0)
ASIDE = (0.0, 1.0, -0.4)
AWAY = (0.0, 0.0, 3.0)
COUCH = Detection("couch", 640.0, 400.0, Place(2.0, 0.0, 2.0, 2.0))
JPEG = b"\xff\xd8 couch"


class Node:
    """Нода слоя без ROS: её часы, активная карта и всё, что слой сказал."""

    def __init__(self, root: Path) -> None:
        self.now = 1000.0
        self.map = HOME
        self.said = []
        self.journal = []
        self.runner = MapLayerRunner(root, self._active_map, self._publish, lambda *line: self.journal.append(line))

    def _active_map(self) -> MapId:
        if isinstance(self.map, Exception):
            raise self.map
        return self.map

    def _publish(self, text: str) -> None:
        self.said.append(json.loads(text))

    def wait(self, seconds: float = 0.0) -> None:
        self.now += seconds
        self.runner.tick(self.now)

    def guard(self, lost: bool = False) -> None:
        reason = localization_guard_status.REASON_ODOM
        self.runner.on_guard(localization_guard_status.payload(lost, reason, self.now, self.now), self.now)

    def update(self, base=HERE, correction=HERE, path_m=7.0) -> None:
        self.runner.on_update(MapUpdate(base, correction, path_m), self.now)

    def localize(self) -> "Node":
        """Робот нашёл себя на готовой карте, сетка её пришла, камера работает."""
        self.runner.on_mode(LOCALIZATION, self.now)
        self.guard()
        self.wait()
        self.update()
        self.runner.on_grid(free_grid())
        self.now += 10.0
        self.frame()
        assert self.said[-1]["collecting"]
        return self

    def frame(self, *detections: Detection, camera=HERE, status: str = "ok", age: float = 0.0, link=True) -> None:
        """Кадр, снятый ``age`` секунд назад; следом узел карты привязывается к ней."""
        frame = CameraFrame(self.now - age, RECORD["image_width"], camera, status, detections)
        self.runner.on_frame(payload(frame), self.now)
        self.now = round(self.now + 0.2, 3)  # штамп кадра в теме — до миллисекунд, ответ узнаёт кадр по нему
        if link:
            self.update()
        self.runner.tick(self.now)

    def look_away(self, seconds: float) -> None:
        """Смотреть в пустой угол; кадров два в секунду, как у детектора на роботе."""
        for _ in range(round(seconds * 2.0)):
            self.frame(camera=AWAY)
            self.wait(0.3)

    def meet_couch(self, **frame) -> None:
        """Увидеть диван с двух мест."""
        for camera in (HERE, HERE, HERE, HERE, ASIDE):
            self.frame(COUCH, camera=camera, **frame)

    def items(self):
        """Предметы последнего сообщения: (класс, состояние, сколько раз видели)."""
        return [(item["class_name"], item["state"], item["hits"]) for item in self.said[-1]["items"]]

    def portray(self, nickname: str = "Рыжик", photo: bytes = b"", **frame) -> float:
        """Снять диван и показать его модели; она придумала ему кличку. Вернуть штамп снимка."""
        stamp = self.now
        self.frame(COUCH, **frame)
        self.answer(stamp, nickname, photo=photo)
        return stamp

    def answer(self, stamp: float, nickname: str = "Рыжик", item_id: str = "", photo: bytes = b"") -> None:
        """Ответ модели о снимке; не сказано о ком — о единственном Предмете темы."""
        about = item_id or self.said[-1]["items"][0]["item_id"]
        told = portraits.Answer(about, stamp, portraits.YES, ("рыжая обивка",), nickname, photo=photo)
        self.runner.on_portrait(portraits.payload(told))
        self.wait()

    def rename(self, nickname: str, item_id: str = "", class_name: str = ""):
        """Человек дал кличку; не сказано чему — тому, что перед камерой."""
        return self.runner.rename(item_id, class_name, nickname, self.now)

    def nickname(self) -> str:
        """Кличка единственного Предмета темы."""
        (item,) = self.said[-1]["items"]
        return item["portrait"]["nickname"]

    def told(self, *levels: str):
        """Строки журнала этой важности."""
        return [line for level, line in self.journal if level in levels]


@pytest.fixture
def node(tmp_path) -> Node:
    return Node(tmp_path)


def test_workshop_chair_goes_all_the_way_to_the_topic_and_the_file(node, tmp_path):
    """Оборот робота по записи мастерской: один стул в теме и на диске, и после перезапуска он же."""
    node.localize()
    start = node.now
    for stamp, x, y, yaw, boxes in RECORD["turn"]:
        node.now = start + stamp
        node.frame(*(Detection(*box[:3], Place(*box[3:])) for box in boxes), camera=(x, y, yaw))
    (told,) = node.said[-1]["items"]
    node.runner.stop()

    assert [path.name for path in tmp_path.iterdir()] == ["home.1797957123500.json"]
    reborn = Node(tmp_path)
    reborn.wait()
    (chair,) = reborn.said[-1]["items"]
    assert (reborn.said[-1]["map"], chair["item_id"]) == ("home", told["item_id"])
    assert (chair["class_name"], chair["state"]) == ("chair", CONFIRMED)
    assert (chair["x"], chair["y"]) == pytest.approx((-0.12, -1.14), abs=0.1)


def test_says_what_it_waits_for(node):
    """Каждая причина — своими словами: по ней видно, что чинить."""
    whys = []

    def then(step) -> None:
        step()
        node.wait()
        whys.append(node.said[-1]["why"])

    node.map = MapId("/maps/home.db", None)
    then(lambda: None)
    then(lambda: node.runner.on_mode(MAPPING, node.now))
    then(lambda: node.runner.on_mode(LOCALIZATION, node.now))
    node.map = HOME
    then(lambda: node.guard(lost=True))
    then(node.guard)
    then(lambda: node.runner.on_guard("{}", node.now))
    then(node.guard)
    then(node.update)
    node.now += 10.0
    then(lambda: None)
    then(lambda: node.frame(camera=None, status="transform_stale"))
    then(lambda: node.runner.on_frame("{}", node.now))
    then(lambda: node.frame(age=node.now))
    then(node.frame)
    then(lambda: node.runner.on_grid(free_grid()))
    assert whys == [
        "режим rtabmap неизвестен",
        "идёт съёмка карты",
        "активная карта неизвестна",
        "сторож локализации закрыт",
        "жду привязки к карте: карта сменилась",
        "сторож локализации закрыт",
        "жду привязки к карте: сторож локализации закрывался",
        "жду покоя",
        "кадры камеры не приходят",
        "где камера, неизвестно: transform_stale",
        "кадры камеры чужого формата",
        "кадры камеры опаздывают или сняты по другим часам",
        "но не старим: нет сетки карты",
        "",
    ]
    assert [message["collecting"] for message in node.said] == [False] * 12 + [True] * 2
    assert [line for line in node.told("info") if line.startswith("карта ")][-2:] == [
        "карта home: коплю предметы, но не старим: нет сетки карты",
        "карта home: коплю предметы",
    ]


@pytest.mark.parametrize("age, hits", [(1.0, 5), (-1.0, 5), (5.0, None), (-5.0, None)])
def test_only_frames_of_these_clocks_reach_the_map(node, age, hits):
    """Боевая нода слышит и симулятор стенда: его кадры на других часах и в карту мастерской попасть не должны."""
    node.localize()
    node.meet_couch(age=age)
    node.look_away(2.0)
    assert node.items() == ([] if hits is None else [("couch", CONFIRMED, hits)])


def test_frames_without_a_link_do_not_reach_the_map(node):
    """Робота унесли, и он стоит: поза прежняя, но ни одной привязки."""
    node.localize()
    node.meet_couch(link=False)
    node.wait(60.0)
    node.look_away(2.0)
    assert node.items() == []


@pytest.mark.parametrize("update", [MapUpdate(), MapUpdate(base=HERE), MapUpdate(path_m=7.0)])
def test_partial_update_changes_nothing(node, update):
    node.localize()
    node.runner.on_update(update, node.now)
    node.frame()
    assert node.said[-1]["collecting"]


def test_course_in_the_update_is_in_degrees(node):
    """Три градуса — поправка, а не скачок."""
    node.localize()
    node.update(correction=(0.0, 0.0, 3.0))
    node.frame()
    assert node.said[-1]["collecting"]


def test_pose_set_from_outside_stops_collecting(node):
    node.localize()
    node.runner.on_pose_set(node.now)
    node.wait()
    assert "позу задали со стороны" in node.said[-1]["why"]


def test_candidate_is_not_told_but_waits_for_another_look(node, tmp_path):
    """Четыре кадра с одного места — ещё не Предмет; минутой позже тот же диван с другого места — уже он."""
    node.localize()
    for _ in range(4):
        node.frame(COUCH)
    node.look_away(60.0)
    assert node.items() == []
    assert list(tmp_path.iterdir()) == []
    node.frame(COUCH, camera=ASIDE)
    assert node.items() == [("couch", CONFIRMED, 5)]


def test_refined_place_is_told_once_a_minute(node):
    """Каждый кадр уточняет место, но ни теме, ни карте памяти столько раз в секунду этого не нужно."""
    node.localize()
    node.meet_couch()
    heard = len(node.said)
    for _ in range(290):
        node.frame(COUCH)
    assert len(node.said) == heard
    for _ in range(20):
        node.frame(COUCH)
    assert len(node.said) == heard + 1
    ((_, _, hits),) = node.items()
    assert hits > 200


def test_nothing_new_is_not_repeated(node):
    node.localize()
    node.meet_couch()
    heard = len(node.said)
    node.look_away(200.0)
    assert len(node.said) == heard


def test_other_map_has_its_own_items(node):
    node.localize()
    node.meet_couch()
    node.frame(COUCH)
    node.map = DACHA
    node.wait()
    assert (node.said[-1]["map"], node.items()) == ("dacha", [])
    assert "карта сменилась" in node.said[-1]["why"]
    node.map = HOME
    node.wait()
    assert (node.said[-1]["map"], node.items()) == ("home", [("couch", CONFIRMED, 6)])


def test_stop_writes_what_is_not_written_yet(node, tmp_path):
    node.localize()
    node.meet_couch()
    node.frame(COUCH)
    node.runner.stop()
    reborn = Node(tmp_path)
    reborn.wait()
    assert reborn.items() == [("couch", CONFIRMED, 6)]


def test_unreadable_map_changes_nothing(node):
    """rtabmap держит базу открытой, и чтение посреди записи иногда не удаётся: это не смена карты."""
    node.localize()
    node.meet_couch()
    said = len(node.said)
    trouble = sqlite3.DatabaseError("database disk image is malformed")
    for active in (trouble, trouble, HOME, trouble):
        node.map = active
        node.frame()
    assert len(node.said) == said
    assert node.told("warning") == ["какая карта активна, не узнать: database disk image is malformed"] * 2


def test_full_disk_is_told_and_tried_again(node, tmp_path, monkeypatch):
    def no_space(path, items, signs):
        raise OSError(28, "No space left on device")

    monkeypatch.setattr(store, "save", no_space)
    node.localize()
    node.meet_couch()
    assert node.told("error") == ["слой карты не записан: [Errno 28] No space left on device"]
    assert node.items() == [("couch", CONFIRMED, 5)]
    monkeypatch.undo()
    node.look_away(60.0)
    assert len(list(tmp_path.iterdir())) == 1


KNOWN = MapItem("11111111-a", "couch", CONFIRMED, x=2.0, y=0.0, extent_m=0.8, hits=9, first_seen=1.0, last_seen=2.0)


@pytest.mark.parametrize(
    "neighbour, seen, line",
    [
        (
            replace(KNOWN, item_id="22222222-b", first_seen=1.5, x=2.3),
            (COUCH,),
            "два предмета оказались одним: couch 11111111 в (2.00, 0.00), ширина 0.81 м; второй был 22222222",
        ),
        (
            replace(KNOWN, item_id="22222222-b", class_name="refrigerator", y=0.7),
            (),
            "похоже, неверна поза робота: не вижу на месте: couch, refrigerator",
        ),
    ],
    ids=["слились", "оба пропали"],
)
def test_journal_tells_what_happened(node, tmp_path, neighbour, seen, line):
    store.save(store.layer_path(tmp_path, HOME), [KNOWN, neighbour])
    node.localize()
    for _ in range(20):
        node.frame(*seen)
    assert line in node.told("info")


# --- приметы и клички (ADR-0169 §3) ---


def test_couch_gets_a_nickname_and_keeps_it(node, tmp_path):
    """Подтвердился — просим рассмотреть; ответили — кличка в теме, в журнале и в файле."""
    node.localize()
    node.meet_couch()
    couch = node.said[-1]["items"][0]["item_id"]
    assert (node.said[-1]["wanted"], node.nickname()) == ([couch], "")
    node.portray("Рыжик")
    assert (node.said[-1]["wanted"], node.nickname()) == ([], "Рыжик")
    assert node.said[-1]["items"][0]["portrait"]["features"] == ["рыжая обивка"]
    line = f"кличка: couch {couch[:8]} в (2.00, 0.00), ширина 0.87 м; «Рыжик»: рыжая обивка"
    assert node.told("info")[-1] == line
    reborn = Node(tmp_path)
    reborn.wait()
    assert (reborn.nickname(), reborn.said[-1]["wanted"]) == ("Рыжик", [])


def test_answer_waits_until_the_pose_is_proven(node):
    """Модель ответила раньше, чем робот привязался к карте: на снимке, может быть, другой диван."""
    node.localize()
    node.meet_couch()
    node.wait(1.0)
    node.portray(link=False)
    node.wait(300.0)
    assert node.nickname() == ""
    node.update()
    node.wait()
    assert node.nickname() == "Рыжик"


def test_portrait_from_a_doubted_pose_gives_no_nickname(node):
    """Снял, а через минуту выяснилось, что робот стоял не там; снимок не берём, спросим снова через час."""
    node.localize()
    node.meet_couch()
    node.runner.on_portrait("{}")
    stamp = node.now
    node.frame(COUCH, link=False)
    node.runner.on_pose_set(node.now)
    node.answer(stamp, photo=JPEG)
    assert node.nickname() == ""
    assert not node.runner.photo(node.said[-1]["items"][0]["item_id"]).ok
    assert node.told("info")[-2].endswith("; поза кадра не подтвердилась")
    assert node.told("warning") == ["ответ модели о предмете чужого формата"]
    for _ in range(2):
        node.update()
    node.now += 10.0
    node.frame()
    assert (node.said[-1]["collecting"], node.said[-1]["wanted"]) == (True, [])
    node.now += 3600.0
    node.frame()
    assert len(node.said[-1]["wanted"]) == 1


def test_portrait_of_an_unknown_frame_gives_no_nickname(node):
    """Кадр снят по другим часам или до перезапуска ноды: чья там поза, не узнать."""
    node.localize()
    node.meet_couch()
    node.answer(5.0)
    assert node.nickname() == ""
    assert "поза кадра не подтвердилась" in node.told("info")[-1]


def test_nickname_is_not_a_name_of_somebody(node):
    node.localize()
    node.meet_couch()
    node.runner.on_people(people_names_topic.payload([{"name": "Марина", "aliases": ["Рыжик"]}], 1.0))
    node.portray("Рыжик")
    assert node.nickname() == ""
    assert "занято, «Рыжик» — так зовут человека" in node.told("info")[-1]


def test_nothing_is_wanted_while_the_layer_stands(node):
    node.localize()
    node.meet_couch()
    node.runner.on_mode(MAPPING, node.now)
    node.wait()
    assert (node.said[-1]["collecting"], node.said[-1]["wanted"]) == (False, [])


def test_answer_about_another_map_is_dropped(node):
    node.localize()
    node.meet_couch()
    couch, stamp = node.said[-1]["items"][0]["item_id"], node.now
    node.frame(COUCH)
    node.map = DACHA
    node.wait()
    node.answer(stamp, item_id=couch)
    assert node.items() == []
    assert node.told("info")[-1] == f"ответ модели о {couch[:8]} не пригодился: предмет пропал или уже описан"


def test_answer_waits_while_the_furniture_is_missing(node, tmp_path):
    """Ни дивана, ни холодильника на местах нет: пока не ясно, где робот, ответ о диване ждёт."""
    fridge = replace(KNOWN, item_id="22222222-b", class_name="refrigerator", y=0.7)
    store.save(store.layer_path(tmp_path, HOME), [KNOWN, fridge])
    node.localize()
    for _ in range(20):
        node.frame()
    assert "похоже, неверна поза робота" in node.told("info")[-1]
    stamp = node.now
    node.frame()
    node.answer(stamp, item_id=KNOWN.item_id)
    assert [item["portrait"]["nickname"] for item in node.said[-1]["items"]] == ["", ""]
    for _ in range(10):
        node.frame(COUCH)
    assert [item["portrait"]["nickname"] for item in node.said[-1]["items"]] == ["Рыжик", ""]


# --- снимки (ADR-0169 §3) ---


def test_photo_is_kept_next_to_the_layer(node, tmp_path):
    """Модель узнала диван — снимок лёг рядом со слоем этой карты, и после перезапуска показываем его же."""
    node.localize()
    node.meet_couch()
    couch = node.said[-1]["items"][0]["item_id"]
    assert node.runner.photo(couch) == (False, "Снимка нет: вблизи я этот предмет ещё не рассмотрел", b"")
    node.portray(photo=JPEG)
    assert (tmp_path / "home.1797957123500" / f"{couch}.jpg").read_bytes() == JPEG
    reborn = Node(tmp_path)
    reborn.wait()
    assert reborn.runner.photo(couch) == (True, "", JPEG)
    reborn.map = DACHA
    reborn.wait()
    assert reborn.runner.photo(couch) == (False, "Такого предмета на карте уже нет", b"")


def test_each_item_shows_its_own_photo(node, tmp_path):
    layer_file = store.layer_path(tmp_path, HOME)
    both = [KNOWN, replace(KNOWN, item_id="22222222-b", x=5.0)]
    store.save(layer_file, both)
    album = photos.Album(layer_file, lambda *line: node.journal.append(line))
    for item in both:
        album.save(item.item_id, item.item_id.encode())
    node.wait()
    assert [node.runner.photo(item.item_id).jpeg for item in both] == [b"11111111-a", b"22222222-b"]


@pytest.mark.parametrize("own, left", [(b"", b"second"), (b"first", b"first")], ids=["снимок второго", "свой"])
def test_merged_items_keep_one_photo(node, tmp_path, own, left):
    """Кличку и приметы второго слившийся Предмет забирает, и больше о нём не спросят: снимок нужен тоже."""
    layer_file = store.layer_path(tmp_path, HOME)
    store.save(layer_file, [KNOWN, replace(KNOWN, item_id="22222222-b", first_seen=1.5, x=2.3)])
    album = photos.Album(layer_file, lambda *line: node.journal.append(line))
    album.save("22222222-b", b"second")
    if own:
        album.save(KNOWN.item_id, own)
    node.localize()
    for _ in range(20):
        node.frame(COUCH)
    assert len(node.items()) == 1
    assert node.runner.photo(KNOWN.item_id).jpeg == left
    assert [path.name for path in layer_file.with_suffix("").iterdir()] == ["11111111-a.jpg"]


def test_items_without_photos_merge_too(node, tmp_path):
    neighbour = replace(KNOWN, item_id="22222222-b", first_seen=1.5, x=2.3)
    store.save(store.layer_path(tmp_path, HOME), [KNOWN, neighbour])
    node.localize()
    for _ in range(20):
        node.frame(COUCH)
    assert (len(node.items()), node.told("error")) == (1, [])


def test_photo_the_disk_refused_is_told_and_the_nickname_stays(node, monkeypatch):
    def no_space(*_):
        raise OSError(28, "No space left on device")

    monkeypatch.setattr(photos, "write_atomically", no_space)
    node.localize()
    node.meet_couch()
    couch = node.said[-1]["items"][0]["item_id"]
    node.portray("Рыжик", photo=JPEG)
    assert node.told("error") == ["снимки предметов: [Errno 28] No space left on device"]
    assert node.nickname() == "Рыжик"
    assert node.runner.photo(couch).message == "Снимка нет: предмет я описал, но снимок не сохранился"


# --- кличка от человека ---


def test_human_renames_the_couch_in_front_of_the_robot(node, tmp_path):
    """«Зови этот диван Барсиком»: кличка сразу в теме, в журнале и в файле, а человеку сказано, что вышло."""
    node.localize()
    node.meet_couch()
    node.portray("Рыжик")
    couch = node.said[-1]["items"][0]["item_id"]
    told = node.rename("барсик", class_name="couch")
    assert told == (True, "Теперь диван — Барсик, раньше — Рыжик", couch, "couch", "Барсик")
    assert node.nickname() == "Барсик"
    line = f"кличка: couch {couch[:8]} в (2.00, 0.00), ширина 0.87 м; «Барсик» — так назвал человек, раньше «Рыжик»"
    assert node.told("info")[-1] == line
    reborn = Node(tmp_path)
    reborn.wait()
    assert reborn.nickname() == "Барсик"


def test_human_names_what_the_robot_has_just_noticed(node):
    """Кандидата в теме ещё нет, а человек уже говорит: «это Барсик». Приметы спросим у модели."""
    node.localize()
    node.frame(COUCH)
    assert node.items() == []
    assert node.rename("Барсик").message == "Теперь диван — Барсик"
    assert node.items() == [("couch", CONFIRMED, 1)]
    assert len(node.said[-1]["wanted"]) == 1


def test_couch_named_by_its_id_need_not_be_seen(node):
    """«Барсика зови Мурзиком» — с другого конца дома, и даже пока слой стоит."""
    node.localize()
    node.meet_couch()
    couch = node.said[-1]["items"][0]["item_id"]
    node.runner.on_mode(MAPPING, node.now)
    node.wait(600.0)
    for nickname in ("Барсик", "Мурзик"):
        assert node.rename(nickname, item_id=couch).ok
    assert node.rename("Плюш", item_id=couch).message == "Теперь диван — Плюш, раньше — Мурзик"
    assert node.nickname() == "Плюш"


@pytest.mark.parametrize("pause, ok", [(1.0, True), (3.5, False)])
def test_this_one_is_what_was_seen_a_moment_ago(node, pause, ok):
    """Детектор теряет предмет до 1,2 с подряд, но то, что робот видел до поворота, — уже не «этот»."""
    node.localize()
    node.meet_couch()
    node.frame(COUCH)
    node.look_away(pause)
    assert node.rename("Барсик").ok is ok


def test_this_one_is_what_was_seen_last(node):
    """Робот отвёл взгляд от дивана к холодильнику: кадров поровну, а перед ним теперь холодильник."""
    node.localize()
    node.look_away(4.0)
    node.frame(COUCH)
    node.frame(replace(COUCH, class_name="refrigerator"))
    assert node.rename("Барсик").class_name == "refrigerator"


@pytest.mark.parametrize(
    "spoil, message",
    [
        (
            lambda node: node.runner.on_mode(MAPPING, node.now),
            "Какой предмет передо мной, не скажу: идёт съёмка карты",
        ),
        (
            lambda node: node.look_away(4.0),
            "Не вижу перед собой ничего из того, что отмечаю на карте",
        ),
    ],
    ids=["идёт съёмка", "отвернулся"],
)
def test_this_one_is_not_guessed(node, spoil, message):
    node.localize()
    node.meet_couch()
    spoil(node)
    assert node.rename("Барсик") == (False, message, "", "", "")
    assert node.nickname() == ""


def test_this_one_is_not_named_while_the_furniture_is_missing(node, tmp_path):
    """Робот сомневается, где он: диван перед ним, может быть, не тот."""
    fridge = replace(KNOWN, item_id="22222222-b", class_name="refrigerator", y=0.7)
    store.save(store.layer_path(tmp_path, HOME), [KNOWN, fridge])
    node.localize()
    for _ in range(20):
        node.frame()
    told = node.rename("Барсик").message
    assert told == "Какой предмет передо мной, не скажу: мебель не на своих местах — похоже, ошибаюсь, где стою"


def test_refusal_says_what_is_wrong_with_the_nickname(node):
    node.localize()
    node.meet_couch()
    node.runner.on_people(people_names_topic.payload([{"name": "Марина", "aliases": []}], 1.0))
    said = len(node.said)
    messages = [node.rename(nickname).message for nickname in ("Диван", "Марина")]
    assert messages == [
        "Не переименовал: кличка «Диван» не подходит: так зовут саму вещь",
        "Не переименовал: кличка «Марина» занята: так зовут человека",
    ]
    assert len(node.said) == said


# --- стены (ADR-0169 §2.6) ---

WALL = [(-1.95 + 0.1 * step, 2.05, 100) for step in range(40)]


def searches(node) -> int:
    """Сколько раз искали стены."""
    return len([line for line in node.told("info") if line.startswith("стен на карте: ")])


def test_walls_are_told_as_soon_as_the_grid_comes(node, tmp_path):
    """Сетка приходит один раз — и считаем один раз. В файл слоя стены не идут: их даёт сама карта."""
    node.localize()
    assert node.said[-1]["walls"] == []
    node.runner.on_grid(free_grid(WALL))
    node.wait()
    assert node.said[-1]["walls"] == [{"x1": -2.0, "y1": 2.05, "x2": 2.0, "y2": 2.05}]
    assert node.told("info")[-1] == "стен на карте: 1, всего 4 м"
    node.look_away(200.0)
    assert searches(node) == 2
    assert list(tmp_path.iterdir()) == []


def test_walls_of_another_map_are_forgotten_at_once(node):
    """Карту сменили, а её сетка ещё в пути: стен прежней в теме уже нет."""
    node.localize()
    node.runner.on_grid(free_grid(WALL))
    node.wait()
    node.map = DACHA
    for _ in range(3):
        node.wait(1.0)
        assert (node.said[-1]["map"], node.said[-1]["walls"]) == ("dacha", [])
    node.runner.on_grid(free_grid(WALL[:20]))
    node.wait()
    assert [wall["x2"] for wall in node.said[-1]["walls"]] == [0.0]


def test_walls_wait_until_the_map_is_known(node):
    """Сетка новой карты пришла, а какая карта активна, пока не прочесть: стены дождутся и не пропадут."""
    node.localize()
    node.map = sqlite3.OperationalError("database is locked")
    node.runner.on_grid(free_grid(WALL))
    node.wait(1.0)
    node.map = DACHA
    node.wait(1.0)
    assert (node.said[-1]["map"], len(node.said[-1]["walls"])) == ("dacha", 1)


def test_walls_wait_until_the_map_is_drawn(node):
    """Пока карту снимают, сетка растёт с каждым узлом: стены — по готовой."""
    node.localize()
    node.runner.on_mode(MAPPING, node.now)
    for drawn in (20, 30, 40):
        node.runner.on_grid(free_grid(WALL[:drawn]))
        node.wait(1.0)
    assert (node.said[-1]["walls"], searches(node)) == ([], 1)
    node.runner.on_mode(LOCALIZATION, node.now)
    node.wait()
    assert ([wall["x2"] for wall in node.said[-1]["walls"]], searches(node)) == ([2.0], 2)
