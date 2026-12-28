"""Живой снимок с камеры в чат: «пришли фото». Тул называет камеру, кадр берёт сам бот - так же, как для /photo; сеть и ROS не
нужны, камера и бот подставные.
"""

from __future__ import annotations

import asyncio
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_telegram import camera_photo, person_photo
from rob_box_telegram.chat_sender import ChatSender

CATALOG = Path(__file__).resolve().parents[3] / "docker" / "sound" / "config" / "tool_catalog.json"
FRONT, CEILING = "/camera/front", "/camera/ceiling"


class Cameras:
    """Подписки ноды: ``frames`` - последний кадр темы; нет кадра - камера молчит."""

    def __init__(self, **frames):
        self.frames, self.asked = frames, []

    def request(self, topic, timeout_s):
        self.asked.append((topic, timeout_s))
        return self.frames.get(topic.rsplit("/", 1)[-1])


class Bot:
    def __init__(self):
        self.photos, self.messages = [], []

    async def send_photo(self, **kw):
        self.photos.append(kw)

    async def send_message(self, **kw):
        self.messages.append(kw["text"])


def node(**frames):
    aloud = []
    return SimpleNamespace(
        camera_topic=FRONT, camera_up_topic=CEILING, camera_wait_s=5.0, camera_subscriptions=Cameras(**frames), aloud=aloud,
        publish_tts=aloud.append,
    )


def sent(robot, camera="front", caption="📸 Фронтальная камера", bot=None, **how):
    bot = bot or Bot()
    payload = json.dumps({"id": camera, "caption": caption, "kind": kn.CAMERA_PHOTO_KIND, **how}, ensure_ascii=False)
    asyncio.run(camera_photo.deliver(ChatSender(bot, rich=False), 7, payload, robot))
    return bot


@pytest.mark.parametrize("camera, topic", [("front", FRONT), ("ceiling", CEILING)])
def test_the_photo_is_the_frame_of_the_camera_asked_for(camera, topic):
    robot = node(front=b"front", ceiling=b"ceiling")

    bot = sent(robot, camera, "подпись")

    assert bot.photos == [{"chat_id": 7, "photo": camera.encode(), "caption": "подпись"}] and bot.messages == []
    assert robot.camera_subscriptions.asked == [(topic, 5.0)] and robot.aloud == []


def test_a_silent_camera_is_told_about_in_words():
    bot = sent(node())

    assert bot.photos == [] and bot.messages == ["Снимка нет: камера не отдаёт кадр."]


class DeadBot(Bot):
    async def send_photo(self, **kw):
        raise RuntimeError("telegram refused")


@pytest.mark.parametrize(
    "frames, bot, said",
    [
        ({"front": b"front"}, Bot(), camera_photo.SENT_ALOUD),
        ({}, Bot(), "Снимка нет: камера не отдаёт кадр."),
        ({"front": b"front"}, DeadBot(), person_photo.failed_phrase()),
    ],
)
def test_who_asked_aloud_hears_whether_it_was_sent(frames, bot, said):
    robot = node(**frames)
    sent(robot, bot=bot, aloud=True)
    assert robot.aloud == [said]


def test_while_the_robot_counts_the_camera_wakes_up_and_nothing_is_sent():
    robot = node(front=b"front")
    bot = sent(robot, warm=True)
    assert robot.camera_subscriptions.asked == [(FRONT, 0.0)] and (bot.photos, bot.messages, robot.aloud) == ([], [], [])


@pytest.mark.parametrize("ref, chat", [("telegram:owner", 42), ("telegram:7", 7), ("voice", None)])
def test_a_photo_asked_for_aloud_goes_to_the_owner(monkeypatch, ref, chat):
    monkeypatch.setenv("HEALTH_ALERT_CHAT_ID", "42")
    assert camera_photo.chat_for(ref) == chat
    monkeypatch.delenv("HEALTH_ALERT_CHAT_ID")
    assert camera_photo.owner_chat() == 0


def test_an_unknown_camera_is_not_looked_for():
    robot = node(front=b"front")

    assert camera_photo.ros_fetch(robot)("затылок") == (b"", camera_photo.NO_FRAME)
    assert robot.camera_subscriptions.asked == []


def test_the_bot_knows_every_camera_of_the_tool():
    tools = json.loads(CATALOG.read_text(encoding="utf-8"))["tools"]
    [tool] = [row for row in tools if row["name"] == kn.CAMERA_PHOTO_TOOL]

    assert tool["parameters"]["properties"]["camera"]["enum"] == list(camera_photo.CAMERAS)


def grid(width=4, height=3, data=None):
    """Решётка RTAB-Map: свободно, занято и неизвестно."""
    cells = data if data is not None else [0, 100, -1, 50] * (width * height // 4)
    return SimpleNamespace(info=SimpleNamespace(width=width, height=height, resolution=0.05), data=cells)


def test_the_map_is_the_last_grid_drawn():
    """«Покажи карту»: камеры нет, картинку бот рисует из решётки, что держит для /photo_map."""
    robot = node()
    robot.latest_map_grid = grid()
    bot = sent(robot, camera_photo.MAP, "🗺 Карта")
    [photo] = bot.photos
    assert photo["photo"].startswith(b"\x89PNG") and photo["caption"] == "🗺 Карта" and bot.messages == []
    assert robot.camera_subscriptions.asked == [], "камеру не будят"


@pytest.mark.parametrize("map_grid, said", [
    (None, "Карты нет: я её ещё не построил."),
    (grid(data=[0, 1, 2]), "Карту не получилось нарисовать."),
])
def test_no_map_is_told_in_words(map_grid, said):
    robot = node()
    robot.latest_map_grid = map_grid
    bot = sent(robot, camera_photo.MAP, "🗺 Карта")
    assert bot.photos == [] and bot.messages == [said]


def test_the_map_asked_for_aloud_is_said_to_be_the_map():
    robot = node()
    robot.latest_map_grid = grid()
    sent(robot, camera_photo.MAP, "🗺 Карта", aloud=True)
    assert robot.aloud == [camera_photo.SENT_ALOUD_MAP]


def pixels(png):
    """PNG этой картинки - строки RGB: заголовок, сжатые строки без фильтров (``map_image._png``)."""
    import struct
    import zlib

    at, width, height, body = 8, 0, 0, b""
    while at < len(png):
        size, kind = struct.unpack(">I4s", png[at : at + 8])
        chunk = png[at + 8 : at + 8 + size]
        if kind == b"IHDR":
            width, height = struct.unpack(">II", chunk[:8])
        elif kind == b"IDAT":
            body += chunk
        at += 12 + size
    raw = zlib.decompress(body)
    rows = [raw[row * (width * 3 + 1) + 1 : (row + 1) * (width * 3 + 1)] for row in range(height)]
    return [[tuple(row[col * 3 : col * 3 + 3]) for col in range(width)] for row in rows]


def placed(width=40, height=30, turn=1.0):
    """Решётка 2 × 1,5 м с началом в нуле; ``turn`` - ``w`` поворота начала."""
    out = grid(width, height, [0] * (width * height))
    out.info.origin = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0), orientation=SimpleNamespace(w=turn))
    return out


@pytest.mark.parametrize("photo_id, pose", [
    ("map", None),
    ("map:1.20:-0.45:1.571", camera_photo.Pose(1.2, -0.45, 1.571)),
    ("map:1:2", None),
    ("map:a:b:c", None),
    ("front", None),
])
def test_where_the_robot_is_comes_in_the_id(photo_id, pose):
    assert camera_photo.pose_of(photo_id) == pose and camera_photo.is_map(photo_id) == photo_id.startswith("map")


def test_the_robot_is_a_red_dot_where_it_stands():
    """«Где ты на карте?»: робот в метре справа и полуметре вверх от начала карты - красная точка там же на картинке."""
    robot = node()
    robot.latest_map_grid = placed()
    bot = sent(robot, "map:1.00:0.50:0.000", "🗺 Карта")
    [photo] = bot.photos
    assert photo["caption"] == "🗺 Карта" + camera_photo.MARKED
    picture = pixels(photo["photo"])
    scale = len(picture[0]) // 40
    row, col = int((30 - 1 - 10 + 0.5) * scale), int((20 + 0.5) * scale)
    assert picture[row][col] == (220, 40, 40) and picture[0][0] == (235, 235, 235)


@pytest.mark.parametrize("photo_id, turn", [("map:5.00:0.50:0.000", 1.0), ("map:1.00:0.50:0.000", 0.7), ("map", 1.0)])
def test_no_dot_where_it_would_be_a_lie(photo_id, turn):
    """Робот вне карты, карта повёрнута или позы нет - карта без отметки, и подпись об отметке молчит."""
    robot = node()
    robot.latest_map_grid = placed(turn=turn)
    [photo] = sent(robot, photo_id, "🗺 Карта").photos
    colours = {pixel for row in pixels(photo["photo"]) for pixel in row}
    assert photo["caption"] == "🗺 Карта" and (220, 40, 40) not in colours


WAYPOINTS = json.dumps({"map": "дом", "frame_id": "map", "waypoints": [
    {"name": "кухня", "x": 0.5, "y": 0.5, "yaw": 0.0},
    {"name": "холл", "x": 1.5, "y": 1.0, "yaw": 1.0},
    {"name": "балкон", "x": 9.0, "y": 9.0, "yaw": 0.0},
]}, ensure_ascii=False)


def test_the_points_of_the_route_are_numbered_and_named_in_the_caption():
    """Шифу 13.12: «выводить на карте эти точки, чтобы можно было говорить, куда ехать».

    Точка вне карты не рисуется и не называется."""
    robot = node()
    robot.latest_map_grid, robot.latest_waypoints = placed(), WAYPOINTS
    [photo] = sent(robot, "map:1.00:0.50:0.000", "🗺 Карта").photos
    assert photo["caption"] == "🗺 Карта" + camera_photo.MARKED + ". Точки: 1 — кухня, 2 — холл"
    picture = pixels(photo["photo"])
    scale = len(picture[0]) // 40
    kitchen = picture[int((30 - 1 - 10 + 0.5) * scale)][int((10 + 0.5) * scale)]
    assert kitchen == (30, 90, 200)


NO_MAP_POINTS = json.dumps({"map": "", "waypoints": [{"name": "кухня", "x": 0.5, "y": 0.5}]})


@pytest.mark.parametrize("text", [None, "", "не json", NO_MAP_POINTS])
def test_without_an_active_map_there_are_no_points(text):
    assert camera_photo.points_of(text) == ()


def test_a_small_map_comes_big_enough_to_read_on_a_phone():
    """Карта мастерской 28.12.2026 - 76×88 клеток: картинка была 304×352, в Телеграме на телефоне мелкая. Теперь длинная
    сторона - не меньше 800 пикселей, клетка - квадрат в целое число пикселей; огромная карта - не больше 1200."""
    from rob_box_telegram import map_image

    workshop = pixels(map_image.occupancy_png(grid(76, 88, [0] * (76 * 88))))
    assert (len(workshop[0]), len(workshop)) == (760, 880)
    huge = pixels(map_image.occupancy_png(grid(1300, 10, [0] * 13000)))
    assert len(huge[0]) <= map_image.MAX_SIDE


def test_points_grow_with_the_picture():
    """На картинке в 800 пикселей кружок точки и цифры вдвое крупнее, чем на 400: иначе их не разглядеть."""
    robot = node()
    robot.latest_map_grid, robot.latest_waypoints = placed(), WAYPOINTS
    [photo] = sent(robot, "map", "🗺 Карта").photos
    picture = pixels(photo["photo"])
    scale = len(picture[0]) // 40
    row, col = int((30 - 1 - 10 + 0.5) * scale), int((10 + 0.5) * scale)
    assert len(picture[0]) == 800 and picture[row][col + 6] == (30, 90, 200)
