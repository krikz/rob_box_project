"""Мост консоли не падает на скане лидара (#6302, проба линка 19.12.2026).

Скан ``sensor_msgs/LaserScan`` с пустым ``intensities`` дал ``ValueError`` в обработчике подписки ``/scan``: узел
консоли вышел, контейнер ушёл в перезапуск — и уходил бы снова на каждом таком скане, 10 раз в секунду. Оператор при
этом без мостика целиком, хотя лидар на нём — один слой из многих.

Здесь проверяется проводка моста: скан идёт через ``LidarScanRelay`` и выходит кадром ``lidar_2d``. Дроссель строки
журнала — в ``streams/test_lidar_payload.py``.

Файл идёт и без ROS: модули подменяет фикстура ``quest_node_mod`` (``test/unit/conftest.py``).
"""

import logging
import struct
from types import SimpleNamespace

from rob_box_quest.streams import lidar as lidar_stream


class _Publisher:
    def publish(self, _message) -> None:
        pass


class _Node:
    def get_logger(self):
        return logging.getLogger("test_quest_bridge_lidar_scan")


def _scan(ranges, intensities):
    return SimpleNamespace(
        angle_min=-1.0,
        angle_max=1.0,
        angle_increment=0.5,
        range_min=0.1,
        range_max=10.0,
        time_increment=0.0,
        scan_time=0.1,
        ranges=ranges,
        intensities=intensities,
    )


def _bridge(quest_node_mod, monkeypatch):
    bridge = quest_node_mod.QuestBridge(node=_Node(), cmd_vel_quest_pub=_Publisher(), cmd_vel_emergency_pub=_Publisher())
    frames: list[tuple[str, bytes]] = []
    monkeypatch.setattr(bridge, "publish_frame", lambda name, payload: frames.append((name, payload)))
    return bridge, frames


def test_scan_without_intensities_reaches_the_headset(quest_node_mod, monkeypatch):
    bridge, frames = _bridge(quest_node_mod, monkeypatch)

    bridge.on_lidar_scan(_scan([1.0, 2.0, 3.0], []))

    assert [name for name, _ in frames] == ["lidar_2d"]
    payload = frames[0][1]
    assert struct.unpack_from("<f", payload, 7 * 4) == (3.0,), "число лучей в заголовке"
    assert struct.unpack_from("<3f", payload, 8 * 4 + 3 * 4) == (0.0, 0.0, 0.0), "яркость дополнена нулями"


def test_broken_scan_is_skipped_and_the_node_keeps_working(quest_node_mod, monkeypatch, caplog):
    bridge, frames = _bridge(quest_node_mod, monkeypatch)

    with caplog.at_level(logging.WARNING, logger=lidar_stream.__name__):
        for _ in range(25):  # 2,5 с битых сканов при 10 Гц: ни один не должен выйти исключением из обработчика
            bridge.on_lidar_scan(_scan([1.0, 2.0, 3.0], [0.5]))
    assert frames == [], "битый скан на шлем не идёт"
    skipped = [record.getMessage() for record in caplog.records if "скан пропущен" in record.getMessage()]
    assert len(skipped) == 1, "одна строка журнала, а не строка на скан"
    assert "ranges (3) and intensities (1)" in skipped[0]

    bridge.on_lidar_scan(_scan([1.0, 2.0], [0.5, 0.6]))
    assert [name for name, _ in frames] == ["lidar_2d"], "следующий целый скан идёт как обычно"
