"""Узел rtabmap берёт одометрию из топика ``/odom``, а не из TF (#5769).

С ``odom_frame_id:=icp_odom`` кадр одометрии узлу известен уже в конструкторе (``CoreWrapper``, rtabmap_ros
0.23.13), и поток TF с первой секунды шлёт ``map -> icp_odom`` как есть — единичную, — пока узел не обработал первый
кадр. После каждого старта узла 0,2–0,5 с всё, что читает ``map -> base_footprint`` (Nav2, мостик, проверка
локализации тула поездки, сторож позы), видит робота «в начале карты»: на стенде 14.12.2026 — в 11–17 м от
настоящего места, 7 перезапусков из 7.

Без ``odom_frame_id`` кадр одометрии узел узнаёт из первого сообщения ``/odom`` (его издаёт icp_odometry, кадр
``icp_odom``), и первая ``map -> icp_odom`` уходит уже с поправкой из базы. Стенд HIL 15.12.2026, перезапуск узла
стоя: с ``odom_frame_id`` — 9 единичных сообщений ``/tf`` за 0,33 с, без него — 0, и первое же сообщение — прежняя
поправка (в 4 мм и 0,02°).
"""

from __future__ import annotations

from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
COMPOSE = REPO / "docker" / "main" / "docker-compose.yaml"


def _rtabmap_args() -> list[str]:
    compose = yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))
    return [str(arg) for arg in compose["services"]["rtabmap"]["command"]]


def test_rtabmap_takes_odometry_from_the_topic():
    args = _rtabmap_args()
    returned = [arg for arg in args if arg.startswith("odom_frame_id")]
    assert not returned, f"{returned}: с ним после каждого старта узла снова единичная map -> icp_odom (#5769)"
    assert "odom_topic:=/odom" in args


def test_odometry_frame_stays_icp_odom():
    """Кадр сообщений ``/odom`` — ``vo_frame_id`` icp_odometry: цепочка TF ``map -> icp_odom -> …`` прежняя."""
    args = _rtabmap_args()
    assert "icp_odometry:=true" in args
    assert "vo_frame_id:=icp_odom" in args
    assert "odom_guess_frame_id:=odom" in args
    assert "frame_id:=base_footprint" in args
