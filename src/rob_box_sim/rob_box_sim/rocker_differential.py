"""Балка-дифференциал подвески в Gazebo: сумма углов двух коромысел держится у нуля.

Колёса каждого борта сидят на своём коромысле, коромысла связаны поперечной балкой: одно идёт вверх, другое вниз, корпус
стоит посередине. Это замкнутая цепь, а URDF - дерево, поэтому балки как звена в нём нет: для robot_state_publisher
связь записана как ``mimic`` с множителем -1 у правого коромысла.

Gazebo такую связь сам не держит: у движка DART её нет («does not support mimic constraints»), а у Bullet, где она есть,
нет податливости колёс вбок (WheelSlip), без которой разворот сима не похож на робота (#6629). Поэтому здесь связь -
жёсткая пружина с демпфером на сумме углов, и оба шарнира получают одинаковый момент, как от настоящей балки.

Плагин подключает rob_box.xacro при ``SIM_ROCKER=true`` через gz-sim-python-system-loader-system.
"""

from __future__ import annotations

#: Жёсткость и демпфер связи. Инерция суммы углов - около 0,044 кг·м² (коромысло с двумя колёсами 0,12, корпус 0,64):
#: собственная частота 340 рад/с, при шаге мира 1 мс запас устойчивости шестикратный, затухание 0,7 от критического.
#: Под моментом 4 Н·м от смещённого центра масс корпус отходит от середины на 0,01°.
STIFFNESS = 5000.0
DAMPING = 20.0
#: Больше балка в симе не даёт: защита от рывка, когда мир ставит робота на пол.
MAX_TORQUE = 400.0


def differential_torque(
    left_angle: float,
    right_angle: float,
    left_rate: float,
    right_rate: float,
    stiffness: float = STIFFNESS,
    damping: float = DAMPING,
    limit: float = MAX_TORQUE,
) -> float:
    """Момент балки на каждый из двух шарниров, Н·м: тянет сумму углов к нулю."""
    torque = -(stiffness * (left_angle + right_angle) + damping * (left_rate + right_rate))
    return max(-limit, min(limit, torque))


class RockerDifferential:
    """Система Gazebo: каждый шаг физики считает момент балки и отдаёт его обоим шарнирам."""

    def __init__(self):
        self._names = ("left_rocker_joint", "right_rocker_joint")
        self._joints = None
        self._model = None

    def configure(self, entity, sdf, ecm, event_manager):
        from gz.sim import Model

        self._model = Model(entity)
        if sdf is not None and sdf.has_element("left_joint"):
            self._names = (sdf.get_string("left_joint"), sdf.get_string("right_joint"))

    def _find(self, ecm):
        from gz.sim import Joint

        joints = [Joint(self._model.joint_by_name(ecm, name)) for name in self._names]
        if not all(joint.valid(ecm) for joint in joints):
            # Без связи корпус молча ложится на упор коромысел: проезд выглядит как настоящий, а числа неверны.
            raise RuntimeError(f"балка-дифференциал: в модели нет суставов {self._names}")
        for joint in joints:
            joint.enable_position_check(ecm, True)
            joint.enable_velocity_check(ecm, True)
        return joints

    def pre_update(self, info, ecm):
        if self._joints is None:
            self._joints = self._find(ecm)
        if info.paused:
            return
        angles = [joint.position(ecm) for joint in self._joints]
        rates = [joint.velocity(ecm) for joint in self._joints]
        if not all(angles) or not all(rates):
            return  # первый шаг: Gazebo ещё не посчитал положение шарниров
        torque = differential_torque(angles[0][0], angles[1][0], rates[0][0], rates[1][0])
        for joint in self._joints:
            joint.set_force(ecm, [torque])


def get_system():
    """Точка входа gz-sim-python-system-loader-system."""
    return RockerDifferential()
