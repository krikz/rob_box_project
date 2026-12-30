"""Журнал платы датчиков: что она рассказала о себе - словами в журнал узла, первый раз и при переменах."""

from typing import Any, Optional, Tuple

from rob_box_perception.sensor_hub import messages as hub
from rob_box_perception.sensor_hub.session import HubSession

#: Что делать с ошибкой платы, когда по одному имени этого не понять.
DEVICE_ERROR_HINTS = {
    'adc_reference': (
        'the ADC has no reference voltage, voltages and chip temperature are not measured: '
        'solder the VREF jumper on the YD-RP2040 module'
    ),
    'power_off': 'asked to cut the power, but the 12 V of the power board is still here',
    'gas_sensor': 'the gas sensor at the battery answered and went silent: fire is not watched for',
}
#: То же про отказ на команду: ключ - команда и причина отказа.
REJECTION_HINTS = {
    (hub.Cmd.SET_TOF, hub.AckStatus.UNAVAILABLE): (
        'the I2C multiplexer of the floor rangefinders does not answer; asking again. '
        'Board v1.0 and firmware before 3.3 have no rangefinders: see TOF_SENSORS'
    ),
    (hub.Cmd.POWER_OFF, hub.AckStatus.UNAVAILABLE): 'it does not see the power board, the power stays on',
    (hub.Cmd.POWER_OFF, hub.AckStatus.UNKNOWN_COMMAND): 'firmware before 3.4 cannot cut the power',
}
LOG_LEVEL_WARNING = 2


class HubJournal:
    """Помнит, о чём уже сказано: плата повторяет своё раз в секунду, журнал - нет."""

    def __init__(self, logger: Any) -> None:
        """Начать с чистого листа: о плате ещё ничего не сказано."""
        self._logger = logger
        self._identity: Optional[tuple] = None
        self._estop: Optional[bool] = None
        self.errors: Tuple[str, ...] = ()
        self.simulation: Optional[bool] = None

    def info(self, info: hub.Info) -> None:
        """Кто на связи. Плата повторяет Info раз в 10 с: в журнал идут первый ответ и перемены (#5611)."""
        identity = (info.version_text, info.protocol, info.board, info.reset_reason, info.uid)
        if identity == self._identity:
            return
        self._identity = identity
        self._logger.info(
            f'sensor hub: firmware {info.version_text}, protocol {info.protocol}, '
            f'board {info.board}, reset reason {info.reset_reason}, uid {info.uid}'
        )
        if info.protocol != hub.PROTOCOL_VERSION:
            self._logger.error(
                f'sensor hub speaks protocol {info.protocol}, this bridge understands '
                f'{hub.PROTOCOL_VERSION}: data is not published'
            )

    def status(self, status: hub.Status) -> None:
        """Состояние платы: ошибки, имитация, аварийный грибок."""
        errors = tuple(hub.error_names(status.errors))
        if errors != self.errors:
            self.errors = errors
            self._report_errors()
        if status.simulation != self.simulation:
            self.simulation = status.simulation
            self._report_simulation()
        if status.estop != self._estop:
            self._estop = status.estop
            self._report_estop()

    def notes(self, session: HubSession) -> None:
        """Передать то, что плата сказала словами, и её отказы на команды."""
        for log in session.pending_logs:
            # Две строки, а не одна: rclpy помнит важность по месту вызова и на другой бросает ValueError.
            if log.level >= LOG_LEVEL_WARNING:
                self._logger.warning(f'sensor hub: {log.text}')
            else:
                self._logger.info(f'sensor hub: {log.text}')
        for text in session.pending_texts:
            self._logger.info(f'sensor hub says: {text}')
        for ack in session.rejected:
            hint = REJECTION_HINTS.get((ack.command, ack.status))
            self._logger.warning(
                f'sensor hub rejected command 0x{ack.command:02X} (status {ack.status})'
                + (f': {hint}' if hint else '')
            )
        session.pending_logs.clear()
        session.pending_texts.clear()
        session.rejected.clear()

    # ------------------------------------------------------------------ внутреннее

    def _report_errors(self) -> None:
        if not self.errors:
            self._logger.info('sensor hub errors cleared')
            return
        hints = ''.join(f' ({DEVICE_ERROR_HINTS[name]})' for name in self.errors if name in DEVICE_ERROR_HINTS)
        self._logger.warning(f'sensor hub errors: {", ".join(self.errors)}{hints}')

    def _report_simulation(self) -> None:
        if self.simulation:
            self._logger.warning('sensor hub is in SIMULATION mode: /sensors/data carries synthetic values')
        else:
            self._logger.info('sensor hub reports real sensors')

    def _report_estop(self) -> None:
        if self._estop:
            self._logger.warning('emergency stop button is pressed: the motors have no power')
        elif self._estop is not None:
            self._logger.info('emergency stop button is released')
