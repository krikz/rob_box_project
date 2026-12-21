"""#6403 - таблица параметров ReSpeaker совпадает с Seeed, запись в плату выключена и в USB ничего не шлёт.

19.12.2026 20:21Z чтение ``ECHOONOFF`` по адресу (18, 6) из нашей таблицы повесило XVF-3000 на роботе на 16,5 минут.
``write_parameter`` при этом не записал ни разу за всё время: ``TypeError`` до передачи на каждом старте ``audio_node``.
"""

from __future__ import annotations

import array
import importlib.util
import struct
import sys
from pathlib import Path
from unittest.mock import MagicMock

import pytest

_MODULE = Path(__file__).resolve().parents[3] / "rob_box_voice" / "utils" / "respeaker_interface.py"


def _load():
    """Модуль файлом, без пакета ``utils`` (его ``__init__`` тянет pyaudio). Нет pyusb - заглушка: в USB тест не ходит."""
    saved = {name: sys.modules.get(name) for name in ("usb", "usb.core", "usb.util")}
    try:
        import usb.core  # noqa: F401
        import usb.util  # noqa: F401
    except ImportError:
        usb = MagicMock(name="usb")
        sys.modules.update({"usb": usb, "usb.core": usb.core, "usb.util": usb.util})
    try:
        spec = importlib.util.spec_from_file_location("respeaker_interface_6403", _MODULE)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        for name, value in saved.items():
            if value is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = value


ReSpeakerInterface = _load().ReSpeakerInterface

#: Адреса из ``respeaker/usb_4_mic_array/tuning.py`` (PARAMETERS): ровно те строки, что есть в нашей таблице.
SEEED = {
    "DOAANGLE": (21, 0),
    "VOICEACTIVITY": (19, 32),
    "SPEECHDETECTED": (19, 22),
    "AGCONOFF": (19, 0),
    "AECFREEZEONOFF": (18, 7),
    "ECHOONOFF": (19, 14),
    "NLATTENONOFF": (19, 18),
    "HPFONOFF": (18, 27),
}


def _connected():
    iface = ReSpeakerInterface()
    iface.dev = MagicMock()
    iface._connected = True
    return iface


def test_table_addresses_are_seeds():
    table = {name: (pid, offset) for name, (pid, offset, _type) in ReSpeakerInterface.PARAMETERS.items()}
    assert table == SEEED


def test_echo_read_goes_to_the_seeed_address():
    iface = _connected()
    iface.dev.ctrl_transfer.return_value = array.array("B", struct.pack("ii", 1, 0))  # как ответ pyusb
    assert iface.read_parameter("ECHOONOFF") == 1
    args = iface.dev.ctrl_transfer.call_args.args
    assert args[2] == 0x80 | 14 | 0x40 and args[3] == 19, "чтение - по (19, 14), а не по (18, 6), что вешало плату"


@pytest.mark.parametrize("call", [
    lambda iface: iface.write_parameter("HPFONOFF", 1),
    lambda iface: iface.configure_dsp(hpf_on=1),
    lambda iface: iface.configure_aec(),
    lambda iface: iface.configure_audio_processing(),
    lambda iface: iface.set_vad_threshold(3.5),
])
def test_writes_are_off_and_send_nothing(call):
    iface = _connected()
    assert ReSpeakerInterface.WRITES_ENABLED is False
    assert call(iface) is False
    iface.dev.ctrl_transfer.assert_not_called()
