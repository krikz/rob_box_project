"""Штамп кадра потолочной камеры: правка usb_cam 0.8.1 в сборке образа (#6751).

Выпуск 0.8.1 метит кадры временем раньше настоящего на дробную часть секунды, которая была на часах при
старте узла. Робот, 21.12.2026: кадры на 0,65 с раньше колёсной одометрии; тот же расчёт, собранный из
выпуска, даёт до −0,96 с, с правкой — −2 мкс.

Образ собирает usb_cam из архива выпуска и правит исходники блоком Python внутри Dockerfile. Здесь этот блок
исполняется на настоящих строках выпуска 0.8.1: правка должна лечь ровно туда, куда задумана, а на чужой или
уже исправленный исходник — остановить сборку. Docker, ROS и компилятор не нужны.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
DOCKERFILE = REPO_ROOT / "docker" / "vision" / "ceiling-camera" / "Dockerfile"

# include/usb_cam/utils.hpp выпуска 0.8.1 (ros-lyrical-usb-cam_0.8.1.orig.tar.gz), функция целиком.
UTILS_0_8_1 = """inline time_t get_epoch_time_shift_us()
{
  struct timeval epoch_time;
  struct timespec monotonic_time;

  gettimeofday(&epoch_time, NULL);
  clock_gettime(CLOCK_MONOTONIC, &monotonic_time);

  const int64_t uptime_us =
    monotonic_time.tv_sec * 1000000 + static_cast<int64_t>(
    std::round(monotonic_time.tv_nsec / 1000.0));
  const int64_t epoch_us =
    epoch_time.tv_sec * 1000000 + epoch_time.tv_usec / 1000.0;

  return static_cast<time_t>(epoch_us - uptime_us);
}
"""

# src/usb_cam.cpp выпуска 0.8.1: конструктор и два места, где кадру ставится штамп (mmap и userptr).
USB_CAM_CPP_0_8_1 = """  m_epoch_time_shift_us(usb_cam::utils::get_epoch_time_shift_us()), m_supported_formats()
    case io_method_t::IO_METHOD_MMAP:
      m_image.stamp = usb_cam::utils::calc_img_timestamp(buf.timestamp, m_epoch_time_shift_us);
    case io_method_t::IO_METHOD_USERPTR:
      m_image.stamp = usb_cam::utils::calc_img_timestamp(buf.timestamp, m_epoch_time_shift_us);
"""

# Исходник, в котором строка уже исправлена (так выглядит main upstream), и исходник с одним местом штампа.
ALREADY_FIXED_UTILS = UTILS_0_8_1.replace("epoch_time.tv_usec / 1000.0;", "epoch_time.tv_usec;")
ONE_STAMP_PLACE_CPP = "\n".join(USB_CAM_CPP_0_8_1.splitlines()[:3]) + "\n"


def _stamp_block() -> str:
    blocks = re.findall(r"python3 - << 'PY'\n(.*?)\nPY\n", DOCKERFILE.read_text(encoding="utf-8"), flags=re.S)
    marked = [block for block in blocks if block.startswith("# usb-cam-stamp")]
    assert len(marked) == 1, "в Dockerfile должен быть ровно один блок с меткой usb-cam-stamp"
    return marked[0]


def _apply(root: Path) -> None:
    source = _stamp_block()
    assert 'root = Path("/ws/src/usb_cam")' in source
    exec(compile(source.replace('Path("/ws/src/usb_cam")', f"Path({str(root)!r})"), "usb-cam-stamp", "exec"), {})


def _tree(root: Path, utils: str = UTILS_0_8_1, cpp: str = USB_CAM_CPP_0_8_1) -> tuple[Path, Path]:
    utils_path = root / "include" / "usb_cam" / "utils.hpp"
    cpp_path = root / "src" / "usb_cam.cpp"
    utils_path.parent.mkdir(parents=True)
    cpp_path.parent.mkdir(parents=True)
    utils_path.write_text(utils)
    cpp_path.write_text(cpp)
    return utils_path, cpp_path


def test_microseconds_are_no_longer_divided_by_a_thousand(tmp_path):
    utils_path, _ = _tree(tmp_path)
    _apply(tmp_path)
    patched = utils_path.read_text()
    assert "epoch_time.tv_sec * 1000000 + epoch_time.tv_usec;" in patched
    assert "tv_usec / 1000.0" not in patched
    # Монотонные часы приходят в наносекундах: их деление на 1000 верное и остаётся.
    assert "monotonic_time.tv_nsec / 1000.0" in patched


def test_shift_is_taken_again_for_every_frame_in_both_read_paths(tmp_path):
    _, cpp_path = _tree(tmp_path)
    _apply(tmp_path)
    patched = cpp_path.read_text()
    assert "calc_img_timestamp(buf.timestamp, m_epoch_time_shift_us)" not in patched
    per_frame = r"calc_img_timestamp\(\s*buf\.timestamp, usb_cam::utils::get_epoch_time_shift_us\(\)\);"
    fresh = re.findall(per_frame, patched)
    assert len(fresh) == 2
    # Поле класса остаётся инициализированным: его отдаёт публичный геттер UsbCam, сборка идёт с -Werror.
    assert "m_epoch_time_shift_us(usb_cam::utils::get_epoch_time_shift_us())" in patched


def test_block_runs_before_the_build_of_usb_cam():
    text = DOCKERFILE.read_text(encoding="utf-8")
    assert text.index("# usb-cam-stamp") < text.index("colcon build --merge-install --packages-select usb_cam")


@pytest.mark.parametrize(
    ("utils", "cpp", "label"),
    [
        (ALREADY_FIXED_UTILS, USB_CAM_CPP_0_8_1, "epoch_us"),
        (UTILS_0_8_1, ONE_STAMP_PLACE_CPP, "calc_img_timestamp"),
    ],
    ids=["исходник уже исправлен", "место штампа одно, а не два"],
)
def test_foreign_source_stops_the_build(tmp_path, utils, cpp, label):
    _tree(tmp_path, utils, cpp)
    with pytest.raises(SystemExit) as stop:
        _apply(tmp_path)
    assert label in str(stop.value)
