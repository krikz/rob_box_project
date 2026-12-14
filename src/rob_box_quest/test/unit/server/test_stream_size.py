"""Размер кадра видеопотока: разбор ``max_width``, заголовок JPEG, уменьшение (issue #5788)."""

import math

import pytest

from rob_box_quest.server.stream_size import (
    MAX_MAX_WIDTH,
    MIN_MAX_WIDTH,
    JpegResizer,
    ResizeJournal,
    ResizeOutcome,
    StreamSizeLimits,
    StreamSizer,
    _reduced_decode_factor,
    fitted_size,
    is_image_stream,
    jpeg_size,
    parse_max_width,
)


def _jpeg_header(width: int, height: int, sof_marker: int = 0xC0) -> bytes:
    """Наименьший заголовок JPEG с сегментом APP0 перед SOF — без данных кадра."""
    app0 = b"\xff\xe0" + (16).to_bytes(2, "big") + b"JFIF\x00" + bytes(9)
    sof_body = bytes([8]) + height.to_bytes(2, "big") + width.to_bytes(2, "big") + bytes([3]) + bytes(9)
    sof = bytes([0xFF, sof_marker]) + (2 + len(sof_body)).to_bytes(2, "big") + sof_body
    return b"\xff\xd8" + app0 + sof


# ── parse_max_width ──────────────────────────────────────────────────────


@pytest.mark.parametrize("raw, expected", [(800, 800), (800.9, 800), (MIN_MAX_WIDTH, MIN_MAX_WIDTH), (MAX_MAX_WIDTH, MAX_MAX_WIDTH)])
def test_parse_max_width_accepts_numbers_in_range(raw, expected):
    assert parse_max_width(raw) == expected


@pytest.mark.parametrize(
    "raw",
    [None, True, False, "800", [800], {"w": 800}, math.nan, math.inf, -math.inf, 0, -640, MIN_MAX_WIDTH - 1, MAX_MAX_WIDTH + 1],
)
def test_parse_max_width_treats_garbage_as_absent(raw):
    assert parse_max_width(raw) is None


def test_only_camera_streams_have_a_width():
    assert is_image_stream("camera_rear")
    assert is_image_stream("camera_ceiling")
    assert is_image_stream("camera_oak_depth")
    assert not is_image_stream("lidar_2d")
    assert not is_image_stream("map_2d")


# ── jpeg_size ────────────────────────────────────────────────────────────


def test_jpeg_size_reads_baseline_and_progressive_headers():
    assert jpeg_size(_jpeg_header(1280, 720)) == (1280, 720)
    assert jpeg_size(_jpeg_header(960, 540, sof_marker=0xC2)) == (960, 540)


def test_jpeg_size_skips_fill_bytes_before_a_marker():
    header = _jpeg_header(640, 360)
    padded = header[:2] + b"\xff\xff" + header[2:]
    assert jpeg_size(padded) == (640, 360)


@pytest.mark.parametrize(
    "data",
    [
        b"",
        b"\xff\xd8",
        b"\x89PNG\r\n\x1a\n" + bytes(32),
        b"not a jpeg at all",
        # Заголовок оборван посреди SOF.
        _jpeg_header(1280, 720)[:-12],
        # Сразу SOS: размеров до сжатых данных нет.
        b"\xff\xd8\xff\xda\x00\x08" + bytes(6),
        # Длина сегмента меньше двух — заголовок битый.
        b"\xff\xd8\xff\xe0\x00\x01" + bytes(8),
        # Нулевая ширина.
        _jpeg_header(0, 720),
    ],
)
def test_jpeg_size_rejects_what_is_not_a_readable_jpeg(data):
    assert jpeg_size(data) is None


# ── fitted_size ──────────────────────────────────────────────────────────


@pytest.mark.parametrize(
    "source, max_width, expected",
    [
        ((1280, 720), 800, (800, 450)),
        ((1280, 720), 960, (960, 540)),
        ((1280, 720), 640, (640, 360)),
        ((1280, 720), 801, (800, 450)),
        ((960, 540), 640, (640, 360)),
        ((640, 480), 320, (320, 240)),
    ],
)
def test_fitted_size_keeps_aspect_and_even_numbers(source, max_width, expected):
    assert fitted_size(source[0], source[1], max_width) == expected


@pytest.mark.parametrize("source, max_width", [((1280, 720), 1280), ((1280, 720), 1920), ((640, 360), 800), ((0, 720), 320)])
def test_fitted_size_never_enlarges(source, max_width):
    assert fitted_size(source[0], source[1], max_width) is None


# ── декод в уменьшенном размере ──────────────────────────────────────────


@pytest.mark.parametrize(
    "source_width, target_width, expected",
    [
        # Ровно половина, четверть, восьмая — декодер отдаёт их сам, втрое дешевле полного декода.
        (1280, 640, 2),
        (1280, 320, 4),
        (1280, 160, 8),
        # Между шагами — ближайший шаг, после которого кадр ещё не уже нужного.
        (1280, 480, 2),
        (1280, 200, 4),
        # Больше половины — только полный декод.
        (1280, 641, 1),
        (1280, 800, 1),
        (1280, 960, 1),
        # Нечётная ширина: декодер округляет вверх.
        (1281, 641, 2),
    ],
)
def test_decoder_shrinks_as_far_as_it_can_without_going_below_the_target(source_width, target_width, expected):
    assert _reduced_decode_factor(source_width, target_width) == expected


# ── StreamSizeLimits ─────────────────────────────────────────────────────


def test_limits_are_kept_per_topic_and_removed_on_unsubscribe():
    limits = StreamSizeLimits()
    assert limits.limit("camera_rear") is None
    limits.set_limit("camera_rear", 800)
    limits.set_limit("camera_ceiling", 480)
    assert limits.limit("camera_rear") == 800
    assert limits.limit("camera_ceiling") == 480
    limits.set_limit("camera_rear", None)
    assert limits.limit("camera_rear") is None
    limits.remove("camera_ceiling")
    assert limits.limit("camera_ceiling") is None


# ── JpegResizer ──────────────────────────────────────────────────────────


@pytest.fixture
def camera_jpeg():
    """Кадр 1280×720 с узнаваемой картинкой: слева красное, справа синее, поперёк — белая полоса."""
    cv2 = pytest.importorskip("cv2", reason="уменьшение кадра требует cv2")
    np = pytest.importorskip("numpy")
    image = np.zeros((720, 1280, 3), dtype=np.uint8)
    image[:, :640] = (0, 0, 220)
    image[:, 640:] = (220, 0, 0)
    image[340:380, :] = (255, 255, 255)
    ok, encoded = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
    assert ok
    return bytes(encoded)


def _decode(data: bytes):
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    return cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)


@pytest.mark.parametrize("max_width, expected", [(800, (800, 450)), (640, (640, 360)), (320, (320, 180)), (160, (160, 90))])
def test_resizer_shrinks_a_wider_frame_to_the_requested_width(camera_jpeg, max_width, expected):
    outcome = JpegResizer().resize(camera_jpeg, max_width)

    assert not outcome.failed
    assert outcome.source == (1280, 720)
    assert outcome.target == expected
    assert jpeg_size(outcome.payload) == expected
    assert len(outcome.payload) < len(camera_jpeg)


def test_resized_frame_shows_the_same_picture(camera_jpeg):
    image = _decode(JpegResizer().resize(camera_jpeg, 640).payload)

    # Цвета BGR: слева красное, справа синее, посередине белая полоса — картинка та же, не перевёрнута.
    left = image[100, 160]
    right = image[100, 480]
    stripe = image[180, 320]
    assert left[2] > 180 and left[0] < 60
    assert right[0] > 180 and right[2] < 60
    assert min(stripe) > 200


@pytest.mark.parametrize("max_width", [1280, 1920])
def test_frame_that_is_not_wider_goes_out_byte_for_byte(camera_jpeg, max_width):
    outcome = JpegResizer().resize(camera_jpeg, max_width)

    assert outcome.payload is camera_jpeg
    assert outcome.target is None
    assert not outcome.failed
    assert outcome.elapsed_ms == 0.0


def test_payload_that_is_not_jpeg_goes_out_as_is():
    payload = b"\x89PNG\r\n\x1a\n" + bytes(64)

    outcome = JpegResizer().resize(payload, 320)

    assert outcome.payload is payload
    assert outcome.source is None
    assert not outcome.failed


def test_broken_jpeg_body_falls_back_to_the_original_bytes():
    pytest.importorskip("cv2")
    # Заголовок обещает 1280×720, данных кадра нет: декодер вернёт None.
    payload = _jpeg_header(1280, 720) + bytes(40)

    outcome = JpegResizer().resize(payload, 640)

    assert outcome.payload is payload
    assert outcome.failed
    assert outcome.target is None


def test_without_cv2_the_frame_goes_out_as_is_and_says_so(camera_jpeg):
    resizer = JpegResizer()
    resizer._available = False

    outcome = resizer.resize(camera_jpeg, 640)

    assert outcome.payload is camera_jpeg
    assert outcome.failed


def test_resizer_reports_time_from_its_clock(camera_jpeg):
    ticks = iter([10.0, 10.0075])
    outcome = JpegResizer(clock=lambda: next(ticks)).resize(camera_jpeg, 640)

    assert outcome.elapsed_ms == pytest.approx(7.5)


# ── ResizeJournal ────────────────────────────────────────────────────────


def _resized(elapsed_ms: float, size_out: int = 40_000) -> ResizeOutcome:
    return ResizeOutcome(payload=bytes(size_out), source=(1280, 720), target=(800, 450), elapsed_ms=elapsed_ms)


def test_journal_is_silent_inside_the_window_and_sums_up_when_it_closes():
    journal = ResizeJournal(period_s=60.0)

    assert journal.note("camera_rear", _resized(4.0), 120_000, now=100.0) == []
    assert journal.note("camera_rear", _resized(8.0), 120_000, now=130.0) == []
    lines = journal.note("camera_rear", _resized(6.0), 120_000, now=160.0)

    assert lines == ["quest: stream_resize topic=camera_rear 1280x720->800x450 frames=3 window=60s ms=6.0/8.0 kb=120->40"]
    # Следующее окно начинается с нуля.
    assert journal.note("camera_rear", _resized(5.0), 120_000, now=161.0) == []


def test_journal_keeps_two_sizes_of_one_topic_apart():
    journal = ResizeJournal(period_s=10.0)
    small = ResizeOutcome(payload=bytes(20_000), source=(1280, 720), target=(640, 360), elapsed_ms=2.0)

    journal.note("camera_rear", _resized(4.0), 120_000, now=0.0)
    journal.note("camera_rear", small, 120_000, now=1.0)
    lines = journal.note("camera_rear", small, 120_000, now=10.0)

    assert lines == [
        "quest: stream_resize topic=camera_rear 1280x720->640x360 frames=2 window=10s ms=2.0/2.0 kb=120->20",
        "quest: stream_resize topic=camera_rear 1280x720->800x450 frames=1 window=10s ms=4.0/4.0 kb=120->40",
    ]


def test_journal_reports_failures_and_ignores_frames_sent_as_is():
    journal = ResizeJournal(period_s=10.0)
    as_is = ResizeOutcome(payload=bytes(10), source=(640, 360))
    failed = ResizeOutcome(payload=bytes(10), source=(1280, 720), failed=True)

    journal.note("camera_rear", as_is, 10, now=0.0)
    journal.note("camera_rear", failed, 10, now=1.0)
    lines = journal.note("camera_rear", as_is, 10, now=10.0)

    assert lines == ["quest: stream_resize topic=camera_rear failed=1 window=10s — кадры ушли как есть"]


# ── StreamSizer: размеры всех сессий сервера ─────────────────────────────


def _count_resizes(sizer: StreamSizer) -> list[int]:
    calls: list[int] = []
    original = sizer.resizer.resize

    def spy(payload, max_width):
        calls.append(max_width)
        return original(payload, max_width)

    sizer.resizer.resize = spy
    return calls


def test_sizer_subscribe_returns_the_ack_field_only_for_a_camera_stream():
    pytest.importorskip("cv2")
    sizer = StreamSizer()
    sizer.open_session("s1")

    assert sizer.subscribe("s1", "camera_rear", 800) == {"max_width": 800}
    assert sizer.limit("s1", "camera_rear") == 800
    assert sizer.subscribe("s1", "lidar_2d", 800) == {}
    assert sizer.limit("s1", "lidar_2d") is None


def test_sizer_repeated_subscribe_without_the_field_lifts_the_width():
    pytest.importorskip("cv2")
    sizer = StreamSizer()
    sizer.open_session("s1")
    sizer.subscribe("s1", "camera_rear", 800)

    assert sizer.subscribe("s1", "camera_rear", None) == {}
    assert sizer.limit("s1", "camera_rear") is None
    sizer.subscribe("s1", "camera_rear", 640)
    assert sizer.subscribe("s1", "camera_rear", "wide") == {}
    assert sizer.limit("s1", "camera_rear") is None


def test_sizer_without_cv2_accepts_no_width():
    sizer = StreamSizer()
    sizer.resizer._available = False
    sizer.open_session("s1")

    assert sizer.subscribe("s1", "camera_rear", 800) == {}
    assert sizer.limit("s1", "camera_rear") is None


def test_sizer_forgets_a_topic_and_a_session():
    pytest.importorskip("cv2")
    sizer = StreamSizer()
    sizer.open_session("s1")
    sizer.open_session("s2")
    sizer.subscribe("s1", "camera_rear", 800)
    sizer.subscribe("s2", "camera_rear", 640)

    sizer.unsubscribe("s1", "camera_rear")
    assert sizer.limit("s1", "camera_rear") is None
    assert sizer.limit("s2", "camera_rear") == 640

    sizer.close_session("s2")
    assert sizer.session_count() == 1
    assert sizer.limit("s2", "camera_rear") is None
    # Сессии уже нет: запоздавшие SUBSCRIBE / UNSUBSCRIBE ничего не ломают и ничего не обещают в ack.
    sizer.unsubscribe("s2", "camera_rear")
    assert sizer.subscribe("s2", "camera_rear", 640) == {}
    assert sizer.limit("s2", "camera_rear") is None


def test_sized_frame_gives_each_session_its_own_size(camera_jpeg):
    sizer = StreamSizer()
    for session_id in ("wide", "narrow", "plain"):
        sizer.open_session(session_id)
    sizer.subscribe("wide", "camera_rear", 800)
    sizer.subscribe("narrow", "camera_rear", 320)

    frame = sizer.frame("camera_rear", camera_jpeg)

    assert jpeg_size(frame.for_session("wide")) == (800, 450)
    assert jpeg_size(frame.for_session("narrow")) == (320, 180)
    assert frame.for_session("plain") is camera_jpeg
    assert frame.for_session("nobody") is camera_jpeg


def test_sized_frame_transcodes_once_per_width(camera_jpeg):
    sizer = StreamSizer()
    for session_id in ("a", "b", "c"):
        sizer.open_session(session_id)
        sizer.subscribe(session_id, "camera_rear", 800)
    calls = _count_resizes(sizer)

    frame = sizer.frame("camera_rear", camera_jpeg)
    payloads = [frame.for_session(session_id) for session_id in ("a", "b", "c")]

    assert calls == [800]
    assert payloads[0] is payloads[1] is payloads[2]
    # Следующий кадр — новое перекодирование.
    sizer.frame("camera_rear", camera_jpeg).for_session("a")
    assert calls == [800, 800]


def test_sized_frame_of_another_topic_ignores_the_camera_width(camera_jpeg):
    sizer = StreamSizer()
    sizer.open_session("s1")
    sizer.subscribe("s1", "camera_rear", 320)
    calls = _count_resizes(sizer)

    assert sizer.frame("camera_ceiling", camera_jpeg).for_session("s1") is camera_jpeg
    assert calls == []


def test_sizer_emits_the_journal_lines(camera_jpeg):
    lines: list[str] = []
    sizer = StreamSizer(emit=lines.append)
    sizer.journal = ResizeJournal(period_s=0.0)
    sizer.open_session("s1")
    sizer.subscribe("s1", "camera_rear", 640)

    sizer.frame("camera_rear", camera_jpeg).for_session("s1")

    assert len(lines) == 1
    assert lines[0].startswith("quest: stream_resize topic=camera_rear 1280x720->640x360 frames=1 ")
