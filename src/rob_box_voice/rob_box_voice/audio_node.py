#!/usr/bin/env python3
"""
AudioNode - захват аудио с ReSpeaker Mic Array v2.0
Публикует: /audio/audio, /audio/vad, /audio/direction, /audio/speech_detected
"""

import rclpy
from rob_box_mcp_tools.ros_exit import publish_on_exit, shutdown_rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool, Int32, String
from audio_common_msgs.msg import AudioData
from rob_box_core.speech_client import watch_speaking
import pyaudio
import usb.core
import threading
import time
from typing import Optional

from rob_box_dialog_host.music_player_state import MUSIC_STATE_TOPIC, parse_music_state
from .core.playback_tap import DEFAULT_DIR as PLAYBACK_TAP_DIR, NO_TAP, tap_for
from .core import capture_close, speech_split
from .utils.audio_utils import find_respeaker_device, list_audio_devices, calculate_rms, calculate_db
from .utils.respeaker_interface import ReSpeakerInterface
from .utils.stderr_silence import ignore_stderr

# Issue #1160 — Prometheus metrics (этап 1 observability).
from rob_box_voice.observability import (
    is_metrics_enabled,
    record_audio_input_overflow,
    start_metrics_server,
)


class AudioNode(Node):
    """Нода для захвата аудио и публикации VAD/DoA с ReSpeaker."""

    def __init__(self):
        super().__init__('audio_node')

        # Параметры
        self.declare_parameter('sample_rate', 16000)
        self.declare_parameter('channels', 1)
        # Issue 1117 round-2: какие каналы усреднять для моно (0-based).
        # Дефолт = [0] — только Ch1 прошивки (=Ch0 в PyAudio-данных),
        # DSP-processed ASR (AEC + beamforming + NS + AGC на XVF-3000).
        # Ch2-5 в 6-channel firmware = сырые микрофоны, Ch6 = merged
        # playback reference. См. /tmp/issue_1117_assets/datasheet.md и
        # Respeaker.cfg (https://github.com/furushchev/respeaker_ros).
        # Прежний дефолт [0,1,2,3,4,5] (round-1, A/B-победитель на
        # yandex:empty) был выбран потому, что в исходной теории Ch5-6
        # считались «playback reference с чистой фразой». Round-2 показал,
        # что это была ошибка канала — правильный ASR-выход = Ch0 (DSP).
        # См. PR https://github.com/krikz/rob_box_project/pull/1123.
        # ⚠️ Для Huawei/UAC-устройств без 6-канальной прошивки параметр
        # игнорируется (audio_channel ловит invalid index — нет сигнала).
        self.declare_parameter('mix_channels', [0])
        # Issue 1050: 1024 → 4096. frames_per_buffer=1024 (64ms @16kHz) слишком
        # мал для Python-callback — GIL/публикация/USB VAD приводили к
        # paInputOverflow (PyAudio status 2) и потере сэмплов. 4096 = 256ms.
        self.declare_parameter('chunk_size', 4096)
        self.declare_parameter('vad_threshold', 3.5)
        self.declare_parameter('publish_rate', 10)
        self.declare_parameter('device_index', -1)  # -1 = auto-detect
        self.declare_parameter('audio_retry_period', 5.0)  # сек между попытками открыть захват
        # Issue #2701: watchdog захвата. audio_retry_period (выше) чинит
        # только «поток не открылся на старте» — здесь поток ОТКРЫТ, но
        # PortAudio перестал звать audio_callback без исключения (ReSpeaker
        # молча завис на ходу, 17.09.2026). audio_stall_timeout_s — сколько
        # секунд без audio_callback считается зависанием.
        self.declare_parameter('audio_stall_timeout_s', 5.0)
        # Второй признак того же зависания: VAD видит речь по USB HID
        # (отдельный канал, продолжает работать), а буфер захвата пуст —
        # «Речь отклонена: 0.00с» K раз ПОДРЯД. Счётчик сбрасывается на
        # первой успешно принятой фразе (см. check_vad_and_doa).
        self.declare_parameter('audio_stall_empty_speech_count', 3)
        # Heartbeat-файл для healthcheck контейнера (docker/vision/scripts/
        # voice_assistant/healthcheck_audio.sh) — issue #2701 п.3. Пустая
        # строка отключает запись (на случай окружений без /tmp, тесты).
        self.declare_parameter('audio_heartbeat_file', '/tmp/rob_box_audio_heartbeat')
        self.declare_parameter('device_name', 'ReSpeaker 4 Mic Array')
        # Запись того, что робот играет в динамик (опорный канал воспроизведения ReSpeaker), по файлу-флажку в этом
        # каталоге: звук для роликов со стенда (core/playback_tap.py). Пустая строка отключает.
        self.declare_parameter('playback_tap_dir', PLAYBACK_TAP_DIR)

        # Issue 989 Fix B (эхо-окно после речи робота) здесь больше не живёт (#4072): микрофон слышит всегда,
        # а что звучало только в окне после реплики, решает stt_node (core/echo_window.py). Глухой VAD в паузе
        # между сегментами выступления съедал «Робот, хватит».
        # Issue 989 Fix C: при активной музыке поднимаем порог VAD на
        # ReSpeaker (GAMMAVAD_SR) и дополнительно гейтим по уровню RMS —
        # музыка не должна триггерить VAD как речь.
        self.declare_parameter('music_vad_threshold', 6.0)
        self.declare_parameter('music_vad_min_db', -35.0)
        # Issue #1764: TRACK (Renardo/SuperCollider) — barge-in через
        # wake-gate не работал, потому что Fix C подавлял VAD даже когда
        # TTS НЕ активен. С TRACK-музыкой пользователь не мог перебить
        # трек командой «робот, выключи музыку» — wake-word отбрасывалось
        # как no_wake_word. Если barge_in_with_music=True (дефолт),
        # _vad_gated пропускает речь через AEC ReSpeaker (Ch1 в
        # 6-канальном режиме), и wake-word проходит как обычно. Старый
        # RMS-гейт остаётся fallback'ом (barge_in_with_music=False)
        # для сценариев без AEC (микрофон сырой, музыка из динамика).
        self.declare_parameter('barge_in_with_music', True)

        # Issue #1117 round-2: настройка DSP XVF-3000 при старте ноды
        # (через USB control transfer). Если устройство не найдено
        # (моки, чужой робот, нет USB-стека) — настройка тихо
        # пропускается, остальная работа ноды не страдает.
        self.declare_parameter('dsp_apply_on_start', True)
        # HPFONOFF: high-pass filter. Дефолт firmware = 3 (180Hz) режет
        # тихое «Р» в «Робот» (-26 dBFS), STT получает «обот» / «меня
        # зовут саша» без wake word → dialogue отбрасывает (no_wake_word).
        # 1 = 70 Hz сохраняет «Р». См. PR #1123.
        self.declare_parameter('hpf_on', 1)

        self.sample_rate = self.get_parameter('sample_rate').value
        self.channels = self.get_parameter('channels').value
        self.mix_channels = list(self.get_parameter('mix_channels').value or [])
        self.chunk_size = self.get_parameter('chunk_size').value
        self._playback_tap = tap_for(
            self.get_parameter('playback_tap_dir').value, self.channels, self.sample_rate, self.get_logger().info)
        self.vad_threshold = self.get_parameter('vad_threshold').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.device_index = self.get_parameter('device_index').value
        self.device_name = self.get_parameter('device_name').value
        # Issue #2701: параметры watchdog'а захвата.
        self.audio_stall_timeout_s = float(
            self.get_parameter('audio_stall_timeout_s').value or 5.0
        )
        self.audio_stall_empty_speech_count = int(
            self.get_parameter('audio_stall_empty_speech_count').value or 3
        )
        self.audio_heartbeat_file = str(
            self.get_parameter('audio_heartbeat_file').value or ''
        )
        # Issue 989: параметры анти-эхо (музыка; эхо-окно речи — у stt_node, #4072).
        self.music_vad_threshold = float(self.get_parameter('music_vad_threshold').value)
        self.music_vad_min_db = float(self.get_parameter('music_vad_min_db').value)
        # Issue #1764: см. declare_parameter ниже.
        self.barge_in_with_music = bool(self.get_parameter('barge_in_with_music').value)
        # Issue #1117 round-2: DSP tuning при старте.
        self.dsp_apply_on_start = bool(self.get_parameter('dsp_apply_on_start').value)
        self.hpf_on = int(self.get_parameter('hpf_on').value)

        # QoS для аудио потока
        audio_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=10
        )

        # Publishers
        self.audio_pub = self.create_publisher(AudioData, '/audio/audio', audio_qos)
        self.speech_audio_pub = self.create_publisher(AudioData, '/audio/speech_audio', audio_qos)
        # Метки кусков одной речи (#6125): stt_node отдаёт длинную речь в диалог одной репликой
        marks_pub = self.create_publisher(String, speech_split.CHUNK_MARK_TOPIC, 50)
        speech_split.attach(self, marks_pub, AudioData, String)
        self.vad_pub = self.create_publisher(Bool, '/audio/vad', 10)
        self.direction_pub = self.create_publisher(Int32, '/audio/direction', 10)
        self.state_pub = self.create_publisher(String, '/audio/state', 10)

        # Issue 989: подписки на речь робота и музыку для анти-эхо гейтов.
        # /voice/speech/event — речь робота (PR-15 15-0b #3711, раньше старый
        # String-топик состояния TTS): «говорит», пока звучит реплика любого агента
        # (SpeakingWatch: started ... finished|cancelled|rejected). На фронтах
        # чистится pre-roll; эхо-окно после речи — у stt_node (#4072).
        self._robot_speech = watch_speaking(self, self._on_robot_speech)
        # /voice/music/state — снимок плеера от mcp_server (Fix C, с #3133 —
        # JSON, ADR-0141): при активной музыке поднимаем порог VAD, чтобы бит
        # не триггерил речь. Latched (TRANSIENT_LOCAL, depth 1) как у
        # публикатора: после рестарта сразу знаем, играет ли музыка.
        music_state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(String, MUSIC_STATE_TOPIC, self._on_music_state, music_state_qos)

        # ReSpeaker interface
        self.respeaker = ReSpeakerInterface()

        # PyAudio
        self.pyaudio_instance: Optional[pyaudio.PyAudio] = None
        self.stream: Optional[pyaudio.Stream] = None

        # Ретрай открытия захвата (см. open_audio_stream). Исходный
        # device_index держим отдельно: после неудачного open индекс
        # сбрасывается к нему, чтобы авто-поиск прошёл заново.
        self._device_index_param = self.device_index
        self._audio_retry_count: int = 0
        self._audio_retry_timer = None
        self._audio_retry_period: float = float(
            self.get_parameter('audio_retry_period').value or 5.0
        )
        # Раз в сколько попыток печатать ERROR после третьей неудачи.
        self._audio_retry_quiet_every: int = max(
            1, int(60.0 / self._audio_retry_period)
        )

        # Issue #2701: состояние watchdog'а захвата (поток открыт, но
        # молчит) и empty-speech детектора (VAD=речь по HID, буфер пуст).
        # Оба признака ведут к одному и тому же переоткрытию потока —
        # см. _reopen_audio_stream.
        self._last_audio_data_monotonic: Optional[float] = None
        self._empty_speech_streak: int = 0
        self._audio_stall_reopen_count: int = 0

        # Состояние
        self.is_running = False
        self.audio_thread: Optional[threading.Thread] = None

        # Параметры VAD
        self.declare_parameter('speech_continuation', 1.5)  # Время после окончания речи (секунды)
        # Буфер перед началом речи (pre-roll). Должен покрывать ЛАТЕНЦИЮ VAD:
        # аппаратный GAMMAVAD на ReSpeaker + опрос на 10Hz (100ms) + джиттер
        # потока. На слабом/грязном сигнале (e2e через динамик + стена) VAD
        # срабатывает с задержкой 300-800ms — при 0.5s начало фразы («робот»)
        # выпадало из окна и STT слышал «оберт» → «роберт» (фикс #15, PR #1090).
        # Issue #1117: на e2e round-46/47/48 STT всё ещё возвращает текст БЕЗ
        # «робот» — даже с 1.0s окно обрезает начало при особенно тихом сигнале
        # (тихое «р» в «робот» через динамик робота), когда VAD-латентность
        # достигает 800-1100ms (см. A/B VOICE_COMMANDS_RESEARCH.md: на -42 dB
        # Yandex empty, на -26 dB OK — но VAD на ReSpeaker порогом 3.5dB режет
        # первые 100-200ms тихой речи). 1.5s = 2.5x запас к 600ms и покрывает
        # даже сценарий «пользователь говорит "робот" ровно в момент окончания
        # TTS» (1.5s после конца речи робота ещё не наполнилось тишиной).
        self.declare_parameter('speech_prefetch', 1.5)      # Буфер перед началом речи (issue #1117: 1.0 → 1.5s)
        self.declare_parameter('speech_min_duration', 0.3)  # Минимальная длительность
        self.declare_parameter('speech_max_duration', 15.0) # Максимальная длительность (секунды)

        self.speech_continuation = self.get_parameter('speech_continuation').value
        self.speech_prefetch = self.get_parameter('speech_prefetch').value
        self.speech_min_duration = self.get_parameter('speech_min_duration').value
        self.speech_max_duration = self.get_parameter('speech_max_duration').value

        # Буферы для VAD
        self.is_speeching = False
        # ВАЖНО: speech_stopped_time должен быть в ПРОШЛОМ, а не «сейчас».
        # Иначе первый же tick check_vad_and_doa увидит time_since_stop≈0
        # (меньше speech_continuation) и включит is_speeching=True ещё до
        # реальной речи: буфер наполнится ~3s шума при старте, а первый
        # захват пользователя приклеится ПОСЛЕ этого шума (pre-roll уже не
        # подставится — буфер непустой) → STT слышит «…роберт» вместо «робот».
        try:
            from rclpy.duration import Duration as _Duration

            self.speech_stopped_time = self.get_clock().now() - _Duration(
                seconds=self.speech_continuation + 1.0
            )
        except Exception:  # pragma: no cover — защита для тестовых моков
            self.speech_stopped_time = self.get_clock().now()
        self.speech_audio_buffer = b""
        self.speech_prefetch_buffer = b""
        self.speech_prefetch_bytes = int(
            self.speech_prefetch * self.sample_rate * 2)  # 16-bit = 2 bytes
        self.prev_vad = False

        # Issue 1050: счётчики paInputOverflow для rate-limited диагностики.
        # Не пишем в лог каждый overflow (спам), а раз в окно — с числом
        # случаев и размером чанка, чтобы по live-логам видеть динамику.
        self._overflow_count = 0
        self._overflow_last_logged = 0.0
        self._overflow_log_window_s = 60.0

        # Issue #1125 / t_1bbc233a: rate-limit broad-catch VAD/DoA WARN.
        # Раньше broad-catch стрелял WARN ~20 раз/сек (каждый timer-callback),
        # забивая docker logs и тратя CPU на f-string/PID-парсинг. Период
        # 60с — компромисс: не теряем сигнал, но WARN не молчит дольше
        # минуты. Инициализируется None (первая ошибка всегда логируется).
        self._vad_doa_last_warn_ns: Optional[int] = None
        self._vad_doa_warn_period_ns: int = int(60.0 * 1e9)  # 60 секунд

        # Issue 989: анти-эхо состояние.
        # TTS: True пока звучит речь робота (SpeechEvent started ... finished/cancelled/rejected).
        self.tts_active: bool = False
        # Музыка: True когда mcp_server сообщил "playing" на /voice/music/state.
        self.music_active: bool = False
        # Текущий уровень сигнала (dB) для программного гейта VAD (Fix C).
        # Обновляется в audio_callback; стартуем как «тишина».
        self._current_db: float = -100.0

        # Таймер для VAD/DoA (после sleep(5) безопасно!)
        self.timer = self.create_timer(1.0 / self.publish_rate, self.check_vad_and_doa)

        # Issue #2701: watchdog захвата — отдельный таймер 1Hz, не зависит
        # от respeaker.is_connected() (в отличие от check_vad_and_doa),
        # потому что зависание потока никак не связано с USB HID VAD/DoA.
        self.audio_watchdog_timer = self.create_timer(1.0, self._check_audio_watchdog)

        # Issue #1160 — Prometheus metrics server (этап 1).
        # Порт 9113 — стандартный для audio_node (barge-in, session).
        self.declare_parameter('metrics_port', 9113)
        metrics_port: int = int(self.get_parameter('metrics_port').value or 0)
        if metrics_port > 0 and is_metrics_enabled():
            if start_metrics_server(metrics_port):
                self.get_logger().info(
                    f"📊 Audio metrics server listening on :{metrics_port}/metrics"
                )
            else:
                self.get_logger().warning(
                    f"📊 Audio metrics port {metrics_port} not bound "
                    "(busy or prometheus_client missing)"
                )

        # Инициализация
        self.get_logger().info('AudioNode инициализирован')
        self.initialize_hardware()

    def initialize_hardware(self):
        """Инициализация ReSpeaker и PyAudio."""
        # Подключиться к ReSpeaker для VAD/DoA через USB
        if self.respeaker.connect():
            self.get_logger().info('✓ ReSpeaker USB подключен для VAD/DoA')
            device_info = self.respeaker.get_device_info()
            if device_info:
                self.get_logger().info(f"  Устройство: {device_info['product']}")

            # Issue #1117 round-2: DSP tuning (HPFONOFF) при старте.
            self._apply_dsp()

            # НЕ настраиваем параметры - только ЧИТАЕМ VAD!
            # Любая USB запись может заблокировать PyAudio!
            # self.respeaker.configure_audio_processing(agc=True, noise_suppression=True)
            # self.respeaker.set_vad_threshold(self.vad_threshold)
            self.get_logger().info(f'  VAD threshold: {self.vad_threshold} dB (по умолчанию)')
        else:
            self.get_logger().warning('⚠ ReSpeaker USB не найден для VAD/DoA')

        # Захват аудио запускаем ВСЕГДА и отдельно от DSP: раньше открытие
        # потока лежало внутри _apply_dsp и пропадало при dsp_apply_on_start=
        # False либо при неподключённом USB HID.
        self.open_audio_stream()

    def _apply_dsp(self) -> None:
        """Применить настройки DSP XVF-3000 (issue #1117 round-2).

        ⚠️ Раньше в initialize_hardware был запрет на любую USB-запись
        (могло заблокировать PyAudio). Теперь осторожно: configure_dsp()
        оборачивает write_parameter в try/except внутри, и мы ещё
        страхуемся тут. PyAudio не блокируется, запись происходит
        ДО открытия аудио-потока (см. порядок вызовов в open_audio_stream).
        На пути к set_vad_threshold (music-state) уже есть устоявшаяся
        запись — значит путь безопасен.

        Если устройство не подключено / write вернул False / исключение —
        только лог-warning, нода продолжает работать с firmware default.
        """
        if not self.dsp_apply_on_start:
            return
        if not self.respeaker or not self.respeaker.is_connected():
            # Нет смысла слать write_parameter — заранее отказываемся,
            # избегая таймаута USB-стека.
            self.get_logger().debug(
                '  HPFONOFF: пропуск — ReSpeaker USB не подключен.'
            )
            return
        try:
            ok = self.respeaker.configure_dsp(hpf_on=self.hpf_on)
            if ok:
                self.get_logger().info(
                    f'  HPFONOFF={self.hpf_on} (issue #1117 round-2): '
                    f'применён. Дефолт firmware = 3 (180Hz), режет «Р».'
                )
            else:
                self.get_logger().info(
                    '  HPFONOFF: не записан — запись параметров ReSpeaker выключена (#6403), '
                    'работает дефолт прошивки (3 = 180 Гц).'
                )
        except Exception as e:  # noqa: BLE001 — фича не критична
            self.get_logger().warning(
                f'  HPFONOFF: ошибка записи ({e!r}). Используется дефолт firmware.'
            )

    def open_audio_stream(self) -> None:
        """Открыть PyAudio-поток захвата с ReSpeaker.

        Вызывается при старте и повторно из _retry_audio_stream, пока
        устройство не найдётся. Разовая попытка не годится: ReSpeaker
        появляется в перечислении PortAudio позже остальных USB-карт, и
        когда на шине есть вторая USB-аудио-карта (потолочная камера),
        5-секундного ожидания стабилизации USB не хватает. Нода при этом
        оставалась живой — VAD/DoA идут по USB HID и продолжали работать, —
        но каждая фраза уходила в «Речь отклонена: 0.00с», потому что
        буфер захвата не наполнялся.
        """
        if self.stream is not None:
            return

        # Перечисление устройств PortAudio делает в момент инициализации,
        # поэтому на каждую попытку нужен свежий инстанс. Это работает,
        # только пока PyAudio - единственный пользователь PortAudio в
        # процессе: инициализации считаются, и список пересобирается, когда
        # счётчик дошёл до нуля. sounddevice в этом процессе (он держит
        # PortAudio с импорта до выхода) замораживал список навсегда (#6402).
        if self.pyaudio_instance is not None:
            try:
                self.pyaudio_instance.terminate()
            except Exception:  # noqa: BLE001 — освобождение best-effort
                pass
            self.pyaudio_instance = None

        # Глушим ALSA ошибки как в jsk-ros-pkg
        with ignore_stderr(enable=True):
            self.pyaudio_instance = pyaudio.PyAudio()

        # Найти устройство
        if self.device_index is None or self.device_index < 0:
            self.device_index = find_respeaker_device(self.pyaudio_instance)
            if self.device_index is None:
                self._log_stream_failure('❌ ReSpeaker аудио устройство не найдено!')
                if self._audio_retry_count == 0:
                    self.list_available_devices()
                self.publish_state('error_no_device')
                self._schedule_audio_retry()
                return

        self.get_logger().info(f'✓ Используется аудио устройство index={self.device_index}')

        # Открыть аудио поток
        try:
            self.stream = self.pyaudio_instance.open(
                format=pyaudio.paInt16,
                channels=self.channels,
                rate=self.sample_rate,
                input=True,
                input_device_index=self.device_index,
                frames_per_buffer=self.chunk_size,
                stream_callback=self.audio_callback
            )

            self.get_logger().info(f'✓ Аудио поток открыт: {self.sample_rate}Hz, {self.channels}ch')
            if self.mix_channels:
                self.get_logger().info(
                    f'✓ mix_channels={self.mix_channels} — каналы для моно-микса '
                    '(issue #1117 round-2: [0]=Ch1 DSP-processed ASR; ранее '
                    'использовался [0,1,2,3,4,5] = все 6 каналов, ошибка канала).'
                )
            # Issue #2554: явно печатаем frames_per_buffer в обеих
            # единицах (frames / байты / мс), чтобы в логах старта ноды
            # было видно, какой размер чанка реально выставлен — и
            # оператор не путал «49152 байт в overflow-логе» с
            # «frames_per_buffer=49152». 4096 frames @ 16kHz mono =
            # 256 мс; в 6-канальном режиме это 49152 байт.
            bytes_per_chunk = self.chunk_size * self.channels * 2
            chunk_ms = (self.chunk_size / float(self.sample_rate)) * 1000.0
            self.get_logger().info(
                f'✓ frames_per_buffer={self.chunk_size} frames '
                f'({bytes_per_chunk} байт, ~{chunk_ms:.0f} мс @ {self.sample_rate}Hz '
                f'× {self.channels} ch × 2 Б) — issue #1050/2554'
            )
            self.publish_state('ready')

        except Exception as e:
            self.stream = None
            # Индекс мог устареть (карта переехала) — ищем заново на ретрае.
            self.device_index = self._device_index_param
            self._log_stream_failure(f'❌ Ошибка открытия аудио потока: {e}')
            self.publish_state('error_stream')
            self._schedule_audio_retry()
            return

        # Запустить поток
        self.is_running = True
        self.stream.start_stream()
        if self._audio_retry_count:
            self.get_logger().info(
                f'▶ Захват аудио запущен (устройство найдено с '
                f'{self._audio_retry_count + 1}-й попытки)'
            )
        else:
            self.get_logger().info('▶ Захват аудио запущен')
        self._audio_retry_count = 0
        if self._audio_retry_timer is not None:
            self._audio_retry_timer.cancel()
            self._audio_retry_timer = None
        self.publish_state('running')

    def _log_stream_failure(self, message: str) -> None:
        """Лог неудачи захвата: первые попытки громко, дальше раз в минуту.

        Ретрай бесконечный (устройство могут воткнуть в любой момент), а
        ERROR каждые 5с забил бы docker logs.
        """
        quiet = (
            self._audio_retry_count >= 3
            and self._audio_retry_count % self._audio_retry_quiet_every != 0
        )
        if quiet:
            self.get_logger().debug(f'{message} (попытка {self._audio_retry_count + 1})')
        elif self._audio_retry_count == 0:
            self.get_logger().error(message)
        else:
            self.get_logger().error(
                f'{message} (попытка {self._audio_retry_count + 1}, '
                f'повтор каждые {self._audio_retry_period}с)'
            )

    def _schedule_audio_retry(self) -> None:
        """Поставить одноразовый таймер на следующую попытку открыть поток."""
        self._audio_retry_count += 1
        if self._audio_retry_timer is not None:
            self._audio_retry_timer.cancel()
        self._audio_retry_timer = self.create_timer(
            self._audio_retry_period, self._on_audio_retry
        )

    def _on_audio_retry(self) -> None:
        """Callback одноразового retry-таймера."""
        if self._audio_retry_timer is not None:
            self._audio_retry_timer.cancel()
            self._audio_retry_timer = None
        self.open_audio_stream()

    # ------------------------------------------------------------------
    # Issue #2701: watchdog захвата — «поток открыт, но замолчал на ходу».
    #
    # _schedule_audio_retry/_on_audio_retry (выше) лечат только «поток не
    # открылся на старте»: open_audio_stream() возвращается немедленно,
    # если self.stream уже не None. Здесь ситуация другая — PortAudio
    # перестаёт звать audio_callback БЕЗ исключения (17.09.2026, лог
    # обрывается на «⚠️ ReSpeaker не принял threshold 3.5 dB», дальше
    # тишина), контейнер остаётся Up (healthy), потому что процесс жив.
    #
    # Два независимых признака зависания ведут в один и тот же
    # _reopen_audio_stream:
    #   1) _check_audio_watchdog (таймер 1Hz) — возраст последнего
    #      audio_callback с данными превысил audio_stall_timeout_s.
    #   2) check_vad_and_doa — K подряд «Речь отклонена: 0.00с» при
    #      VAD=речь (речь пришла по USB HID, а буфер захвата пуст).
    # ------------------------------------------------------------------

    def _check_audio_watchdog(self) -> None:
        """Watchdog-тик: жив ли поток, зовёт ли PortAudio audio_callback.

        Проверяем именно ФАКТ вызова callback (см. комментарий в
        audio_callback), а не «была ли речь» — во время TTS-мута (issue
        #993) VAD подавлен программно, но callback продолжает штатно
        публиковать /audio/audio, поэтому ложных срабатываний тут быть
        не должно.
        """
        if self.stream is None:
            # Поток ещё не открыт — этим занимается обычный retry
            # (_schedule_audio_retry), watchdog тут ни при чём.
            return
        if self._last_audio_data_monotonic is None:
            # Поток только что открылся, ни одного callback ещё не было —
            # рано делать выводы (даём шанс первому чанку прийти).
            return

        age = time.monotonic() - self._last_audio_data_monotonic
        if age < self.audio_stall_timeout_s:
            # Поток жив — обновляем heartbeat для healthcheck контейнера.
            self._touch_audio_heartbeat()
            return

        self.get_logger().warning(
            f'⚠️ [issue 2701] Захват завис: audio_callback молчит '
            f'{age:.1f}с (таймаут {self.audio_stall_timeout_s}с). '
            f'Переоткрываю поток.'
        )
        self._reopen_audio_stream()

    def _touch_audio_heartbeat(self) -> None:
        """Обновить heartbeat-файл для healthcheck контейнера (issue #2701 п.3).

        docker/sound/scripts/voice_assistant/healthcheck_audio.sh
        проверяет возраст этого файла; если захват завис дольше
        audio_stall_timeout_s, файл не обновляется, и healthcheck
        возвращает unhealthy вместо молчаливого «healthy». Полноценная
        интеграция через /diagnostics — за рамками этого PR (issue #2701
        п.3 оставлен открытым в части «через /diagnostics»).
        """
        if not self.audio_heartbeat_file:
            return
        try:
            with open(self.audio_heartbeat_file, 'w', encoding='utf-8') as fh:
                fh.write(str(time.time()))
        except OSError as exc:  # noqa: BLE001 — heartbeat не должен ронять ноду
            self.get_logger().debug(
                f'[issue 2701] Не удалось обновить heartbeat-файл: {exc!r}'
            )

    def _reopen_audio_stream(self) -> None:
        """Закрыть зависший stream/PyAudio и запланировать переоткрытие.

        Общий путь для watchdog'а (audio_callback молчит) и empty-speech
        детектора («Речь отклонена: 0.00с» K раз подряд). Переиспользует
        _schedule_audio_retry — тот же путь ретрая, что и «устройство не
        найдено на старте» (issue #2701 п.1/п.2).
        """
        self._audio_stall_reopen_count += 1
        self.is_running = False
        # Мёртвое устройство из stop_stream() может не вернуть управление:
        # закрываем с ограничением по времени, иначе узел выходит и его
        # поднимает launch (#6412).
        capture_close.close_or_exit(self.stream, self.get_logger())
        self.stream = None
        # Индекс мог устареть (ReSpeaker отвалился и переехал на другой
        # индекс при повторном перечислении PortAudio, ту же логику
        # использует ветка "Ошибка открытия" в open_audio_stream) — ищем
        # заново на ретрае, а не жёстко держимся за старый.
        self.device_index = self._device_index_param
        self._last_audio_data_monotonic = None
        self._empty_speech_streak = 0
        self.get_logger().warning(
            f'🔁 [issue 2701] Переоткрытие захвата #{self._audio_stall_reopen_count} '
            f'(watchdog/empty-speech детектор зависания ReSpeaker).'
        )
        self.publish_state('error_stall')
        self._schedule_audio_retry()

    def _note_speech_accepted(self) -> None:
        """Issue #2701 п.2: успешная фраза сбрасывает empty-speech streak.

        Захват точно живой — буфер только что реально наполнился и прошёл
        проверку длительности. Вынесено из check_vad_and_doa как отдельный
        метод (ADR-0021 R1 CC-budget guard, ``cc_budget_baseline.json``
        грандфазерил check_vad_and_doa на CC=19): каждый вызов оттуда
        безусловный, поэтому сам check_vad_and_doa не набирает лишний CC
        за счёт ветвления, которое теперь живёт здесь.
        """
        self._empty_speech_streak = 0

    def _note_empty_speech(self, buf_len: int) -> None:
        """Issue #2701 п.2: детектор «речь по HID, буфер захвата пуст».

        Вызывается безусловно из check_vad_and_doa на каждый отказ фразы
        (см. комментарий в _note_speech_accepted про ADR-0021 R1) — вся
        ветвящаяся логика (пустой ли буфер, дотянул ли счётчик до порога,
        лог, переоткрытие) сосредоточена здесь.

        VAD увидел речь по USB HID (иначе is_speeching не включился бы), а
        буфер захвата пуст — audio_callback не наполнял его, значит поток
        завис (тот же симптом, что и 17.09.2026: «Речь отклонена: 0.00с»
        10 раз подряд, дальше от захвата ни одного сообщения). Длинные/
        короткие-но-непустые фразы счётчик НЕ трогают — это штатные
        срабатывания VAD, не признак зависания.
        """
        if buf_len != 0:
            return
        self._empty_speech_streak += 1
        if self._empty_speech_streak < self.audio_stall_empty_speech_count:
            return
        self.get_logger().warning(
            f'⚠️ [issue 2701] {self._empty_speech_streak} фраз(ы) '
            f'подряд «0.00с» (VAD видит речь по HID, буфер '
            f'захвата пуст) — похоже, захват завис. '
            f'Переоткрываю поток.'
        )
        self._reopen_audio_stream()

    def _vad_doa_warn_throttle_ready(self) -> bool:
        """Троттлинг VAD/DoA WARN/ERROR (Issue #1125/t_1bbc233a), один раз
        в ``self._vad_doa_warn_period_ns``.

        Общий помощник для всех мест, где мы дросселируем логи вокруг
        VAD/DoA чтения (``_read_and_publish_doa`` и общий except в
        ``check_vad_and_doa``) — раньше условие дублировалось в каждом
        except-блоке, что тоже поднимало CC. ``time.monotonic()`` (не
        ``get_clock()``), чтобы внутри except-блока не зависеть от rclpy.
        Побочный эффект: при True обновляет ``_vad_doa_last_warn_ns``, так
        что вызывающий обязан звать это ровно один раз перед логированием.
        """
        now = int(time.monotonic() * 1e9)
        if (
            self._vad_doa_last_warn_ns is None
            or (now - self._vad_doa_last_warn_ns) >= self._vad_doa_warn_period_ns
        ):
            self._vad_doa_last_warn_ns = now
            return True
        return False

    def _read_and_publish_doa(self) -> None:
        """Прочитать DoA с ReSpeaker и опубликовать /audio/direction.

        Вынесено из check_vad_and_doa (ADR-0021 R1 CC-budget guard, см.
        _note_speech_accepted про тот же приём) — весь try/except с двумя
        типами ошибок жил прямо в check_vad_and_doa и поднял его CC с
        баз-лайна 19 до 24 (issue DoA-баг: get_direction → get_doa).
        """
        try:
            direction = self.respeaker.get_doa()
            if direction is not None:
                msg = Int32()
                msg.data = direction
                self.direction_pub.publish(msg)
        except (AttributeError, TypeError) as e:
            # Баг в коде (например неверное имя метода на
            # ReSpeakerInterface), а не USB/pipe ошибка - молчать тут же
            # означает НИКОГДА не публиковать /audio/direction без
            # единого следа в логах.
            if self._vad_doa_warn_throttle_ready():
                self.get_logger().error(
                    f'DoA: баг в коде respeaker-интерфейса: {e}',
                    exc_info=True,
                )
        except (usb.core.USBError, OSError) as e:
            # USB/pipe ошибка - как раньше пропускаем цикл, но с
            # warn-троттлингом вместо полной тишины.
            if self._vad_doa_warn_throttle_ready():
                self.get_logger().warning(f'DoA USB/pipe ошибка: {e}')

    def audio_callback(self, in_data, frame_count, time_info, status):
        """Callback для PyAudio stream."""
        if status:
            # Issue 1050: status=2 (paInputOverflow) — входной буфер
            # переполнен, сэмплы потеряны. Rate-limited лог + диагностика.
            self._log_overflow(frame_count, in_data)

        if in_data:
            # Issue #2701: watchdog смотрит на ФАКТ вызова callback с
            # данными, а не на то, была ли распознана речь — во время
            # TTS-мута (issue #993) VAD подавлен, но PortAudio продолжает
            # звать этот callback штатно, так что здесь ложных пропусков
            # быть не должно. Пишем ДО проверки is_running: даже если
            # нода в процессе остановки, факт «PortAudio жив» важен сам
            # по себе (is_running гейтит только публикацию/буферизацию
            # ниже).
            self._last_audio_data_monotonic = time.monotonic()

        # Публиковать RAW аудио данные
        if in_data and self.is_running:
            msg = AudioData()

            # Если многоканальное аудио - конвертируем в моно
            if self.channels > 1:
                import numpy as np
                # Конвертируем bytes в numpy массив int16
                audio_data = np.frombuffer(in_data, dtype=np.int16)
                # Разделяем на каналы: [ch1, ch2, ..., ch6, ch1, ch2, ...]
                audio_data = audio_data.reshape(-1, self.channels)
                # опорный канал воспроизведения - в файл, пока стоит флажок (core/playback_tap.py)
                getattr(self, '_playback_tap', NO_TAP).feed(audio_data)
                # Issue 1117 round-2: усредняем ВЫБРАННЫЕ каналы.
                # ReSpeaker в 6-канальном режиме (см. /tmp/issue_1117_assets/
                # datasheet.md): Ch1 = DSP-processed ASR (AEC+beamforming+
                # NS+AGC), Ch2-5 = сырые микрофоны, Ch6 = merged playback
                # reference. Брать всё [0..5] НЕЛЬЗЯ: смешение 4 raw +
                # 1 processed + 1 playback даёт неустойчивое STT.
                # Канонический выбор = только Ch1 (= индекс 0) — DSP уже
                # сделал шумоподавление и эхо. Резервный вариант
                # [0,1,2,3] (только сырые микрофоны) — для A/B-проверки;
                # НЕ дефолт. mix_channels=[0] = дефолт round-2.
                if self.mix_channels:
                    # Берём только запрошенные каналы (валидные индексы)
                    channels = [c for c in self.mix_channels if 0 <= c < self.channels]
                    if channels:
                        audio_data = audio_data[:, channels]
                # Усреднение по выбранным каналам для получения моно
                mono_data = audio_data.mean(axis=1).astype(np.int16)
                # Конвертируем обратно в bytes
                audio_bytes = mono_data.tobytes()
            else:
                audio_bytes = in_data

            msg.data = list(audio_bytes)
            self.audio_pub.publish(msg)

            # Issue 989 Fix C: обновляем текущий уровень сигнала для
            # программного гейта VAD при активной музыке.
            try:
                self._current_db = calculate_db(calculate_rms(audio_bytes))
            except Exception:  # noqa: BLE001 — не критично для захвата
                pass

            # Буферизация для speech_audio
            if self.is_speeching:
                # Во время речи - добавляем в speech buffer (первый чанк - с prefetch), под замком резки кусков (#6125)
                speech_split.append_speech(self, audio_bytes)
            else:
                # Вне речи - обновляем prefetch buffer
                self.speech_prefetch_buffer += audio_bytes
                self.speech_prefetch_buffer = self.speech_prefetch_buffer[-self.speech_prefetch_bytes:]

        return (None, pyaudio.paContinue)

    def _log_overflow(self, frame_count: int, in_data) -> None:
        """Rate-limited лог paInputOverflow (issue #1050, расширение #2554).

        Статус 2 (paInputOverflow) означает, что входной буфер переполнен
        и сэмплы потеряны — обычно Python-callback не успел за периодом
        (GIL, тяжёлая публикация AudioData, блокирующие USB VAD/DoA чтения
        в check_vad_and_doa). Считаем каждый случай, но пишем в лог не
        чаще раза в ``_overflow_log_window_s`` секунд: строка не спамит,
        а по числу случаев и размеру чанка видно динамику после фикса
        (увеличение frames_per_buffer 1024 → 4096).

        Issue #2554 (DJ live 2026-09-15): оператор смотрел в лог
        ``chunk 49152/49152 байт`` и думал, что ``frames_per_buffer=49152``
        — но ``49152 = 4096 frames × 6 ch × 2 байт int16``. Это просто
        размер буфера в байтах в 6-канальном режиме, а не «столько
        фреймов на чанк». Чтобы таких ложных выводов не было, лог
        теперь печатает ОБЕ величины — фреймы (то, что задано в
        ``chunk_size``) и байты (то, что получает PortAudio). Также
        инкрементируем Prometheus-метрику
        ``voice_audio_input_overflow_total`` (issue #1160, этап 1+2) для
        тренда, а не только для немедленной диагностики.
        """
        # Каждый случай — это инкремент счётчика (даже если лог
        # rate-limited). Метрика показывает РЕАЛЬНЫЙ rate, а не частоту
        # лог-строк.
        record_audio_input_overflow(frames_per_buffer=int(self.chunk_size))
        self._overflow_count += 1
        now = time.monotonic()
        if now - self._overflow_last_logged < self._overflow_log_window_s:
            return
        self._overflow_last_logged = now
        # Issue #2554: ожидаемое считаем от chunk_size (то, что PortAudio
        # ДОЛЖЕН был прислать по контракту), а не от frame_count (то, что
        # пришло в callback). Это две разные величины:
        #   * ``chunk_size`` (= self.chunk_size) = frames_per_buffer,
        #     заданный при open(). На overflow PortAudio занижает
        #     frame_count, чтобы callback не висел вечно.
        #   * ``frame_count`` (= переданный параметр) = сколько фреймов
        #     PortAudio реально отдал в этот callback (может быть < chunk_size).
        # Раньше лог писал expected = frame_count × ch × 2 — это
        # маскировало факт потери: «получил 1024 фрейма, потерял 0»
        # когда на самом деле должно было быть 4096. Теперь видно
        # честную разницу.
        expected_bytes = int(self.chunk_size) * self.channels * 2
        got_bytes = len(in_data) if in_data else 0
        lost_bytes = max(0, expected_bytes - got_bytes)
        # Печатаем ОБЕ величины: frames_per_buffer (chunk_size, то, что
        # задано в YAML/параметре) и размер буфера в байтах (то, что
        # фактически проходит через PortAudio, = frames × ch × 2).
        # Раньше печатался только байтовый размер — оператор видел
        # «49152» и думал, что frames_per_buffer=49152 (issue #2554).
        self.get_logger().warning(
            f"[issue 1050/2554] PyAudio paInputOverflow (status=2): "
            f"{self._overflow_count} случаев за окно "
            f"{self._overflow_log_window_s:.0f}с, "
            f"frames_per_buffer={self.chunk_size}, "
            f"buffer={got_bytes}/{expected_bytes} байт "
            f"({self.chunk_size} frames × {self.channels} ch × 2 Б), "
            f"потеряно ~{lost_bytes} байт"
        )

    # ------------------------------------------------------------------
    # Issue 989: анти-эхо гейты (Fix C — музыка; эхо-окно речи — stt_node, #4072)
    # ------------------------------------------------------------------
    def _on_robot_speech(self, speaking: bool) -> None:
        """Фронт речи робота (``SpeechEvent``): VAD не трогаем ни во время речи, ни после неё.

        «Звучит» решает ``SpeakingWatch`` (реплика любого агента от
        ``started`` до ``finished|cancelled|rejected``, ``watch_speaking``);
        здесь — только реакция на фронты: чистим pre-roll, чтобы хвост
        прошлого звука не встал в начало следующего захвата (иначе STT
        склеит «…роберт» из обрывка).

        Issue 993 barge-in: НЕ гейтим VAD пока робот говорит — wake-word
        gate в диалоге отсекает эхо собственного голоса, а пользователь
        может перебить рэп/ответ командой «робот, добавь музыку».

        #4072: после речи VAD тоже не гейтится, и начатая фраза на фронте
        не сбрасывается. Выступление звучит сегментами с паузой 1–2 с:
        глухой микрофон в паузе и сброс буфера на старте следующего
        сегмента съедали «Робот, хватит» (до STT доезжало «замолчи»).
        Эхо собственного голоса после реплики режет stt_node: фраза,
        чей голос звучал только в эхо-окне, проходит лишь ясным стопом
        с вейком (core/echo_window.py).

        Если VAD к началу воспроизведения уже молчит, отмечаем границу
        в записи (#6515). Только в самом конце фразы и только если голос
        не вернулся, speech_split заменит этот хвост тишиной.
        """
        if speaking:
            speech_split.note_playback_start(self)
            self.get_logger().info(
                "🔇 [issue 993] TTS активен — VAD пропускает речь "
                "(barge-in через wake-word gate)"
            )
        else:
            self.get_logger().info(
                "🔇 [issue 989/#4072] TTS закончился — VAD слушает, эхо-окно решает stt_node"
            )
        self.speech_prefetch_buffer = b""
        self.tts_active = bool(speaking)

    def _on_music_state(self, msg: String) -> None:
        """Состояние музыки от mcp_server (Fix C).

        При активной музыке поднимаем эффективный порог VAD (3.5 → 6-8 dB),
        чтобы бит/мелодия не триггерили «речь». Порог применяется к железу
        best-effort (set_vad_threshold может не поддерживаться на всех
        прошивках ReSpeaker) и к программному гейту по RMS.

        Issue #1764: если barge_in_with_music=True, при активной музыке
        НЕ поднимаем порог VAD и НЕ гейтим RMS — пользователь должен
        мочь перебить TRACK командой «робот, …» через AEC ReSpeaker
        (Ch1 в 6-канальном режиме). Аппаратный VAD остаётся на дефолтном
        уровне; музыкальный фон уже подавлен AEC.
        """
        # Issue #3133: payload — JSON-снимок плеера (ADR-0141); парсер
        # понимает и старую плоскую строку. Мусор состояние не трогает.
        snapshot = parse_music_state(msg.data)
        if snapshot is None:
            return
        was_active = self.music_active
        self.music_active = snapshot.is_playing()
        if self.music_active == was_active:
            return
        if self.music_active:
            if self.barge_in_with_music:
                # Issue #1764: оставляем VAD на дефолтном пороге — wake-word
                # должен проходить как без музыки. AEC на ReSpeaker Ch1 уже
                # убирает музыкальный сигнал из ASR-канала.
                self.get_logger().info(
                    f"🎵 [issue 1764] Музыка активна + barge_in_with_music=True "
                    f"— VAD threshold остаётся {self.vad_threshold} dB "
                    f"(wake-gate пропускает «робот» поверх трека)"
                )
                # НЕ зовём _apply_vad_threshold → железный VAD на дефолте.
            else:
                self.get_logger().info(
                    f"🎵 [issue 989] Музыка активна — VAD threshold {self.vad_threshold} → "
                    f"{self.music_vad_threshold} dB (strict mode)"
                )
                self._apply_vad_threshold(self.music_vad_threshold)
        else:
            self.get_logger().info(
                f"🎵 [issue 989] Музыка остановлена — VAD threshold → {self.vad_threshold} dB"
            )
            self._apply_vad_threshold(self.vad_threshold)

    def _apply_vad_threshold(self, threshold: float) -> None:
        """Best-effort применение порога VAD к железу ReSpeaker."""
        if not self.respeaker.is_connected():
            self.get_logger().debug(
                f"[issue 989] ReSpeaker не подключён — порог {threshold} dB только программный"
            )
            return
        try:
            ok = self.respeaker.set_vad_threshold(threshold)
            if ok:
                self.get_logger().info(f"✅ [issue 989] ReSpeaker VAD threshold = {threshold} dB")
            else:
                self.get_logger().warning(
                    f"⚠️ [issue 989] ReSpeaker не принял threshold {threshold} dB — программный гейт остаётся"
                )
        except Exception as exc:  # noqa: BLE001 — USB write может блокировать PyAudio
            self.get_logger().warning(
                f"⚠️ [issue 989] Не удалось set_vad_threshold({threshold}): {exc}"
            )

    def _vad_gated(self, vad: bool) -> bool:
        """Применить анти-эхо гейты к аппаратному VAD.

        Возвращает эффективное значение VAD с учётом активной музыки
        (Fix C): программный порог по RMS.

        Речь робота VAD не гейтит — ни во время неё (issue 993 barge-in:
        пользователь перебивает рэп/ответ командой «робот, …»), ни после
        (#4072: в паузе между сегментами выступления микрофон был глух).
        Эхо собственного голоса после реплики режет stt_node по тому, где
        звучал голос фразы (core/echo_window.py), а не глухота здесь.

        Issue #1764 (TRACK/Renardo barge-in): если barge_in_with_music=True
        И музыка активна — НЕ гейтим VAD по RMS. AEC на ReSpeaker Ch1
        (6-канальный режим) уже убирает музыкальный сигнал из
        ASR-канала, поэтому wake-word «робот» проходит как обычно.
        Иначе VAD подавляет тихое «Р» в «робот» поверх бита, STT получает
        «обот» → dialogue отбрасывает как no_wake_word → робот «глохнет».
        Legacy-поведение (barge_in_with_music=False) сохранено для
        сценариев без AEC (микрофон сырой, e2e через стену).
        """
        if not vad:
            return False
        if self.music_active:
            # Issue #1764: barge-in через TRACK. AEC на ReSpeaker уже
            # фильтрует музыку; пользователь должен мочь сказать «робот,
            # выключи музыку» во время трека. Пропускаем VAD без RMS-гейта.
            if self.barge_in_with_music:
                return True
            # Legacy Fix C: аппаратный VAD может ловить бит как «речь».
            # Программный гейт: RMS должен быть выше music_vad_min_db,
            # иначе это музыка/шум, а не голос поверх музыки.
            if self._current_db < self.music_vad_min_db:
                self.get_logger().debug(
                    f"🎵 [issue 989] VAD подавлен музыкой: dB={self._current_db:.1f} < "
                    f"{self.music_vad_min_db} (strict)"
                )
                return False
        return True

    def check_vad_and_doa(self):
        """Проверка VAD и DoA от ReSpeaker."""
        if not self.respeaker.is_connected():
            return

        try:
            # Получить текущее время
            now = self.get_clock().now()

            # VAD - читаем с обработкой ошибок
            try:
                vad = self.respeaker.get_vad()
            except Exception as e:
                # Pipe error или другая USB ошибка - пропускаем этот цикл
                # (такое может быть если PyAudio активно использует устройство)
                return

            if vad is None:
                return  # Ошибка чтения, пропускаем

            # Issue 989: анти-эхо гейт музыки (strict mode); эхо-окно речи — у stt_node (#4072).
            vad_eff = self._vad_gated(bool(vad))

            if vad_eff != self.prev_vad:
                # Публикуем только при изменении
                msg = Bool()
                msg.data = vad_eff
                self.vad_pub.publish(msg)
                self.get_logger().info(f'🎙️  VAD: {"речь" if vad_eff else "тишина"}')
                self.prev_vad = vad_eff

            # Обработка состояния речи
            if vad_eff:
                # Речь обнаружена - обновляем время остановки
                self.speech_stopped_time = now
                # Длинная речь - кусок в STT по ходу, не после паузы (#6125)
                speech_split.emit_running_chunk(self)

            # Проверяем время с момента окончания речи
            time_since_stop = (now - self.speech_stopped_time).nanoseconds / 1e9

            if time_since_stop < self.speech_continuation:
                # Речь продолжается (или недавно закончилась)
                if not self.is_speeching:
                    pre_roll_s = len(self.speech_prefetch_buffer) / (self.sample_rate * 2)
                    # Issue #1117: телеметрия заполненности pre-roll. Если он
                    # заполнен менее 80% от целевого — VAD сработал СРАЗУ после
                    # начала речи (либо буфер был очищен TTS/state-циклом недавно),
                    # и первые 200-300ms «робот» могли не попасть в захват.
                    # WARNING → можно увидеть в docker logs и понять, нужен ли
                    # ещё больший speech_prefetch.
                    fill_ratio = (
                        pre_roll_s / self.speech_prefetch if self.speech_prefetch > 0 else 1.0
                    )
                    pre_roll_msg = (
                        f'🗣️  Начало речи (pre-roll {pre_roll_s*1000:.0f}ms '
                        f'из {self.speech_prefetch*1000:.0f}ms'
                    )
                    if fill_ratio < 0.8:
                        self.get_logger().warning(
                            f'{pre_roll_msg}, '
                            f'⚠️ fill={fill_ratio*100:.0f}% — VAD-латентность '
                            f'выше окна, первые чанки могли потеряться)'
                        )
                    else:
                        self.get_logger().info(f'{pre_roll_msg})')
                self.is_speeching = True
            elif self.is_speeching:
                # Речь закончилась - публикуем накопленный буфер (под замком резки; метка конца речи, #6125)
                buf = speech_split.take_speech_buffer(self)
                self.is_speeching = False

                # Вычисляем длительность
                duration = len(buf) / (self.sample_rate * 2)  # 16-bit = 2 bytes

                if duration >= self.speech_min_duration:
                    self.get_logger().info(f'✅ Речь распознана: {duration:.2f}с')
                    # Issue 1076 (телеметрия): честный «замолчал → фраза готова»
                    # = time_since_stop (>= speech_continuation), а НЕ 0. Раньше
                    # T_accept считался от «Получена фраза» (после 3с паузы) —
                    # итоговый «замолчал → акцепт» занижался на speech_continuation.
                    # Этот лог + «фраза→ПРИНЯТО» в stt_node дают честный полный замер.
                    self.get_logger().info(
                        f"📊 [telemetry] silence_to_phrase_s={time_since_stop:.2f} "
                        f"(speech_continuation={self.speech_continuation})"
                    )
                    # Публикуем speech_audio; речь длиннее speech_max_duration
                    # режется на куски, а не выбрасывается (issue #3762).
                    # Хвост речи, от которой куски ушли по ходу, - последним куском с меткой (#6125).
                    speech_split.publish_phrase_end(self, buf)
                    # Issue #2701: первая успешная фраза сбрасывает счётчик
                    # empty-speech детектора — захват точно живой. Вынесено
                    # в отдельный метод (ADR-0021 R1 CC-budget guard, см.
                    # _note_speech_accepted).
                    self._note_speech_accepted()
                else:
                    self.get_logger().warning(f'❌ Речь отклонена: {duration:.2f}с (min={self.speech_min_duration}, max={self.speech_max_duration})')
                    # Issue #2701 п.2: детектор «VAD видит речь по HID, буфер
                    # захвата пуст» K раз подряд — вынесен в отдельный метод
                    # (ADR-0021 R1 CC-budget guard: два новых `if` внутри
                    # check_vad_and_doa подняли бы CC этого грандфазеренного
                    # метода с 19 до 21; сам детектор со своей веточной
                    # логикой живёт в _note_empty_speech, здесь — безусловный
                    # вызов).
                    self._note_empty_speech(len(buf))

            # DoA - читаем и публикуем (вынесено в _read_and_publish_doa,
            # ADR-0021 R1 CC-budget guard).
            self._read_and_publish_doa()

        except Exception as e:
            # Issue #1125 / t_1bbc233a: bare `pre` NameError регрессировал
            # один раз из-за опечатки `pre` (с дефисом, без подчёркивания)
            # в f-string. Python-парсер разобрал её как `pre - roll_msg`
            # (BINARY_SUBTRACT), и broad-catch стрелял `NameError: name
            # 'pre' is not defined` каждые 50мс. Чтобы будущие регрессии
            # NameError/AttributeError не выглядели как безобидный WARN,
            # логируем stack trace (exc_info=True). Это даёт полный
            # traceback в docker logs и сильно ускоряет будущую
            # диагностику. Сверху — дросселирование (иначе 20 WARN/сек
            # забивают лог и съедают CPU на f-string/PID-парсинг).
            if 'Pipe error' in str(e):
                # Известная шумная ошибка USB-стека — пропускаем без лога.
                return
            if self._vad_doa_warn_throttle_ready():
                self.get_logger().warning(
                    f'VAD/DoA ошибка: {e}', exc_info=True,
                )

    def publish_state(self, state: str):
        """Публиковать состояние ноды."""
        msg = String()
        msg.data = state
        self.state_pub.publish(msg)

    def list_available_devices(self):
        """Вывести список доступных аудио устройств."""
        if self.pyaudio_instance:
            devices = list_audio_devices(self.pyaudio_instance)
            self.get_logger().info('Доступные аудио устройства:')
            for dev in devices:
                self.get_logger().info(
                    f"  [{dev['index']}] {dev['name']} "
                    f"({dev['channels']}ch, {dev['sample_rate']}Hz)"
                )

    def shutdown(self):
        """Корректное завершение работы."""
        self.get_logger().info('Остановка AudioNode...')
        self.is_running = False
        getattr(self, '_playback_tap', NO_TAP).stop()

        try:
            if self.stream:
                self.stream.stop_stream()
                self.stream.close()
        except Exception as exc:  # noqa: BLE001 — shutdown не должен падать
            self.get_logger().warning(
                f'⚠️ Не удалось остановить аудио-поток: {exc!r}'
            )

        try:
            if self.pyaudio_instance:
                self.pyaudio_instance.terminate()
        except Exception as exc:  # noqa: BLE001 — shutdown не должен падать
            self.get_logger().warning(
                f'⚠️ Не удалось завершить PyAudio: {exc!r}'
            )

        try:
            if self.respeaker and self.respeaker.is_connected():
                self.respeaker.disconnect()
        except Exception as exc:  # noqa: BLE001 — shutdown не должен падать
            self.get_logger().warning(
                f'⚠️ Не удалось отключить ReSpeaker: {exc!r}'
            )

        # обработчик SIGINT мог закрыть контекст раньше: публиковать некуда, узел не падает (ros_exit)
        publish_on_exit(lambda: self.publish_state('stopped'))
        self.get_logger().info('✓ AudioNode остановлен')


def main(args=None):
    rclpy.init(args=args)
    node = AudioNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        shutdown_rclpy(rclpy)  # обработчик SIGINT мог закрыть контекст сам - без RCLError и «exit code 1» (ros_exit)


if __name__ == '__main__':
    main()
