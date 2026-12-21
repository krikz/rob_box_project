#!/usr/bin/env python3
"""
SoundNode - воспроизведение звуковых эффектов
Подписывается: /voice/sound/trigger (String JSON {sound, request_id}, тул play_sound), /voice/expression/request (earcon рефлексов)
Публикует: /voice/sound/state (String), /voice/sound/event (SoundEvent), /voice/expression/event (ExpressionEvent)

На каждый запрос звука - событие: started, затем finished, либо skipped{busy|voice_stream|not_found|error}.
Молчаливого пропуска нет (ADR-0150 §5.5.2, V33, PR-3b #3690).
"""

import json
import os
import random
import threading
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from rob_box_mcp_tools.ros_exit import shutdown_rclpy
import sounddevice as sd
from audio_common_msgs.msg import AudioData
from pydub import AudioSegment
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from rob_box_dialog import expression
from rob_box_dialog_msgs.msg import ExpressionEvent, ExpressionRequest, SessionState, SoundEvent
from rob_box_mcp_tools.chimera_package import package_dir as chimera_package_dir
from rob_box_mcp_tools.chimera_package import verified_clip

from .audio_playback_manager import AudioPlaybackManager
from .core.sound_answer import (
    CLIP_DIR_PARAM,
    MANIFEST_PARAM,
    StopFlag,
    arm,
    clip_file_ready,
    clip_outcome,
    clip_path,
    default_manifest,
    load_manifest,
)
from .core.sound_requests import (  # noqa: F401 - EARCON_SOUNDS читают тесты и скрипты
    EARCON_SOUNDS,
    SKIP_BUSY,
    SKIP_ERROR,
    SKIP_NOT_FOUND,
    SoundRequestsMixin,
    parse_trigger,
    trigger_source,
)
from .utils.audio_utils import find_respeaker_device_sounddevice

# Рация (voice passthrough): тишина дольше этого порога (сек) закрывает
# голосовой stream (план P1, Task 1.2, решение D7).
VOICE_SILENCE_TIMEOUT = 0.3


def abort_chimera(node, data: str) -> None:
    """JSON ``{"abort": request_id}`` рвёт только клип с этой меткой (Химера), не рацию и не режим."""
    try:
        body = json.loads(data)
    except ValueError:
        return
    if isinstance(body, dict):
        node.abort_request(str(body.get("abort") or ""))


def load_answer_clips(node) -> int:
    """Клипы режима «отвечай звуками» в ``node.sounds`` — по id, из каталога конфига.

    Каталог пуст или файла нет — клипа в словаре нет, и это не ошибка: ``select_sound`` честно
    скажет ``not_found``. Громкость та же, что у остальных звуков. Возвращает, сколько легло.
    """
    loaded = 0
    for clip in load_manifest(node.sound_answer_manifest).clips:
        path = clip_path(node.sound_answer_clip_dir, clip)
        if not path or not os.path.isfile(path):
            continue
        try:
            audio = AudioSegment.from_wav(path)
            node.sounds[clip.clip_id] = audio + node.volume_db if node.volume_db else audio
            loaded += 1
            node.get_logger().info(f"  ✓ клип {clip.clip_id}: {len(audio)}ms, {audio.frame_rate}Hz")
        except Exception as exc:  # noqa: BLE001 — битый файл не роняет ноду, клипа просто нет
            node.get_logger().error(f"  ❌ клип {clip.clip_id} не прочитан: {exc}")
    return loaded


def drop_queued_answer_clips(node) -> None:
    """Снять из очереди клип режима. Обычный эффект в очереди «стоп» не трогает.

    Ждущий клип иначе стартует из ``release_channel`` после обрыва и доигрывает до ``finished``:
    код скажет «Сказал.» про звук, который останавливали.
    """
    with node._play_lock:
        queued = node._queued
        if queued is None or queued[0] not in node._answer_ids:
            return
        node._queued = None
    node._skip(queued[2], queued[1], "stopped")


def dispatch_sound_stop(node, data: str) -> None:
    """Голый ``STOP`` — рация и клип режима. JSON — обрыв Химеры. Чужое тело не трогает никого.

    ``sd.stop()`` зовётся, только если сейчас играет клип режима: конец PTT публикует тот же STOP,
    и глушить им обычный эффект или Химеру нельзя. Очередь снимается только у клипов режима.
    """
    body = data.strip()
    if body.upper() == "STOP":
        node._close_voice_stream()
        node._answer_stop.set()
        drop_queued_answer_clips(node)
        if node.current_sound in node._answer_ids:
            node.playback_manager.stop_playback(node_name="sound_node")
        return
    if body.startswith("{"):
        abort_chimera(node, body)


def load_effect_sounds(node, directory: str) -> Tuple[int, int]:
    """mp3 эффектов из ``directory`` в ``node.sounds``; вернуть ``(загружено, mp3 в каталоге)``.

    Рядом с mp3 лежат README, каталог звуков и скрипты подготовки пака — в счёт «из скольки» они не идут: строка
    «54/62» читалась как восемь потерянных звуков при восьми файлах не-mp3. Битый mp3 в словарь не попадает и
    остаётся виден в счёте и строкой ошибки с именем файла.
    """
    mp3_files = [filename for filename in os.listdir(directory) if filename.endswith(".mp3")]
    loaded = 0
    for filename in mp3_files:
        sound_name = filename.replace(".mp3", "")
        try:
            audio = AudioSegment.from_mp3(os.path.join(directory, filename))
            if node.volume_db != 0:
                audio = audio + node.volume_db
            node.sounds[sound_name] = audio
            loaded += 1
            node.get_logger().info(f"  ✓ {sound_name}: {len(audio)}ms, {audio.frame_rate}Hz")
        except Exception as e:
            node.get_logger().error(f"  ❌ Ошибка загрузки {filename}: {e}")
    return loaded, len(mp3_files)


def load_chimera_clips(node, directory: str) -> int:
    """WAV поставки Химеры — по имени файла. Каталога нет — ноль, это не ошибка пакета эффектов.

    Имя файла и есть то, что публикует тул: ``select_sound`` найдёт его прямым совпадением.
    Битый файл пропускается, как битый mp3, и в словарь не попадает.
    """
    if not os.path.isdir(directory):
        return 0
    loaded = 0
    for filename in sorted(os.listdir(directory)):
        if not filename.endswith(".wav") or not verified_clip(directory, filename):
            continue
        path = os.path.join(directory, filename)
        try:
            audio = AudioSegment.from_wav(path)
            node.sounds[filename] = audio + node.volume_db if node.volume_db else audio
            loaded += 1
            node.get_logger().info(f"  ✓ chimera {filename}: {len(audio)}ms, {audio.frame_rate}Hz")
        except Exception as exc:  # noqa: BLE001 — битый клип не роняет ноду, его просто нет
            node.get_logger().error(f"  ❌ клип Химеры {filename} не прочитан: {exc}")
    if loaded:
        node.get_logger().info(f"✅ Клипов Химеры: {loaded}")
    return loaded


class SoundNode(SoundRequestsMixin, Node):
    """Нода для воспроизведения звуковых эффектов."""

    def __init__(self):
        super().__init__("sound_node")

        # Параметры
        self.declare_parameter("sound_pack_dir", "/ws/sound_pack")  # Docker path по умолчанию
        self.declare_parameter("volume_db", -12.0)  # Регулировка громкости (dB), -12dB ≈ 24% громкости
        self.declare_parameter("trigger_animations", True)
        self.declare_parameter("animation_topic", "/animations/trigger")
        # Каталог режима «отвечай звуками» (ADR-0175 §1.2). Пустой каталог файлов — пакета §0.1 ещё нет.
        self.declare_parameter(MANIFEST_PARAM, default_manifest())
        self.declare_parameter(CLIP_DIR_PARAM, "")

        sound_pack_dir = self.get_parameter("sound_pack_dir").value
        # Expand ~ только если это локальный путь (не /ws/...)
        if sound_pack_dir.startswith("~"):
            self.sound_pack_dir = os.path.expanduser(sound_pack_dir)
        else:
            self.sound_pack_dir = sound_pack_dir
        self.volume_db = self.get_parameter("volume_db").value
        self.trigger_animations = self.get_parameter("trigger_animations").value
        self.animation_topic = self.get_parameter("animation_topic").value
        self.sound_answer_manifest = str(self.get_parameter(MANIFEST_PARAM).value or "")
        self.sound_answer_clip_dir = str(self.get_parameter(CLIP_DIR_PARAM).value or "")
        self._answer_stop = StopFlag()
        self._answer_ids = (
            {clip.clip_id for clip in load_manifest(self.sound_answer_manifest).clips}
            if self.sound_answer_manifest
            else set()
        )

        # Callback для изменения параметров во время работы
        self.add_on_set_parameters_callback(self.parameters_callback)

        # Subscribers
        self.trigger_sub = self.create_subscription(String, "/voice/sound/trigger", self.trigger_callback, 10)
        # Earcon рефлексов хода (ADR-0150 §5.5.3): «услышал», «готово», «не вышло».
        self.expression_sub = self.create_subscription(
            ExpressionRequest, "/voice/expression/request", self.expression_callback, 10
        )
        # Тишина (#3984): сцена Silence в снимке сессии - «услышал» становится тихим muffled, «готово» молчит.
        self.session_sub = self.create_subscription(
            SessionState,
            "/dialog/session",
            self.session_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        # STOP закрывает голосовой стрим рации (PTT Quest/Telegram). mp3 из библиотеки генераций здесь больше не
        # играет — он на деке движка (ADR-0158 PR-2), стоп — stop_music → PlayerOwner.
        self.sound_stop_sub = self.create_subscription(String, "/voice/sound/stop", self.sound_stop_callback, 10)
        # Рация (voice passthrough): голос оператора из Quest (/avatar/voice_in).
        # best-effort + volatile QoS, чтобы не доигрывать stale-чанки после
        # потери соединения (план P1, Task 1.1).
        voice_in_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=10,
        )
        self.voice_in_sub = self.create_subscription(
            AudioData, "/avatar/voice_in", self.voice_in_callback, voice_in_qos
        )

        # Состояние голосового стрима (Task 1.2)
        self._voice_stream = None  # sd.OutputStream во время голоса оператора
        self._voice_last_activity = 0.0  # monotonic timestamp последнего чанка
        # Таймер: закрыть стрим при тишине (проверка каждый VOICE_SILENCE_TIMEOUT).
        self.create_timer(VOICE_SILENCE_TIMEOUT, self._voice_stream_watchdog)

        # Publishers
        self.state_pub = self.create_publisher(String, "/voice/sound/state", 10)
        self.sound_event_pub = self.create_publisher(SoundEvent, "/voice/sound/event", 10)
        self.expression_event_pub = self.create_publisher(ExpressionEvent, "/voice/expression/event", 10)

        # Опционально: триггер анимаций
        if self.trigger_animations:
            self.animation_pub = self.create_publisher(String, self.animation_topic, 10)

        # Инициализация аудио устройства
        self.device_index = None
        self.initialize_audio_device()

        # Менеджер воспроизведения (предотвращает ALSA конфликты)
        self.playback_manager = AudioPlaybackManager.get_instance()

        # Хранилище звуков
        self.sounds: Dict[str, AudioSegment] = {}  # filename (без .mp3) → AudioSegment
        self.trigger_map: Dict[str, str] = {}  # trigger → filename mapping из catalog.json
        self.sound_groups: Dict[str, List[str]] = {
            # Random groups for variety
            "talk": ["talk_1", "talk_2", "talk_3", "talk_4"],
            "cute": ["cute", "very_cute"],
            "confused": ["confused", "confused_alt"],
            "drip": ["robot_drip_a1", "robot_drip_d4", "robot_drip_d5", "robot_drip_e4"],
            "work": ["dot_matrix_1", "dot_matrix_2", "dot_matrix_3"],
            "talk_beep": ["videogame_talk_beep", "videogame_talk_beep_high"],
        }

        # Состояние
        self.is_playing = False
        self.current_sound: Optional[str] = None
        self.play_thread: Optional[threading.Thread] = None
        self._play_lock = threading.Lock()
        # Очередь play_sound из одного места и конец текущего звука (core/sound_requests.py, #3698).
        self._queued = None
        self._aborted = ""
        self._request_id = ""
        self._busy_until: Optional[float] = None

        # Инициализация
        self.get_logger().info("SoundNode инициализирован")
        self.load_sounds()

    def initialize_audio_device(self):
        """Инициализация аудио устройства для воспроизведения.

        ВАЖНО: всегда используем device=None (ALSA default).
        asound.conf маршрутизирует default → dmix_respeaker → hw:1,0.
        dmix позволяет TTS и sound_node воспроизводить одновременно.
        Если использовать прямой hardware-индекс (hw:1,0), dmix обходится
        и второй sd.play() получает PaErrorCode -9985 (Device unavailable).
        """
        self.device_index = None  # ALSA default → dmix_respeaker (через asound.conf)
        try:
            default_out = sd.query_devices(kind="output")
            device_name = default_out.get("name", "?") if isinstance(default_out, dict) else str(default_out)
            self.get_logger().info(f"✅ Sound playback: ALSA default device → dmix_respeaker ({device_name[:60]})")
        except Exception as e:
            self.get_logger().warning(f"⚠️ Не удалось получить info об ALSA default device: {e}")

    def load_sounds(self):
        """Загрузка всех звуковых файлов из sound_pack/."""
        load_chimera_clips(self, chimera_package_dir())
        if not os.path.exists(self.sound_pack_dir):
            self.get_logger().error(f"❌ Директория sound_pack не найдена: {self.sound_pack_dir}")
            self.publish_state("error_no_dir")
            return

        self.get_logger().info(f"📂 Загрузка звуков из {self.sound_pack_dir}...")

        # Загрузить catalog.json для mapping trigger → filename
        catalog_path = os.path.join(self.sound_pack_dir, "sound_catalog.json")
        if os.path.exists(catalog_path):
            try:
                with open(catalog_path, "r", encoding="utf-8") as f:
                    catalog = json.load(f)

                # Построить trigger_map из catalog['sounds']
                sounds = catalog.get("sounds", {})
                for filename, info in sounds.items():
                    if not filename.endswith(".mp3"):
                        continue
                    if "trigger" in info:
                        sound_name = filename.replace(".mp3", "")
                        self.trigger_map[info["trigger"]] = sound_name

                self.get_logger().info(f"✅ Загружено {len(self.trigger_map)} trigger mappings из catalog.json")

            except Exception as e:
                self.get_logger().error(f"❌ Ошибка чтения catalog.json: {e}")
        else:
            self.get_logger().warning(f"⚠️ Файл catalog.json не найден: {catalog_path}")

        # mp3 эффектов. Клипы Химеры уже загружены из package_dir() в начале метода.
        loaded_count, mp3_count = load_effect_sounds(self, self.sound_pack_dir)
        self.get_logger().info(f"✅ Загружено звуков: {loaded_count}/{mp3_count}")
        clips = load_answer_clips(self)
        if clips:
            self.get_logger().info(f"✅ Клипов режима «отвечай звуками»: {clips}")

        # Информация об аудио устройстве
        if self.device_index is not None:
            devices = sd.query_devices()
            device_name = devices[self.device_index]["name"]
            self.get_logger().info(f"🔊 Аудио устройство: {device_name} (index {self.device_index})")
        else:
            self.get_logger().info("🔊 Аудио устройство: default system device")

        if loaded_count > 0:
            self.publish_state("ready")
        else:
            self.publish_state("error_no_sounds")

    def session_callback(self, msg: SessionState):
        """Снимок сессии: есть ли сцена ``Silence`` у личности (чужой агент состояние не меняет)."""
        silenced = expression.session_silence(msg)
        if silenced is not None and silenced != self._silenced:
            self._silenced = silenced
            self.get_logger().info(
                "🤫 Тишина: earcon'ы приглушены" if silenced else "🔔 Тишина снята: earcon'ы обычные"
            )

    def trigger_callback(self, msg: String):
        """Триггер звукового эффекта: исход - ``SoundEvent`` с ``request_id`` запроса (его ждёт тул ``play_sound``)."""
        trigger, request_id = parse_trigger(msg.data)
        self.get_logger().info(f"🔔 Триггер: {trigger} (request {request_id[:8]})")
        self._pending_source = trigger_source(msg.data)
        self.start_sound(trigger, request_id, queue=True)

    def sound_stop_callback(self, msg: String):
        """``/voice/sound/stop``: голый ``STOP`` — рация и клип режима, JSON — обрыв Химеры."""
        dispatch_sound_stop(self, msg.data)

    def voice_in_callback(self, msg):
        """Голос оператора (/avatar/voice_in, AudioData int16 PCM 16 kHz).

        Стриминговый вывод: первый чанк открывает sd.OutputStream
        (16 kHz, stereo int16 — ReSpeaker требует 2 канала), последующие
        пишутся в него. Один stream на весь PTT-сеанс, чтобы не было
        кликов/лага от повторного открытия (план P1, Task 1.2, D7).
        """
        try:
            # AudioData.data приходит как list[int] (tts_node/audio_node публикуют
            # `list(bytes)`) — нормализуем через bytes() перед frombuffer.
            chunk = np.frombuffer(bytes(msg.data), dtype=np.int16)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"❌ voice_in: невалидный AudioData: {e}")
            return
        if chunk.size == 0:
            return
        # Mono → stereo (ReSpeaker playback требует 2 канала, как в tts_node).
        stereo = np.column_stack((chunk, chunk))

        if self._voice_stream is None:
            self._open_voice_stream()
        stream = self._voice_stream
        if stream is None:
            return

        try:
            stream.write(stereo)
            self._voice_last_activity = time.monotonic()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"❌ voice_in: ошибка записи в stream: {e}")
            self._close_voice_stream()

    def _open_voice_stream(self):
        """Открыть OutputStream для голоса (16 kHz, stereo int16)."""
        try:
            self._voice_stream = sd.OutputStream(
                samplerate=16000,
                channels=2,
                dtype="int16",
                device=self.device_index,
            )
            self._voice_stream.start()
            self._voice_last_activity = time.monotonic()
            self.get_logger().info("🎙️ Voice passthrough stream открыт (16k stereo int16)")
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"❌ Не удалось открыть voice stream: {e}")
            self._voice_stream = None

    def _close_voice_stream(self):
        """Закрыть голосовой stream (если открыт)."""
        stream = self._voice_stream
        if stream is None:
            return
        for op in ("stop", "close"):
            try:
                getattr(stream, op)()
            except Exception:  # noqa: BLE001
                pass
        self._voice_stream = None

    def _close_voice_stream_if_idle(self, now: Optional[float] = None) -> bool:
        """Закрыть голосовой stream, если тишина дольше VOICE_SILENCE_TIMEOUT.

        Args:
            now: текущее время (time.monotonic). Для тестов можно передать
                явно, чтобы детерминированно проверить порог.

        Returns:
            True, если stream закрыт; False иначе.
        """
        if self._voice_stream is None:
            return False
        if now is None:
            now = time.monotonic()
        if now - self._voice_last_activity >= VOICE_SILENCE_TIMEOUT:
            self.get_logger().info("🎙️ Тишина — закрываю voice passthrough stream")
            self._close_voice_stream()
            return True
        return False

    def _voice_stream_watchdog(self):
        """Таймер: закрыть стрим при тишине."""
        self._close_voice_stream_if_idle()

    def select_sound(self, trigger: str) -> Optional[str]:
        """Выбрать звук по триггеру. Клип режима без файла в каталоге конфига — не найден, не выдуман."""
        if trigger in self._answer_ids and not clip_file_ready(
            self.sound_answer_manifest, self.sound_answer_clip_dir, trigger
        ):
            return None
        # 1. Проверить trigger_map (из catalog.json)
        if trigger in self.trigger_map:
            sound_name = self.trigger_map[trigger]
            if sound_name in self.sounds:
                return sound_name

        # 2. Прямое совпадение с filename (для обратной совместимости)
        if trigger in self.sounds:
            return trigger

        # 3. Проверить группы (например, trigger="talk" → random из talk_1..4)
        if trigger in self.sound_groups:
            available = [name for name in self.sound_groups[trigger] if name in self.sounds]
            if available:
                return random.choice(available)

        # 4. Попробовать найти похожий
        for sound_name in self.sounds.keys():
            if trigger.lower() in sound_name.lower():
                return sound_name

        return None

    def play_sound_thread(self, sound_name: str, trigger: str, request_id: str = ""):
        """Воспроизведение звука в отдельном потоке; ``started`` -> ``finished`` | ``skipped{busy|error}``."""
        self.is_playing = True
        self.current_sound = sound_name
        self.publish_state(f"playing_{sound_name}")
        self.publish_sound_event(request_id, SoundEvent.KIND_STARTED, sound_name)
        outcome, reason = SoundEvent.KIND_FINISHED, ""
        generation = arm(self._answer_stop) if sound_name in self._answer_ids else None

        try:
            self.get_logger().info(f"▶️ Играю: {sound_name}")

            # Триггер анимации (если включено)
            if self.trigger_animations:
                self.trigger_animation(trigger)

            # Получить аудио
            audio = self.sounds[sound_name]

            # ReSpeaker playback требует: 16kHz, stereo (2 channels)
            # (проверено через /proc/asound/card1/stream0)
            if audio.frame_rate != 16000:
                self.get_logger().debug(f"Ресемплинг {audio.frame_rate} Hz → 16000 Hz")
                audio = audio.set_frame_rate(16000)

            # Конвертация в numpy array
            samples = np.array(audio.get_array_of_samples())

            # Mono → Stereo (ReSpeaker требует 2 канала)
            if audio.channels == 1:
                samples = np.column_stack((samples, samples))
            elif audio.channels == 2:
                samples = samples.reshape((-1, 2))

            # Нормализация float32
            samples = samples.astype(np.float32) / 32768.0

            # Воспроизведение через менеджер (защита от ALSA конфликтов)
            success = self.playback_manager.play_audio(
                audio_data=samples,
                sample_rate=16000,
                device_index=self.device_index,
                blocking=True,  # Блокирующее воспроизведение для звуков
                timeout=3.0,  # Меньший timeout для звуковых эффектов
                node_name="sound_node",
            )

            if self.aborted(request_id):
                # стоп оборвал sd.play: цикл play_audio вышел как успех, но звук не доиграл
                self.get_logger().info(f"⏹️ Оборвано: {sound_name}")
                outcome, reason = SoundEvent.KIND_SKIPPED, "cancelled"
            elif not success:
                self.get_logger().warning(f"⚠️  Аудио устройство занято, пропуск {sound_name}")
                outcome, reason = SoundEvent.KIND_SKIPPED, SKIP_BUSY
            elif clip_outcome(self._answer_stop, generation, True) == "stopped":
                self.get_logger().info(f"🔇 Оборван: {sound_name}")
                outcome, reason = SoundEvent.KIND_SKIPPED, "stopped"
            else:
                self.get_logger().info(f"✅ Завершено: {sound_name}")

            # Cleanup для устранения белого шума после воспроизведения
            self.cleanup_playback_noise()

        except Exception as e:
            self.get_logger().error(f"❌ Ошибка воспроизведения {sound_name}: {e}")
            outcome, reason = SoundEvent.KIND_SKIPPED, SKIP_ERROR

        finally:
            self.publish_sound_event(request_id, outcome, sound_name, reason)
            self.publish_state("ready")
            self.release_channel()

    def cleanup_playback_noise(self):
        """
        Устранение белого шума после воспроизведения звука.

        Проблема: После воспроизведения через ReSpeaker (USB Audio Class 1.0)
        возникает постоянный белый шум из-за активного playback channel.

        Решение:
        1. Properly close sounddevice stream
        2. Flush audio buffers
        3. Small delay для стабилизации USB audio interface
        """
        try:
            # 1. Ensure sounddevice is fully stopped
            sd.stop()

            # 2. Small delay to let USB audio interface stabilize
            # ReSpeaker USB Audio Class 1.0 requires time to properly close playback path
            time.sleep(0.1)

            # 3. Log cleanup completion
            self.get_logger().debug("🧹 Playback noise cleanup completed")

        except Exception as e:
            self.get_logger().warning(f"⚠️ Noise cleanup failed: {e}")

    def trigger_animation(self, trigger: str):
        """Триггер соответствующей анимации."""
        # Маппинг звуков на анимации (расширенный для новых звуков)
        animation_map = {
            # Legacy names
            "thinking": "thinking",
            "surprise": "surprise",
            "confused": "confused",
            "angry": "angry",
            "angry_1": "angry",
            "error": "error",
            "cute": "happy",
            "very_cute": "very_happy",
            "talk": "talking",
            "talk_1": "talking",
            "talk_2": "talking",
            "talk_3": "talking",
            "talk_4": "talking",
            # BASE robot emotional sounds
            "robot_thinking": "thinking",
            "robot_surprise": "surprise",
            "robot_confused": "confused",
            "robot_confused_alt": "confused",
            "robot_angry": "angry",
            "robot_error": "error",
            "robot_cute": "happy",
            "robot_very_cute": "very_happy",
            "robot_happy": "happy",
            "robot_sigh": "sad",
            "robot_concerned": "confused",
            "robot_affirm": None,  # No animation for affirmation
            "robot_confirm": None,  # No animation for confirmation
            "robot_talk_1": "talking",
            "robot_talk_2": "talking",
            "robot_talk_3": "talking",
            "robot_talk_4": "talking",
            # Drip sounds - no specific animation
            "robot_drip_a1": None,
            "robot_drip_d4": None,
            "robot_drip_d5": None,
            "robot_drip_e4": None,
            # UI sounds - no animations
            "ui_activate": None,
            "ui_bell": None,
            "ui_button": None,
            "ui_chime": None,
            "ui_confirm": None,
            "ui_dot": None,
            "ui_menu_click": None,
            "ui_note_e": None,
            "ui_notification": None,
            "ui_radio_start": None,
            "ui_random": None,
            "ui_roger": None,
            # Robot special effects
            "robot_glitch": "error",
            "robot_alert": "error",
            "robot_power_up": "thinking",
            "robot_bubbles": None,
            "robot_fantasy": None,
            "robot_flyby": None,
            "robot_impact": None,
            "robot_liquid": None,
            "robot_loop": "thinking",
            "robot_stinger": None,
            "robot_stun": None,
            "robot_talk_beep_1": "talking",
            "robot_talk_beep_2": "talking",
            "robot_terminal": "thinking",
            "robot_whoosh": None,
            "robot_work_1": "thinking",
            "robot_work_2": "thinking",
            "robot_work_3": "thinking",
        }

        animation = animation_map.get(trigger, trigger)

        # Skip animation trigger if explicitly set to None
        if animation is None:
            return

        try:
            msg = String()
            msg.data = animation
            self.animation_pub.publish(msg)
            self.get_logger().debug(f"🎬 Триггер анимации: {animation}")
        except Exception as e:
            self.get_logger().warning(f"⚠️ Ошибка триггера анимации: {e}")

    def publish_state(self, state: str):
        """Публикация состояния ноды."""
        msg = String()
        msg.data = state
        self.state_pub.publish(msg)

    def parameters_callback(self, params):
        """Callback для изменения параметров во время работы."""
        from rcl_interfaces.msg import SetParametersResult

        for param in params:
            if param.name == "volume_db":
                old_volume = self.volume_db
                self.volume_db = param.value
                self.get_logger().info(f"🔊 Громкость звуков изменена: {old_volume:.1f} → {self.volume_db:.1f} dB")
                # Перезагружаем звуки с новой громкостью
                self.load_sounds()

        return SetParametersResult(successful=True)


def main(args=None):
    rclpy.init(args=args)
    node = SoundNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)  # обработчик SIGINT мог закрыть контекст сам - без RCLError и «exit code 1» (ros_exit)


if __name__ == "__main__":
    main()
