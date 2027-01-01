"""
tools - Коллекция MCP инструментов для Rob Box

Категории инструментов:
- navigation: Навигация и движение робота
- system: Управление системой (громкость, TTS и т.д.)
- perception: Запрос данных восприятия
- mapping: Управление картографированием (RTABMap)
- animation: Управление LED анимациями
- sound: Управление звуковыми эффектами
- dialogue: Управление диалогом (TTS, STT)
- memory: Долгосрочная память (VoiceMemory + Ollama embeddings)
- music: Управление музыкой в реальном времени через Renardo
"""

from .animation import *
from .approach import ApproachPersonTool  # #6035: подъехать к человеку в кадре
from .camera_photo import CameraPhotoTool  # «пришли фото»: живой снимок с камеры - в чат
from .find_person import FindPersonTool  # найти человека по журналу встреч (#6146)
from .observe import ObserveTool  # #6158: «понаблюдай» - вопрос по серии кадров
from .follow import FollowPersonTool  # #6036: ехать за человеком
from .follow_object import FollowObjectTool  # #6074: ехать за предметом
from .face_group import FaceGroupTool  # #6270: повернуться к людям рядом (гид)
from .map_item_name import RenameMapItemTool  # #4369: назвать предмет карты словом человека
from .map_item_photo import MapItemPhotoTool  # #4369: снимок предмета карты - в чат
from .map_item_trip import GoToMapItemTool  # #4369: подъехать к предмету карты
from .find_sound import FindSoundTool  # «найди, где пищит»
from .go_where_pointed import GoWherePointedTool  # «поезжай туда» - и рука
from .look_where_pointed import LookWherePointedTool  # «посмотри туда» - и она же
from .hear_around import HearAroundTool  # «что ты слышишь?»
from .count_squats import CountSquatsTool  # «посчитай приседания»
from .map_items import MapItemsTool  # #4369: что стоит на карте и где
from .chimera import ChimeraPerformTool  # ADR-0175 §2.1: mcp_server импортирует из .tools
from .dialogue import *
from .mapping import *
from .memory import *
from .navigation import *
from .people import *  # #4469: пульт Telegram по лицам (people_list, person_photo, name_person)
from .perception import *
from .power import PowerOffTool  # «робот, выключайся»: погасить платы чисто
from .patrol import PatrolTool  # «обойди дом, проверь окна и свет»
from .read_text import ReadTextTool  # «что тут написано?» - надписи перед роботом
from .ros_admin import *  # #4516: чтение ROS-графа и VESC для пульта TG и ТАРС (operator.admin)
from .say import *  # AV-21: operator-agent minimal TTS (no emotion/animation)
from .later import LaterTool  # ADR-0182: дела на потом - таймер, напоминание, отложенная просьба
from .personality_task import PersonalityTaskTool  # #5917: задание личности от ТАРС
from .sound import *
from .system import *  # includes GetCurrentTimeTool, SetVolumeTool, etc.

try:
    # music.py тянет rob_box_music и движок v2 (engine/), которые доступны
    # только в CI-сборке (colcon). В локальной dev-среде модуль может
    # падать на импорте — тогда отдаём урезанный каталог без music-тулов.
    from .music import *
except (ImportError, ModuleNotFoundError):
    pass
from .music_material import *  # #3227: add_music_material (без зависимости от music.py)
from .operator_admin import *  # ADR-0051 §6: operator.admin slice (ТАРС diagnostics)
from .web_search import *

__all__ = [
    # Navigation tools
    "NavigateToWaypointTool",
    "NavigateToCoordinatesTool",
    "MoveDirectionTool",
    "StopNavigationTool",
    "ListWaypointsTool",
    "SaveWaypointTool",
    "DeleteWaypointTool",
    "ClearWaypointsTool",
    "GetCurrentPoseTool",
    "ApproachPersonTool",  # #6035
    "FindPersonTool",  # журнал встреч (#6146)
    "ObserveTool",  # #6158
    "ReadTextTool",  # «что тут написано?»
    "HearAroundTool",  # «что ты слышишь?»
    "FindSoundTool",  # «найди, где пищит»
    "GoWherePointedTool",  # «поезжай туда» - и рука
    "LookWherePointedTool",  # «посмотри туда» - и она же
    "CountSquatsTool",  # «посчитай приседания»
    "PatrolTool",  # «обойди дом»
    "FollowPersonTool",  # #6036
    "FollowObjectTool",  # #6074
    "FaceGroupTool",  # #6270
    "GoToMapItemTool",  # #4369
    "MapItemPhotoTool",  # #4369
    "MapItemsTool",  # #4369
    "RenameMapItemTool",  # #4369
    # System tools
    "SetVolumeTool",
    "SetPitchTool",
    "SetSpeedTool",
    "GetRobotStatusTool",
    "GetCurrentTimeTool",
    "PowerOffTool",  # «робот, выключайся»
    # Perception tools
    "CameraPhotoTool",  # «пришли фото»
    "GetPerceptionContextTool",
    "GetBatteryLevelTool",
    # Mapping tools
    "StartMappingTool",
    "ContinueMappingTool",
    "FinishMappingTool",
    "OptimizeMapTool",
    "LoadMapTool",
    "ListMapsTool",
    "DeleteMapTool",
    # Animation tools
    "PlayAnimationTool",
    # Sound tools
    "PlaySoundTool",
    "GetSoundInfoTool",
    "ChimeraPerformTool",  # ADR-0175 §2.1: вызов, речь, пение и игра Химерой
    # Dialogue tools
    "SpeakTextTool",
    "ListenForResponseTool",
    "SetVoiceTool",
    # AV-21: minimal operator-voice TTS (каркас; полная интеграция — AV-27)
    "SayTool",
    "SayAloudTool",  # PR-12b: озвучка из чата Telegram с итогом по SpeechEvent
    "PersonalityTaskTool",  # #5917: задание личности от ТАРС (вопрос-подтверждение кодом)
    "LaterTool",  # ADR-0182
    # #4469: пульт Telegram по лицам (срез telegram)
    "PeopleListTool",
    "PersonPhotoTool",
    "NamePersonTool",
    "FindSimilarTool",
    "MergePeopleTool",
    # Memory tools
    "MemorySaveTool",
    "MemoryForgetTool",
    "MemorySearchTool",
    "MemoryContextTool",
    # Music tools
    "StopMusicTool",
    "GetMusicStateTool",
    "SearchMelodyTool",
    "AddMusicMaterialTool",
    # FAQ / Event tools
    "FaqSearchTool",
    # Web search tools (issue #1101)
    "SearchWebTool",
    # Operator admin tools (ADR-0051 §6 — operator.admin slice)
    "Ros2NodeStatusTool",
    "ReadLogsTool",
    "ContainerStatusTool",
    # панель метрик TARS 2 (operator.admin, ADR-0085): данные достаёт супервизор
    "ShowMetricsTool",
    # #4516: чтение ROS-графа (ros_list, topic_echo, topic_stats) и VESC из ROS
    "RosListTool",
    "TopicEchoTool",
    "TopicStatsTool",
    "TopicPublishTool",  # #4516 шаг 2а: публикация с предохранителем
    "VescTelemetryTool",
]
