# rob_box_mcp_tools

MCP-подобная система инструментов для интеграции LLM с Rob Box роботом.

## 📋 Описание

Этот пакет предоставляет архитектуру для создания и управления инструментами (tools), которые может вызывать LLM (Large Language Model) для управления роботом. Система основана на концепции Model Context Protocol (MCP) и интегрируется с OpenAI Tool Calls format API.

## 🏗️ Архитектура

```
┌─────────────┐
│  Dialogue   │ ← Пользователь (голос)
│    Node     │
└──────┬──────┘
       │ tools parameter
       ▼
┌─────────────┐     tool_calls     ┌─────────────┐
│  LLM API    │ ─────────────────→ │  LLM Tool   │
│ (DeepSeek/  │                     │   Adapter   │
│  Qwen/etc)  │                     │             │
└─────────────┘                     └──────┬──────┘
                                           │ /mcp/execute
                                           ▼
                                    ┌─────────────┐
                                    │ MCP Server  │
                                    │  (Registry) │
                                    └──────┬──────┘
                                           │
                     ┌─────────────────────┼─────────────────────┐
                     ▼                     ▼                     ▼
              ┌────────────┐        ┌────────────┐       ┌────────────┐
              │ Navigation │        │   System   │       │ Perception │
              │   Tools    │        │   Tools    │       │   Tools    │
              └────────────┘        └────────────┘       └────────────┘
                     │                     │                     │
                     ▼                     ▼                     ▼
              ┌────────────────────────────────────────────────────┐
              │              ROS 2 Topics / Services               │
              └────────────────────────────────────────────────────┘
```

## 🛠️ Доступные инструменты

### Navigation (Навигация)
- `navigate_to_waypoint` - Навигация к именованной точке
- `move_direction` - Движение в направлении (вперёд/назад/влево/вправо)
- `stop_navigation` - Остановка движения
- `list_waypoints` - Получить список доступных точек
- `hear_around` - Что слышно вокруг, с какой стороны и насколько громко («что ты слышишь?», «откуда звук?»)
- `find_sound` - Найти источник звука: прислушаться, отъехать, прислушаться ещё и подъехать («найди, где пищит»)
- `go_where_pointed` - Поехать туда, куда человек показывает рукой: к предмету, к точке или на место на полу («поезжай туда»)
- `look_where_pointed` - Повернуться туда, куда человек показывает рукой, и сказать, что там («посмотри туда», «что это вон там?»)
- `map_items` - Что стоит на карте и где: мебель и техника, которые робот видел, с приметами и кличками; и где на обходе попалась вещь, которую носят
- `go_to_map_item` - Подъехать к предмету карты и встать к нему лицом
- `rename_map_item` - Дать предмету карты кличку, которую назвал человек

### System (Управление системой)
- `set_volume` - Установить громкость TTS
- `set_pitch` - Установить высоту голоса
- `set_speed` - Установить скорость речи
- `get_robot_status` - Получить статус робота
- `power_off` - Выключить робота: спросить, попрощаться и погасить платы

### Perception (Восприятие)
- `get_perception_context` - Получить контекст восприятия
- `get_battery_level` - Получить уровень заряда батареи
- `count_squats` - Посчитать вслух приседания человека перед камерой и подсказать, что поправить

### Mapping (Картографирование)
- `start_mapping` - Начать новое картографирование
- `continue_mapping` - Продолжить картографирование
- `finish_mapping` - Завершить картографирование

### Animation (Анимация)
- `play_animation` - Запустить LED анимацию с указанной длительностью (2-30 сек)

### Sound (Звуковые эффекты)
- `play_sound` - Воспроизвести звуковой эффект

### Dialogue (Диалог)
- `speak_text` - Произнести текст через TTS
- `listen_for_response` - Ожидать голосовой ответ пользователя

### Memory (Память)
- `memory_save` - Сохранить факт в долгосрочную память
- `memory_forget` - Стереть записанное о собеседнике: одну запись, все или его самого - имя, голос, лицо (после «да,
  забудь»; ADR-0123 §11.1)
- `memory_search` - Поиск в памяти по запросу
- `memory_context` - Получить полный контекст памяти

### Music (Музыка / SuperCollider)
- `request_music` - Поставить трек или пьесу (движок v2, код решает ноты)
- `dj_set` - Диджей-сет на тему
- `stop_music` - Выключить всю музыку
- `get_music_state` - Что сейчас играет (фраза от кода)
- `set_music_volume` - Громкость музыки (мастер-фейдер)

## 🚀 Использование

### Запуск MCP Server

```bash
ros2 run rob_box_mcp_tools mcp_server
```

MCP Server автоматически:
1. Регистрирует все доступные инструменты и пишет их имена в журнал
2. Слушает запросы на выполнение в `/mcp/execute`
3. Публикует результаты в `/mcp/result`

### Интеграция с dialog_node

Схемы инструментов LLM берёт **не из топика**, а из общего каталога
`rob_box_core.tool_catalog`. Каталог генерируется из самих классов
`MCPTool` (`python tools/gen_tool_catalog.py`), поэтому объявление тула
ровно одно — рядом с его `execute()`.

```python
from rob_box_core.tool_catalog import llm_visible_tools

tools = [entry.to_openai_tool() for entry in llm_visible_tools()]
```

`dialog_node` делает это через
`rob_box_harness.core.tool_registry.ToolRegistry`, а вызовы отправляет в
`/mcp/execute` через `LLMToolCallAdapter`:

```python
from rob_box_mcp_tools.llm_adapter import LLMToolCallAdapter

self.mcp_adapter = LLMToolCallAdapter(self)
```

Каталог с тем, что зарегистрировано на сервере, сверяет тест
`test_tool_catalog_sync.py`.

> ⚠️ Раньше сервер рассылал схемы топиком `/mcp/tools`, а у harness были
> свои. Так делать нельзя: два независимых
> объявления одного контракта разъехались — у `navigate_to_waypoint`
> разошлись даже имена параметров, и навигация по вейпоинтам перестала
> работать. Единственный источник — класс инструмента.

## 📦 Структура пакета

```
rob_box_mcp_tools/
├── rob_box_mcp_tools/
│   ├── __init__.py
│   ├── base.py                 # Базовые классы (MCPTool, MCPToolResult)
│   ├── registry.py             # Реестр инструментов
│   ├── mcp_server.py           # Главная ROS 2 нода
│   ├── llm_adapter.py     # Адаптер для LLM API (OpenAI-compatible)
│   └── tools/
│       ├── __init__.py
│       ├── navigation.py       # Инструменты навигации
│       ├── system.py           # Системные инструменты
│       ├── perception.py       # Инструменты восприятия
│       ├── mapping.py          # Картографирование
│       ├── animation.py        # LED анимации
│       └── sound.py            # Звуковые эффекты
├── package.xml
├── setup.py
└── README.md
```

## 🔧 Создание своего инструмента

```python
from rob_box_mcp_tools.base import MCPTool, MCPToolParameter, MCPToolResult
from typing import List

class MyCustomTool(MCPTool):
    """Описание вашего инструмента"""
    
    @property
    def name(self) -> str:
        return "my_custom_tool"
    
    @property
    def description(self) -> str:
        return "Описание для LLM (на русском)"
    
    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="param1",
                type="string",
                description="Описание параметра",
                required=True,
                enum=["option1", "option2"]  # Опционально
            )
        ]
    
    def execute(self, param1: str) -> MCPToolResult:
        """Выполнить инструмент"""
        self.log_info(f"Выполнение с param1={param1}")
        
        # Ваша логика здесь
        # ...
        
        return MCPToolResult(
            success=True,
            data={"result": "something"},
            message="Успешно выполнено"
        )
```

Затем зарегистрируйте в `mcp_server.py`:
```python
self.registry.register(MyCustomTool(self))
```

## 📝 ROS 2 Topics

### Публикуемые MCP Server:
- `/mcp/result` (String) - JSON результаты выполнения

### Принимаемые MCP Server:
- `/mcp/execute` (String) - JSON запросы на выполнение инструментов
- `/dialog/intent` (Intent) - «стой» (`stop_motion`) кончает идущие тулы движения (`motion_calls.py`)

Формат запроса:
```json
{
    "tool_name": "navigate_to_waypoint",
    "parameters": {
        "waypoint": "кухня"
    },
    "request_id": "optional_uuid"
}
```

Тул движения (ставит цель Nav2: `navigate_to_*`, `go_to_map_item`, `move_direction`, `approach_person`, `find_person`,
`follow_*`) от скрипта (подпись `harness`: стенд HIL, e2e, живые проверки) при живой поездке голоса, ТАРС или агента
Telegram получает отказ `data.reason = "motion_busy"` (кто едет и сколько) — чтобы скрипт не снял чужую цель (запись
шлема 18.12.2026, `motion_owner.py`). Осознанный перехват — `"takeover": true` на верхнем уровне запроса;
`stop_navigation` проходит всегда.

Начатый тул движения кончается целиком, а не одной своей целью (#7025, `motion_calls.py`):

- «стой» или `stop_navigation` - исход `canceled`; если тул сам кончился бы иначе, прежний вид - в `data.stopped_from`;
- новый тул движения в миг, когда берёт руль, вытесняет начатые раньше - исход `preempted`, `data.preempted_by`.

Поэтому поиск человека, который стоял и смотрел, не едет к следующему месту ни после «стой», ни поверх новой команды.

Формат ответа:
```json
{
    "tool_name": "navigate_to_waypoint",
    "request_id": "same_uuid",
    "result": {
        "success": true,
        "data": {"waypoint": "кухня", "coordinates": {...}},
        "message": "Иду к точке кухня"
    }
}
```

## 🧪 Тестирование

### Проверка доступных инструментов:
```bash
docker logs voice-assistant 2>&1 | grep 'Инструменты:' | tail -1
```

### Ручное выполнение инструмента:
```bash
ros2 topic pub --once /mcp/execute std_msgs/String \
  'data: "{\"tool_name\": \"list_waypoints\", \"parameters\": {}}"'

# Смотрим результат:
ros2 topic echo /mcp/result --once
```

## 🔗 Связанные компоненты

- `rob_box_voice` - Голосовой ассистент (dialog_node, command_node)
- `rob_box_perception` - Система восприятия (context_aggregator, reflection_node)
- `nav2` - Навигационный стек
- `rtabmap` - SLAM и картографирование

## 📚 Ссылки

- [OpenAI Tool Calls format Documentation](https://api-docs.deepseek.com/guides/tool_calls)
- [Model Context Protocol (MCP)](https://modelcontextprotocol.io/)
- [Rob Box Project Documentation](../../docs/)

## 📄 Лицензия

MIT
