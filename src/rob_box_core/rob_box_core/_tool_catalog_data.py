"""Dialogue tool catalog — GENERATED, do not edit by hand.

Source of truth: the ``MCPTool`` subclasses in
``src/rob_box_mcp_tools/rob_box_mcp_tools/tools/*.py``.

Regenerate with::

    python tools/gen_tool_catalog.py

``test_tool_catalog_is_current`` fails the build when this file drifts from
the tool classes, which is what keeps the LLM-facing catalog and the
executable tools from disagreeing (they did, for a long time — see the
generator's module docstring).

Consumers: ``rob_box_core.tool_catalog`` (typed access) and, through it,
``rob_box_harness.core.tool_registry`` — neither may import ROS2, which is
why this is checked-in data rather than an import-time reflection.
"""

from __future__ import annotations

from typing import Any

#: One entry per ``MCPTool`` subclass, sorted by name. ``signature`` mirrors
#: what ``execute()`` accepts so the catalog can be verified against the
#: code that runs it.
TOOL_CATALOG_DATA: tuple[dict[str, Any], ...] = (   {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': 'inproc:melody_library',
        'name': 'add_music_material',
        'description': 'Принять музыкальный материал, который человек ПРИСЛАЛ в '
                       'сообщении (RTTTL-строка, Strudel/Tidal-код '
                       'note("...")/n("..."), или список нот «e4 g4 b4 c5»), и '
                       'сохранить его в библиотеку мелодий. Возвращает name — им '
                       'играется хук: compose_music(style="club", name=<name>). '
                       'Передай text ДОСЛОВНО как прислал человек. Если не распознал — '
                       'вернёт честную ошибку: скажи об этом и не выдумывай ноты.',
        'parameters': {   'type': 'object',
                          'properties': {   'text': {   'type': 'string',
                                                        'description': 'Текст '
                                                                       'сообщения с '
                                                                       'материалом '
                                                                       'дословно (код, '
                                                                       'RTTTL или '
                                                                       'ноты).'},
                                            'title': {   'type': 'string',
                                                         'description': 'Название '
                                                                        'материала '
                                                                        '(необязательно; '
                                                                        'иначе из '
                                                                        'комментария в '
                                                                        'коде).'}},
                          'required': ['text'],
                          'additionalProperties': False},
        'signature': {   'params': ['text', 'title'],
                         'required': ['text'],
                         'accepts_kwargs': False},
        'skill': ('composer', 'dj')},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'long',
        'event_source': 'action:/navigate_to_pose',
        'name': 'approach_person',
        'description': 'Подъехать к человеку, которого робот видит передней камерой, и '
                       'встать к нему лицом. Звать на «подъедь ко мне», «подъезжай к '
                       'человеку», «подойди к Маше». name - имя или кличка знакомого '
                       'человека; «ко мне», «к человеку», «к нему» - без имени: тогда '
                       'ближайший в кадре. Человека не видно - тул так и скажет, сам '
                       'не ищет.',
        'parameters': {   'type': 'object',
                          'properties': {   'name': {   'type': 'string',
                                                        'description': 'Имя или кличка '
                                                                       'знакомого '
                                                                       'человека в '
                                                                       'именительном '
                                                                       'падеже '
                                                                       '(«Маша», а не '
                                                                       '«Маше»). Пусто '
                                                                       '- ближайший '
                                                                       'человек в '
                                                                       'кадре.',
                                                        'default': ''},
                                            'distance': {   'type': 'number',
                                                            'description': 'На каком '
                                                                           'расстоянии '
                                                                           'от '
                                                                           'человека '
                                                                           'остановиться, '
                                                                           'м (по '
                                                                           'умолчанию '
                                                                           '1.2).',
                                                            'default': 1.2,
                                                            'minimum': 0.9,
                                                            'maximum': 3.0}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {   'params': ['name', 'distance'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ('navigation',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'long',
        'event_source': 'inproc:chimera-host',
        'name': 'chimera_perform',
        'description': 'Разовое выступление Химерой. action берётся из поставки: '
                       'сейчас это call — короткий вызов существа, creature и call из '
                       'того же списка. Речь, пение, игра по названию эта поставка не '
                       'обещает и в список действий не входит. «Сказал» — только после '
                       'конца проигрывания, не после старта. Произвольный русский '
                       'текст не поддержан.',
        'parameters': {   'type': 'object',
                          'properties': {   'action': {   'type': 'string',
                                                          'description': 'Что сделать '
                                                                         'Химерой',
                                                          'enum': ['call']},
                                            'creature': {   'type': 'string',
                                                            'description': 'Существо '
                                                                           'для '
                                                                           'action=call',
                                                            'enum': [   'птица',
                                                                        'тюлень',
                                                                        'слон',
                                                                        'аллигатор',
                                                                        'битбокс']},
                                            'call': {   'type': 'string',
                                                        'description': 'Вызов существа '
                                                                       'для '
                                                                       'action=call. '
                                                                       'Пары существо '
                                                                       '— вызовы: '
                                                                       'птица — щебет, '
                                                                       'жужжание; '
                                                                       'тюлень — писк; '
                                                                       'слон — писк; '
                                                                       'аллигатор — '
                                                                       'рык; битбокс — '
                                                                       'бутсы и кошки, '
                                                                       'качающий, '
                                                                       'быстрый',
                                                        'enum': [   'щебет',
                                                                    'писк',
                                                                    'рык',
                                                                    'жужжание',
                                                                    'бутсы и кошки',
                                                                    'качающий',
                                                                    'быстрый']},
                                            'phrase_id': {   'type': 'string',
                                                             'description': 'Id '
                                                                            'подготовленной '
                                                                            'фразы для '
                                                                            'action=speak'},
                                            'timbre': {   'type': 'string',
                                                          'description': 'Человеческий '
                                                                         'тембр речи '
                                                                         'или пения',
                                                          'enum': [   'male',
                                                                      'female',
                                                                      'child']},
                                            'title': {   'type': 'string',
                                                         'description': 'Название '
                                                                        'пьесы для '
                                                                        'sing или '
                                                                        'play'},
                                            'syllables': {   'type': 'string',
                                                             'description': 'Слоги '
                                                                            'пения; '
                                                                            'без них '
                                                                            'sing поёт '
                                                                            'вокализ'}},
                          'required': ['action'],
                          'additionalProperties': False},
        'signature': {   'params': [   'action',
                                       'creature',
                                       'call',
                                       'phrase_id',
                                       'timbre',
                                       'title',
                                       'syllables'],
                         'required': ['action'],
                         'accepts_kwargs': False},
        'skill': ('expression',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'instant',
        'event_source': 'inproc:waypoint_store',
        'name': 'clear_waypoints',
        'description': 'Удалить ВСЕ сохранённые точки на текущей карте. Используй '
                       "когда пользователь говорит 'очисти все точки', 'удали все "
                       "точки'.",
        'parameters': {   'type': 'object',
                          'properties': {},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': False},
        'skill': ('navigation',)},
    {   'llm_visible': False,
        'operator_visible': True,
        'read_only': True,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'container_status',
        'telegram_visible': True,
        'description': 'Получить статус контейнеров (restart-count, CPU, RAM, uptime) '
                       'через Prometheus/cAdvisor. Используй когда нужно проверить '
                       "здоровье контейнеров ('покажи состояние voice-assistant').",
        'parameters': {   'type': 'object',
                          'properties': {   'name': {   'type': 'string',
                                                        'description': 'Имя (или '
                                                                       'подстрока '
                                                                       'имени) '
                                                                       'контейнера. '
                                                                       'Пусто — все '
                                                                       'контейнеры.'}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': ['name'], 'required': [], 'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': 'srv:/rtabmap/rtabmap/set_mode_mapping',
        'name': 'continue_mapping',
        'description': 'Продолжить картографирование территории (режим SLAM). '
                       'Используй для добавления новых областей к карте.',
        'parameters': {   'type': 'object',
                          'properties': {},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': False},
        'skill': ('mapping',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'instant',
        'event_source': 'inproc:waypoint_store',
        'name': 'delete_map',
        'description': 'Забыть (удалить) карту по имени: «удали карту офис», «забудь '
                       'карту». Карту, что загружена сейчас, удалить нельзя — сначала '
                       'загрузи или запиши другую.',
        'parameters': {   'type': 'object',
                          'properties': {   'map_name': {   'type': 'string',
                                                            'description': 'Название '
                                                                           'карты, '
                                                                           'которую '
                                                                           'забыть'}},
                          'required': ['map_name'],
                          'additionalProperties': False},
        'signature': {'params': ['map_name'], 'required': [], 'accepts_kwargs': False},
        'skill': ('mapping',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'instant',
        'event_source': 'inproc:waypoint_store',
        'name': 'delete_waypoint',
        'description': 'Удалить сохранённую точку по имени. Используй когда '
                       "пользователь говорит 'удали зал', 'забудь кухню'.",
        'parameters': {   'type': 'object',
                          'properties': {   'name': {   'type': 'string',
                                                        'description': 'Название точки '
                                                                       'для удаления'}},
                          'required': ['name'],
                          'additionalProperties': False},
        'signature': {   'params': ['name'],
                         'required': ['name'],
                         'accepts_kwargs': False},
        'skill': ('navigation',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '/voice/music/event',
        'name': 'dj_set',
        'description': 'Диджей-сет: action=start — начать сет на тему theme (треки, '
                       'переходы и темп решает код), tracks — сколько треков, только '
                       'если человек назвал число (без числа длину решает код); '
                       'action=stop — закончить сет и выключить музыку. Об успехе '
                       'робот скажет сам, когда музыка реально заиграет; ok=false — '
                       'музыка не заиграла.',
        'parameters': {   'type': 'object',
                          'properties': {   'action': {   'type': 'string',
                                                          'description': 'start — '
                                                                         'начать сет, '
                                                                         'stop — '
                                                                         'закончить',
                                                          'enum': ['start', 'stop']},
                                            'theme': {   'type': 'string',
                                                         'description': 'Тема сета '
                                                                        'словами '
                                                                        'человека '
                                                                        '(например '
                                                                        '«космос»)'},
                                            'persona': {   'type': 'string',
                                                           'description': 'Имя диджея '
                                                                          'для реплик'},
                                            'style': {   'type': 'string',
                                                         'description': 'Стиль сета '
                                                                        '(один на весь '
                                                                        'сет); auto — '
                                                                        'по словам '
                                                                        'темы, иначе '
                                                                        'клубный',
                                                         'enum': [   'auto',
                                                                     'club',
                                                                     'rave',
                                                                     'synthwave',
                                                                     'chiptune',
                                                                     'breaks',
                                                                     'dnb',
                                                                     'lofi',
                                                                     'rock',
                                                                     'jazz']},
                                            'tracks': {   'type': 'integer',
                                                          'description': 'Сколько '
                                                                         'треков в '
                                                                         'сете — '
                                                                         'только если '
                                                                         'человек '
                                                                         'назвал число',
                                                          'minimum': 1,
                                                          'maximum': 60},
                                            'styles': {   'type': 'array',
                                                          'description': 'Стили по '
                                                                         'трекам, если '
                                                                         'человек '
                                                                         'назвал '
                                                                         'несколько, — '
                                                                         'по порядку '
                                                                         'его слов',
                                                          'items': {   'type': 'string',
                                                                       'description': 'стиль '
                                                                                      'трека',
                                                                       'enum': [   'club',
                                                                                   'rave',
                                                                                   'synthwave',
                                                                                   'chiptune',
                                                                                   'breaks',
                                                                                   'dnb',
                                                                                   'lofi',
                                                                                   'jazz',
                                                                                   'rock',
                                                                                   'grunge',
                                                                                   'metal',
                                                                                   'blues',
                                                                                   'chanson',
                                                                                   'orchestral',
                                                                                   'acoustic']}},
                                            'minutes': {   'type': 'integer',
                                                           'description': 'Сколько '
                                                                          'минут '
                                                                          'музыки — '
                                                                          'только если '
                                                                          'человек '
                                                                          'назвал '
                                                                          'время',
                                                           'minimum': 1,
                                                           'maximum': 180}},
                          'required': ['action'],
                          'additionalProperties': False},
        'signature': {   'params': [   'action',
                                       'theme',
                                       'persona',
                                       'style',
                                       'tracks',
                                       'styles',
                                       'minutes',
                                       'heard_tracks',
                                       'turn_id',
                                       'heard_text'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ('dj',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': 'inproc:player_owner',
        'name': 'edit_music',
        'description': 'Поменять ИГРАЮЩУЮ музыку на ходу, не заказывая новую: '
                       'быстрее/медленнее, тяжелее (металличнее), мрачнее, светлее, '
                       'мягче, больше или меньше баса, «играй дальше в том же духе». '
                       'Свой бит и бит выступления меняются на ближайшем такте, '
                       'выступление не прерывается; готовую запись так не изменить — '
                       'тул честно скажет, что может. Что сказать, вернёт тул.',
        'parameters': {   'type': 'object',
                          'properties': {   'change': {   'type': 'string',
                                                          'description': 'Что '
                                                                         'поменять, '
                                                                         'если человек '
                                                                         'сказал это '
                                                                         'не прямыми '
                                                                         'словами',
                                                          'enum': [   'faster',
                                                                      'slower',
                                                                      'heavier',
                                                                      'darker',
                                                                      'brighter',
                                                                      'softer',
                                                                      'other_timbre',
                                                                      'more_bass',
                                                                      'less_bass',
                                                                      'develop']}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {   'params': ['change', 'turn_id', 'heard_text'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ('composer', 'dj')},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '',
        'name': 'estimate_tts_duration',
        'description': 'Оценить длительность TTS-озвучки для заданного текста в '
                       'секундах. Используется для планирования аранжировки музыки под '
                       'длительность рэпа/стиха. Возвращает estimate_sec (float) — '
                       'примерное время звучания с учётом chipmunk-ускорения.',
        'parameters': {   'type': 'object',
                          'properties': {   'text': {   'type': 'string',
                                                        'description': 'Текст для '
                                                                       'оценки '
                                                                       'длительности '
                                                                       'озвучки.'},
                                            'chars_per_second': {   'type': 'number',
                                                                    'description': 'Скорость '
                                                                                   'озвучки '
                                                                                   '(символов/сек). '
                                                                                   'По '
                                                                                   'умолчанию '
                                                                                   '30 '
                                                                                   '— '
                                                                                   'калиброванное '
                                                                                   'значение '
                                                                                   'для '
                                                                                   'русского '
                                                                                   'TTS '
                                                                                   'с '
                                                                                   'chipmunk '
                                                                                   '2x.'}},
                          'required': ['text'],
                          'additionalProperties': False},
        'signature': {   'params': ['text', 'chars_per_second'],
                         'required': ['text'],
                         'accepts_kwargs': False},
        'skill': ('voice-tts',)},
    {   'llm_visible': False,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'long',
        'event_source': 'action:/navigate_to_pose',
        'name': 'face_group',
        'description': 'Повернуться на месте к людям рядом - к группе гостей, к '
                       'собеседникам сзади или сбоку: робот находит людей лидаром и '
                       'разворачивается к середине группы; людей не видно - разворот '
                       'на 180°. Звать после приезда к месту экскурсии и на встрече '
                       'гостей. expected - сколько людей ждём (тогда к ближайшим). '
                       'turn=false - только посчитать людей вокруг, не поворачиваясь.',
        'parameters': {   'type': 'object',
                          'properties': {   'expected': {   'type': 'integer',
                                                            'description': 'Сколько '
                                                                           'людей ждём '
                                                                           'рядом '
                                                                           '(необязательно): '
                                                                           'повернуться '
                                                                           'к стольким '
                                                                           'ближайшим.',
                                                            'minimum': 1,
                                                            'maximum': 10},
                                            'turn': {   'type': 'boolean',
                                                        'description': 'Поворачиваться '
                                                                       '(по умолчанию '
                                                                       'да); false - '
                                                                       'только '
                                                                       'посчитать '
                                                                       'людей вокруг.',
                                                        'default': True}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {   'params': ['expected', 'turn'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': True,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '',
        'name': 'faq_search',
        'description': 'Поиск по FAQ активного мероприятия. Используй когда '
                       'пользователь спрашивает о программе, локации, поступлении, '
                       'организации или других деталях мероприятия. Возвращает '
                       'вопрос-ответные пары из загруженного FAQ-файла.',
        'parameters': {   'type': 'object',
                          'properties': {   'query': {   'type': 'string',
                                                         'description': 'Поисковый '
                                                                        'запрос — '
                                                                        'вопрос или '
                                                                        'ключевые '
                                                                        'слова о '
                                                                        'мероприятии.'},
                                            'limit': {   'type': 'integer',
                                                         'description': 'Максимальное '
                                                                        'количество '
                                                                        'результатов '
                                                                        '(по умолчанию '
                                                                        '3, максимум '
                                                                        '10).'}},
                          'required': ['query'],
                          'additionalProperties': False},
        'signature': {   'params': ['query', 'limit'],
                         'required': ['query'],
                         'accepts_kwargs': False},
        'skill': ('knowledge',)},
    {   'llm_visible': False,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'long',
        'event_source': 'action:/navigate_to_pose',
        'name': 'find_person',
        'description': 'Найти знакомого человека по имени и подъехать к нему. Звать на '
                       '«найди Максима», «где Маша?», «поищи Петра Сергеевича», '
                       '«привези меня к Ольге». Сначала смотрит в кадр; нет - едет '
                       'туда, где встречал этого человека раньше (журнал встреч), '
                       'начиная с самого вероятного места, и смотрит там. Не нашёл - '
                       'скажет, когда и где видел его последний раз. Человек уже перед '
                       'роботом («подъедь к Маше») - approach_person.',
        'parameters': {   'type': 'object',
                          'properties': {   'name': {   'type': 'string',
                                                        'description': 'Имя или кличка '
                                                                       'знакомого '
                                                                       'человека в '
                                                                       'именительном '
                                                                       'падеже '
                                                                       '(«Максим», а '
                                                                       'не '
                                                                       '«Максима»).'},
                                            'places': {   'type': 'integer',
                                                          'description': 'Сколько мест '
                                                                         'из журнала '
                                                                         'встреч '
                                                                         'объехать, '
                                                                         'самое '
                                                                         'вероятное '
                                                                         'первым (по '
                                                                         'умолчанию '
                                                                         '3).',
                                                          'default': 3,
                                                          'minimum': 1,
                                                          'maximum': 5},
                                            'distance': {   'type': 'number',
                                                            'description': 'На каком '
                                                                           'расстоянии '
                                                                           'от '
                                                                           'человека '
                                                                           'остановиться, '
                                                                           'м (по '
                                                                           'умолчанию '
                                                                           '1.2).',
                                                            'default': 1.2,
                                                            'minimum': 0.9,
                                                            'maximum': 3.0}},
                          'required': ['name'],
                          'additionalProperties': False},
        'signature': {   'params': ['name', 'places', 'distance'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': False,
        'operator_visible': False,
        'read_only': True,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': 'srv:/perception/people',
        'telegram_visible': True,
        'name': 'find_similar',
        'description': 'Найти в базе лиц записи, похожие на данное (дубли одного '
                       'человека): код сравнивает лица, ты не решаешь, кто похож. В '
                       'чат уходит ОДИН коллаж: снимки с крупными номерами 1, 2, 3…, '
                       'под каждым id и сходство; дубли с тем же именем первыми. Звать '
                       'на «найди похожих», «найди дубли 71cda108». id - 8 знаков '
                       '0-9a-f из people_list. Дальше человек пишет номера («1, 3, 5 - '
                       'да», «все, кроме 2»): склей их тулом merge_people, номера не '
                       'переводи в id сам. Коллаж отправляет код после вызова.',
        'parameters': {   'type': 'object',
                          'properties': {   'id': {   'type': 'string',
                                                      'description': 'id лица, для '
                                                                     'которого ищем '
                                                                     'дубли: 8 знаков '
                                                                     '0-9a-f.'}},
                          'required': ['id'],
                          'additionalProperties': False},
        'signature': {'params': ['id'], 'required': ['id'], 'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': 'srv:/rtabmap/rtabmap/set_mode_localization',
        'name': 'finish_mapping',
        'description': 'Завершить картографирование и перейти в режим навигации по '
                       'готовой карте (локализация). Можно указать имя карты (например '
                       "'квартира', 'офис').",
        'parameters': {   'type': 'object',
                          'properties': {   'map_name': {   'type': 'string',
                                                            'description': 'Название '
                                                                           'карты '
                                                                           '(опционально, '
                                                                           'например '
                                                                           "'квартира')"}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': ['map_name'], 'required': [], 'accepts_kwargs': False},
        'skill': ('mapping',)},
    {   'llm_visible': False,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'long',
        'event_source': 'action:/navigate_to_pose',
        'name': 'follow_object',
        'description': 'Ехать за предметом, который робот видит передней камерой (мяч, '
                       'мишка, собака…), держа дистанцию, пока не скажут «стой» или '
                       'предмет не пропадёт из кадра. Звать на «езжай за мячом», «следуй '
                       'за собакой». what - предмет словом из реплики, в любом падеже.',
        'parameters': {   'type': 'object',
                          'properties': {   'what': {   'type': 'string',
                                                        'description': 'Предмет словом '
                                                                       'из реплики, в '
                                                                       'любом падеже: '
                                                                       '«мяч», «мишку», '
                                                                       '«за собакой».'},
                                            'distance': {   'type': 'number',
                                                            'description': 'На каком '
                                                                           'расстоянии '
                                                                           'держаться '
                                                                           'за '
                                                                           'предметом, '
                                                                           'м (по '
                                                                           'умолчанию '
                                                                           '1.2).',
                                                            'default': 1.2,
                                                            'minimum': 0.9,
                                                            'maximum': 3.0}},
                          'required': ['what'],
                          'additionalProperties': False},
        'signature': {   'params': ['what', 'distance'],
                         'required': ['what'],
                         'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': False,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'long',
        'event_source': 'action:/navigate_to_pose',
        'name': 'follow_person',
        'description': 'Ехать за человеком, которого робот видит передней камерой, '
                       'держа дистанцию, пока не скажут «стой» или человек не пропадёт '
                       'из кадра. Звать на «за мной», «иди за мной», «езжай за Машей». '
                       'name - имя или кличка знакомого в именительном падеже; «за '
                       'мной» - без имени: ближайший в кадре.',
        'parameters': {   'type': 'object',
                          'properties': {   'name': {   'type': 'string',
                                                        'description': 'Имя или кличка '
                                                                       'знакомого '
                                                                       'человека в '
                                                                       'именительном '
                                                                       'падеже. Пусто '
                                                                       '- ближайший '
                                                                       'человек в '
                                                                       'кадре.',
                                                        'default': ''},
                                            'distance': {   'type': 'number',
                                                            'description': 'На каком '
                                                                           'расстоянии '
                                                                           'держаться '
                                                                           'за '
                                                                           'человеком, '
                                                                           'м (по '
                                                                           'умолчанию '
                                                                           '1.2).',
                                                            'default': 1.2,
                                                            'minimum': 0.9,
                                                            'maximum': 3.0}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {   'params': ['name', 'distance'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': False,
        'idempotent': False,
        'starts_music': True,
        'execution_type': 'fast',
        'event_source': '/voice/music/event',
        'name': 'generate_music',
        'description': 'Просьба сгенерировать музыку (Suno): kind=instrumental — без '
                       'слов, song — песня, robot_song — песня голосом робота; style — '
                       'жанр, если назван. Это просьба, а не приказ: что играть (новую '
                       'генерацию, сочинённое раньше или своё) и что сказать — решает '
                       'робот сам по словам человека; ok=false — честный отказ, его '
                       'фразу робот скажет сам. Песня про X — kind=robot_song, '
                       'theme=слова человека (не music_library); слов песни не сочиняй '
                       'и не читай через speak_text.',
        'parameters': {   'type': 'object',
                          'properties': {   'kind': {   'type': 'string',
                                                        'description': 'instrumental, '
                                                                       'song или '
                                                                       'robot_song',
                                                        'enum': [   'instrumental',
                                                                    'song',
                                                                    'robot_song']},
                                            'style': {   'type': 'string',
                                                         'description': 'Жанр, если '
                                                                        'человек его '
                                                                        'назвал',
                                                         'enum': [   '',
                                                                     'club',
                                                                     'rave',
                                                                     'synthwave',
                                                                     'chiptune',
                                                                     'breaks',
                                                                     'dnb',
                                                                     'lofi',
                                                                     'jazz',
                                                                     'rock',
                                                                     'grunge',
                                                                     'metal',
                                                                     'blues',
                                                                     'chanson',
                                                                     'orchestral',
                                                                     'acoustic']},
                                            'theme': {   'type': 'string',
                                                         'description': 'Тема словами '
                                                                        'человека'}},
                          'required': ['kind'],
                          'additionalProperties': False},
        'signature': {   'params': ['kind', 'style', 'theme', 'turn_id', 'heard_text'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ('composer', 'player')},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '',
        'name': 'get_battery_level',
        'description': 'Получить текущий уровень заряда батареи робота в процентах.',
        'parameters': {   'type': 'object',
                          'properties': {},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': False},
        'skill': ('core',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '',
        'name': 'get_current_pose',
        'description': 'Получить текущую позицию робота (x, y, theta) в системе '
                       "координат карты. Используй перед 'миссиями' чтобы запомнить "
                       "точку возврата, или когда пользователь спрашивает 'где ты?'.",
        'parameters': {   'type': 'object',
                          'properties': {},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': False},
        'skill': ('navigation',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'instant',
        'event_source': '',
        'name': 'get_current_time',
        'description': 'Получить текущее время и дату. Используй когда пользователь '
                       'спрашивает который час, какая дата, какой день недели, какое '
                       'время суток, сколько сейчас времени. Поле formatted_time уже '
                       'написано русской прописью — озвучивай его дословно, время не '
                       'выдумывай.',
        'parameters': {   'type': 'object',
                          'properties': {},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': False},
        'skill': ('core',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': True,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '',
        'name': 'get_music_state',
        'description': 'Что сейчас играет: диджей-сет (трек N из M, мелодия), трек или '
                       'пьеса (название, источник, темп, инструмент, сколько играет и '
                       'сколько осталось) или «ничего». Отвечай фразой из message.',
        'parameters': {   'type': 'object',
                          'properties': {},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': False},
        'skill': ('composer', 'dj')},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'get_perception_context',
        'description': 'Что робот сейчас видит камерой и чувствует. vision_context — '
                       'готовая фраза о кадре (лица с именем, если узнаны, силуэты, '
                       'метки AprilTag; «нет данных», если данных нет) — говори о '
                       'кадре только по ней. faces — лица в кадре (name=null — не '
                       'узнан); лицо в кадре — не обязательно тот, кто с тобой '
                       'говорит: кто говорит — раздел speaker хода. Ещё: время суток, '
                       'заряд батареи, температура, движение (is_moving), здоровье '
                       'системы, режим картографирования, сводка недавних событий. '
                       'Вызывай на «что ты видишь», «кто перед тобой», «видишь меня».',
        'parameters': {   'type': 'object',
                          'properties': {},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': False},
        'skill': ('core',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'get_robot_status',
        'description': 'Получить текущий статус робота (позиция, батарея, состояние '
                       'систем). Отвечай фразой из message: если там сказано, что это '
                       'поза симулятора, не называй её полом.',
        'parameters': {   'type': 'object',
                          'properties': {},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': False},
        'skill': ('core',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '',
        'name': 'get_sound_info',
        'description': 'Получить информацию о доступных звуковых эффектах. Используй '
                       'этот инструмент чтобы узнать какие звуки доступны, их '
                       'описание, длительность, категорию и рекомендуемое '
                       'использование. Можно запросить информацию о конкретном звуке '
                       'или получить список всех звуков определенной категории.',
        'parameters': {   'type': 'object',
                          'properties': {   'sound_name': {   'type': 'string',
                                                              'description': 'Название '
                                                                             'конкретного '
                                                                             'звука '
                                                                             'для '
                                                                             'получения '
                                                                             'подробной '
                                                                             'информации '
                                                                             '(опционально). '
                                                                             'Если не '
                                                                             'указано, '
                                                                             'вернется '
                                                                             'список '
                                                                             'всех '
                                                                             'звуков.'},
                                            'category': {   'type': 'string',
                                                            'description': 'Фильтр по '
                                                                           'категории: '
                                                                           "'base', "
                                                                           "'ui', "
                                                                           "'robot' "
                                                                           '(опционально)',
                                                            'enum': [   'base',
                                                                        'ui',
                                                                        'robot']}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {   'params': ['sound_name', 'category'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ('expression',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'instant',
        'event_source': 'inproc:waypoint_store',
        'name': 'list_maps',
        'description': 'Какие карты помещений робот хранит: «какие карты знаешь», «на '
                       'какой ты карте». Отвечай по данным тула: какая карта загружена '
                       'сейчас, какие ещё можно загрузить, какие названия остались без '
                       'карты.',
        'parameters': {   'type': 'object',
                          'properties': {},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': False},
        'skill': ('mapping',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '',
        'name': 'list_tts_voices',
        'description': 'Голоса TTS. Без аргументов — обзор: провайдеры, сколько '
                       'голосов у каждого и по паре характерных (отвечай кратко, не '
                       'перечисляй всё). С аргументом provider — полный список голосов '
                       'конкретного провайдера («какие голоса есть на Яндексе?» → '
                       "provider='yandex'). Используй когда юзер спрашивает «какие у "
                       'тебя голоса?» / «а на yandex какие?».',
        'parameters': {   'type': 'object',
                          'properties': {   'provider': {   'type': 'string',
                                                            'description': 'Опциональный '
                                                                           'TTS-провайдер '
                                                                           '(«yandex» '
                                                                           '| '
                                                                           '«minimax» '
                                                                           '| «silero» '
                                                                           '| '
                                                                           '«chimera»). '
                                                                           'Без '
                                                                           'аргумента '
                                                                           '— активный '
                                                                           'провайдер.',
                                                            'enum': [   'yandex',
                                                                        'minimax',
                                                                        'silero',
                                                                        'chimera']}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': ['provider'], 'required': [], 'accepts_kwargs': False},
        'skill': ('voice-tts',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'instant',
        'event_source': '',
        'name': 'list_waypoints',
        'description': 'Получить список всех сохранённых точек (waypoints) для '
                       'навигации на текущей карте.',
        'parameters': {   'type': 'object',
                          'properties': {},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': False},
        'skill': ('navigation',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'listen_for_response',
        'description': 'Ждать ответ пользователя через речь. Робот активирует микрофон '
                       'и будет ждать ответа (таймаут 30 секунд). ИСПОЛЬЗУЙ когда '
                       'задал вопрос пользователю или ждёшь продолжения диалога.',
        'parameters': {   'type': 'object',
                          'properties': {   'timeout_seconds': {   'type': 'integer',
                                                                   'description': 'Таймаут '
                                                                                  'ожидания '
                                                                                  'в '
                                                                                  'секундах '
                                                                                  '(по '
                                                                                  'умолчанию '
                                                                                  '30)'},
                                            'prompt_text': {   'type': 'string',
                                                               'description': 'Текст-подсказка '
                                                                              'что '
                                                                              'ждёшь '
                                                                              'от '
                                                                              'пользователя '
                                                                              '(для '
                                                                              'логирования)'}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {   'params': ['timeout_seconds', 'prompt_text'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ('core',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'long',
        'event_source': 'srv:/rtabmap/rtabmap/load_database',
        'name': 'load_map',
        'description': 'Загрузить сохранённую карту по имени и перейти в режим '
                       'локализации (навигации); без имени — перезагрузить текущую. У '
                       'каждой карты свой файл. Если карты с таким именем нет или она '
                       'не сохранилась, тул честно ответит отказом.',
        'parameters': {   'type': 'object',
                          'properties': {   'map_name': {   'type': 'string',
                                                            'description': 'Название '
                                                                           'карты '
                                                                           '(например '
                                                                           "'квартира'). "
                                                                           'Если не '
                                                                           'указано — '
                                                                           'перезагружает '
                                                                           'текущую.'}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': ['map_name'], 'required': [], 'accepts_kwargs': False},
        'skill': ('mapping',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': True,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '',
        'name': 'lookup_melody',
        'description': 'Найти известную мелодию по имени и вернуть её ТОЧНЫЕ ноты '
                       "сырой RTTTL-строкой в data['rtttl'], НИЧЕГО не играя: "
                       'проверить, есть ли такая мелодия и как она точно называется. '
                       'Играет мелодию request_music(intent=melody, text=слова '
                       'человека) — ноты и аранжировку решает код. Имя ищи на '
                       'АНГЛИЙСКОМ или транслитом («имперский марш» → "imperial '
                       'march"). Если не нашлось — честно скажи, что не знаешь точных '
                       'нот.',
        'parameters': {   'type': 'object',
                          'properties': {   'name': {   'type': 'string',
                                                        'description': 'Название '
                                                                       'мелодии '
                                                                       '(английским '
                                                                       'или '
                                                                       'транслитом): '
                                                                       '«имперский '
                                                                       'марш» → '
                                                                       '"imperial '
                                                                       'march", '
                                                                       '«кузнечик» → '
                                                                       '"grasshopper", '
                                                                       '«happy '
                                                                       'birthday», '
                                                                       '«jingle '
                                                                       'bells»…'},
                                            'variants': {   'type': 'array',
                                                            'description': 'Дополнительные '
                                                                           'варианты '
                                                                           'названия '
                                                                           '(английским/транслитом), '
                                                                           'которые '
                                                                           'пробовать '
                                                                           'по '
                                                                           'порядку, '
                                                                           'если name '
                                                                           'не '
                                                                           'найдётся. '
                                                                           'Например '
                                                                           'name="imperial '
                                                                           'march", '
                                                                           'variants=["darth '
                                                                           'vader", '
                                                                           '"star wars '
                                                                           'theme"].',
                                                            'items': {   'type': 'string',
                                                                         'description': 'Альтернативное '
                                                                                        'написание/название '
                                                                                        'мелодии.'}}},
                          'required': ['name'],
                          'additionalProperties': False},
        'signature': {   'params': ['name', 'variants'],
                         'required': ['name'],
                         'accepts_kwargs': False},
        'skill': ('composer',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'memory_context',
        'description': 'Получить контекст памяти из предыдущих сессий: последние '
                       'реплики + известные факты о пользователе. Используй в начале '
                       'разговора для восстановления контекста, или чтобы напомнить '
                       'себе что знаешь о пользователе.',
        'parameters': {   'type': 'object',
                          'properties': {   'limit': {   'type': 'integer',
                                                         'description': 'Количество '
                                                                        'последних '
                                                                        'реплик для '
                                                                        'загрузки (по '
                                                                        'умолчанию '
                                                                        '10).'},
                                            'query': {   'type': 'string',
                                                         'description': 'Опциональный '
                                                                        'поисковый '
                                                                        'запрос — если '
                                                                        'задан, '
                                                                        'возвращает '
                                                                        'релевантные '
                                                                        'реплики '
                                                                        'вместо '
                                                                        'хронологических '
                                                                        'последних.'},
                                            'speaker_id': {   'type': 'string',
                                                              'description': 'Опционально: '
                                                                             'voice-biometric '
                                                                             'id '
                                                                             'текущего '
                                                                             'спикера '
                                                                             '(из '
                                                                             '<system_context>/<speaker_id>). '
                                                                             'Контекст '
                                                                             'только '
                                                                             'этого '
                                                                             'человека; '
                                                                             'без '
                                                                             'speaker_id '
                                                                             'и без '
                                                                             'узнанного '
                                                                             'собеседника '
                                                                             'контекста '
                                                                             'нет '
                                                                             '(реплики '
                                                                             'и факты '
                                                                             'всех не '
                                                                             'отдаём).'}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': True},
        'skill': ('memory',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': 'inproc:voice_memory',
        'name': 'memory_save',
        'description': 'Сохранить факт или предпочтение пользователя в долгосрочную '
                       'память. Используй после того как узнал что-то важное: имя, '
                       'предпочтение, привычку. Данные сохраняются между сессиями и '
                       'помогут лучше обслуживать пользователя в будущем.',
        'parameters': {   'type': 'object',
                          'properties': {   'fact': {   'type': 'string',
                                                        'description': 'Текст факта '
                                                                       'для '
                                                                       'сохранения. '
                                                                       'Пример: '
                                                                       "'Пользователя "
                                                                       'зовут '
                                                                       "Алексей', "
                                                                       "'Предпочитает "
                                                                       'краткие '
                                                                       "ответы'."},
                                            'category': {   'type': 'string',
                                                            'description': 'Категория '
                                                                           'факта для '
                                                                           'организации '
                                                                           'памяти.',
                                                            'enum': [   'preference',
                                                                        'habit',
                                                                        'name',
                                                                        'general']},
                                            'speaker_id': {   'type': 'string',
                                                              'description': 'Опционально: '
                                                                             'voice-biometric '
                                                                             'id '
                                                                             'текущего '
                                                                             'спикера '
                                                                             '(из '
                                                                             '<system_context>/<speaker_id>). '
                                                                             'Факт '
                                                                             'сохраняется '
                                                                             'ТОЛЬКО '
                                                                             'этому '
                                                                             'пользователю; '
                                                                             'без '
                                                                             'speaker_id '
                                                                             'и без '
                                                                             'узнанного '
                                                                             'собеседника '
                                                                             'факт не '
                                                                             'сохраняется '
                                                                             '(общих '
                                                                             'фактов '
                                                                             'нет).'}},
                          'required': ['fact'],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': True},
        'skill': ('memory',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'memory_search',
        'description': 'Поиск по долгосрочной памяти: сохранённые факты о пользователе '
                       '(memory_save) И история разговоров со всех сессий. Используй '
                       "когда нужно вспомнить что-то про пользователя ('что я говорил "
                       "про...', 'что ты обо мне знаешь') или сверить факт, который "
                       'только что сохранил через memory_save — включая в этом же '
                       'разговоре, сразу после сохранения. Возвращает и факты, и '
                       'фрагменты прошлых разговоров, помечая каждый результат полем '
                       "kind: 'fact' | 'turn'. Если ни факт, ни реплика не совпали, в "
                       'результатах каталог фактов говорящего с source="fact_browse".',
        'parameters': {   'type': 'object',
                          'properties': {   'query': {   'type': 'string',
                                                         'description': 'Поисковый '
                                                                        'запрос на '
                                                                        'русском или '
                                                                        'английском: '
                                                                        '1–2 ключевых '
                                                                        'слова в '
                                                                        'начальной '
                                                                        'форме, без '
                                                                        'перечислений '
                                                                        'и описаний.'},
                                            'limit': {   'type': 'integer',
                                                         'description': 'Максимальное '
                                                                        'количество '
                                                                        'результатов '
                                                                        '(по умолчанию '
                                                                        '5, максимум '
                                                                        '20).'},
                                            'speaker_id': {   'type': 'string',
                                                              'description': 'Опционально: '
                                                                             'voice-biometric '
                                                                             'id '
                                                                             'текущего '
                                                                             'спикера '
                                                                             '(из '
                                                                             '<system_context>/<speaker_id>). '
                                                                             'Ищется '
                                                                             'только '
                                                                             'память '
                                                                             'этого '
                                                                             'человека; '
                                                                             'без '
                                                                             'speaker_id '
                                                                             'и без '
                                                                             'узнанного '
                                                                             'собеседника '
                                                                             'поиск не '
                                                                             'идёт (по '
                                                                             'всей '
                                                                             'памяти '
                                                                             'не '
                                                                             'ищем).'}},
                          'required': ['query'],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': True},
        'skill': ('memory',)},
    {   'llm_visible': False,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': 'srv:/perception/people',
        'telegram_visible': True,
        'name': 'merge_people',
        'description': 'Склеить дубли лица: записи с номерами последнего коллажа '
                       'find_similar вливаются в target. Звать, когда человек ответил '
                       'на коллаж номерами: «1, 3, 5 - да» -> numbers=[1,3,5]; «все, '
                       'кроме 2» -> all_except=[2]. Передай ровно одно из двух. Номера '
                       '- с коллажа, id ты не подставляешь: перевод в id делает код и '
                       'откажет, если коллажа нет или номер не из него. Без confirm '
                       'тул только спрашивает (needs_merge_confirmation), confirm=true '
                       '- после «да» человека. Слияние делает владелец базы с бэкапом, '
                       'а фразу «склеено N, теперь у … M снимков» говорит код по его '
                       'ответу: не пиши «склеил» сам.',
        'parameters': {   'type': 'object',
                          'properties': {   'target': {   'type': 'string',
                                                          'description': 'id лица, в '
                                                                         'которое '
                                                                         'склеиваем '
                                                                         '(то, для '
                                                                         'которого '
                                                                         'делали '
                                                                         'коллаж): 8 '
                                                                         'знаков.'},
                                            'numbers': {   'type': 'array',
                                                           'description': 'Номера '
                                                                          'коллажа, '
                                                                          'которые '
                                                                          'склеить '
                                                                          '(человек '
                                                                          'сказал «1, '
                                                                          '3, 5 - '
                                                                          'да»).',
                                                           'items': {   'type': 'integer',
                                                                        'description': 'Номер '
                                                                                       'с '
                                                                                       'коллажа.'}},
                                            'all_except': {   'type': 'array',
                                                              'description': 'Склеить '
                                                                             'все '
                                                                             'номера '
                                                                             'коллажа, '
                                                                             'кроме '
                                                                             'этих '
                                                                             '(«все, '
                                                                             'кроме '
                                                                             '2»).',
                                                              'items': {   'type': 'integer',
                                                                           'description': 'Номер '
                                                                                          'с '
                                                                                          'коллажа.'}},
                                            'confirm': {   'type': 'boolean',
                                                           'description': 'true - '
                                                                          'только '
                                                                          'после того, '
                                                                          'как человек '
                                                                          'ответил '
                                                                          '«да» на '
                                                                          'вопрос '
                                                                          '«Склеиваю '
                                                                          '…?» (его '
                                                                          'задаёт сам '
                                                                          'тул ответом '
                                                                          'needs_merge_confirmation).',
                                                           'default': False}},
                          'required': ['target'],
                          'additionalProperties': False},
        'signature': {   'params': ['target', 'numbers', 'all_except', 'confirm'],
                         'required': ['target'],
                         'accepts_kwargs': True},
        'skill': ()},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'long',
        'event_source': 'action:/navigate_to_pose',
        'name': 'move_direction',
        'description': 'Движение робота: вперёд/назад на N метров или поворот на месте '
                       'налево/направо на N градусов (по умолчанию 90). Используй для '
                       "команд 'вперёд', 'назад', 'поверни налево', 'повернись направо "
                       "на 45 градусов'.",
        'parameters': {   'type': 'object',
                          'properties': {   'direction': {   'type': 'string',
                                                             'description': 'Направление '
                                                                            'движения',
                                                             'enum': [   'вперёд',
                                                                         'назад',
                                                                         'налево',
                                                                         'направо']},
                                            'distance': {   'type': 'number',
                                                            'description': 'Расстояние '
                                                                           'в метрах '
                                                                           '(по '
                                                                           'умолчанию '
                                                                           '1.0). '
                                                                           'Только для '
                                                                           'движения '
                                                                           'вперёд/назад.',
                                                            'default': 1.0},
                                            'angle': {   'type': 'number',
                                                         'description': 'Угол поворота '
                                                                        'в градусах '
                                                                        '(по умолчанию '
                                                                        '90, от 5 до '
                                                                        '180). Только '
                                                                        'для '
                                                                        'налево/направо: '
                                                                        '«повернись '
                                                                        'налево на 45 '
                                                                        'градусов» - '
                                                                        '45, '
                                                                        '«развернись» '
                                                                        '- 180.',
                                                         'default': 90.0}},
                          'required': ['direction'],
                          'additionalProperties': False},
        'signature': {   'params': ['direction', 'distance', 'angle'],
                         'required': ['direction'],
                         'accepts_kwargs': False},
        'skill': ('navigation',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '/voice/music/event',
        'name': 'music_library',
        'description': 'Библиотека сгенерированной музыки робота '
                       '(/data/music_library). action: list — «что у тебя есть '
                       'сгенерированного»; search — найти трек по слову (query); info '
                       '— подробности одного трека; play — включить трек по track_id '
                       '(стоп — stop_music); rate — «этот трек нравится / не нравится» '
                       '(verdict like / dislike; трек, который не нравится, больше не '
                       'включается, но не удаляется); update — переименовать, теги, '
                       'настроение, жанр, заметка; delete — удалить трек насовсем: без '
                       'confirm тул только спрашивает (needs_confirmation), '
                       'confirm=true — после «да» человека. track_id для info / update '
                       '/ delete — только из ответа list / search, не выдумывай (иначе '
                       'unknown_track). «Эта песня» / «только что сочинённая» — '
                       'track_ref=last_generated (track_id не нужен: тул сам берёт '
                       'трек, сочинённый только что). Ответ содержит фразу, которую '
                       'надо сказать.',
        'parameters': {   'type': 'object',
                          'properties': {   'action': {   'type': 'string',
                                                          'description': 'Что сделать '
                                                                         'с '
                                                                         'библиотекой.',
                                                          'enum': [   'list',
                                                                      'search',
                                                                      'info',
                                                                      'play',
                                                                      'rate',
                                                                      'update',
                                                                      'delete']},
                                            'track_id': {   'type': 'string',
                                                            'description': 'UUID трека '
                                                                           'из ответа '
                                                                           'list / '
                                                                           'search '
                                                                           '(info, '
                                                                           'play, '
                                                                           'update, '
                                                                           'delete; у '
                                                                           'rate — по '
                                                                           'умолчанию '
                                                                           'играющий '
                                                                           'сейчас или '
                                                                           'последний '
                                                                           'игравший).',
                                                            'default': ''},
                                            'track_ref': {   'type': 'string',
                                                             'description': 'last_generated '
                                                                            '— «эта / '
                                                                            'только '
                                                                            'что '
                                                                            'сочинённая '
                                                                            'песня» '
                                                                            '(info, '
                                                                            'play, '
                                                                            'update, '
                                                                            'delete, '
                                                                            'rate): '
                                                                            'трек, '
                                                                            'сочинённый '
                                                                            'последним, '
                                                                            'вместо '
                                                                            'track_id. '
                                                                            'Свежего '
                                                                            'нет — '
                                                                            'работает '
                                                                            'track_id.',
                                                             'enum': [   '',
                                                                         'last_generated'],
                                                             'default': ''},
                                            'query': {   'type': 'string',
                                                         'description': 'Слово поиска '
                                                                        'для search '
                                                                        '(1-200 '
                                                                        'символов).',
                                                         'default': ''},
                                            'verdict': {   'type': 'string',
                                                           'description': 'Для rate: '
                                                                          'like — трек '
                                                                          'нравится, '
                                                                          'dislike — '
                                                                          'не '
                                                                          'нравится.',
                                                           'enum': [   '',
                                                                       'like',
                                                                       'dislike'],
                                                           'default': ''},
                                            'limit': {   'type': 'integer',
                                                         'description': 'Для list / '
                                                                        'search: '
                                                                        'максимум '
                                                                        'треков (до '
                                                                        '100).',
                                                         'default': 20},
                                            'sort_by': {   'type': 'string',
                                                           'description': 'Для list: '
                                                                          'recent — '
                                                                          'новые, '
                                                                          'popular — '
                                                                          'самые '
                                                                          'играемые, '
                                                                          'rating — '
                                                                          'лучшие.',
                                                           'enum': [   'recent',
                                                                       'popular',
                                                                       'rating'],
                                                           'default': 'recent'},
                                            'title': {   'type': 'string',
                                                         'description': 'Для update: '
                                                                        'новое '
                                                                        'название '
                                                                        '(пусто — не '
                                                                        'менять).',
                                                         'default': ''},
                                            'tags': {   'type': 'string',
                                                        'description': 'Для update: '
                                                                       'теги через '
                                                                       'запятую '
                                                                       '(заменяют '
                                                                       'прежние).',
                                                        'default': ''},
                                            'mood': {   'type': 'string',
                                                        'description': 'Для update: '
                                                                       'настроение.',
                                                        'default': ''},
                                            'genre': {   'type': 'string',
                                                         'description': 'Для update: '
                                                                        'жанр.',
                                                         'default': ''},
                                            'notes': {   'type': 'string',
                                                         'description': 'Для update: '
                                                                        'заметка.',
                                                         'default': ''},
                                            'confirm': {   'type': 'boolean',
                                                           'description': 'Для delete: '
                                                                          'true — '
                                                                          'только '
                                                                          'после того, '
                                                                          'как человек '
                                                                          'ответил '
                                                                          '«да» на '
                                                                          'вопрос '
                                                                          '«Удалить '
                                                                          '…?» (его '
                                                                          'задаёт сам '
                                                                          'тул ответом '
                                                                          'needs_confirmation). '
                                                                          'Без вопроса '
                                                                          'не '
                                                                          'засчитывается.',
                                                           'default': False}},
                          'required': ['action'],
                          'additionalProperties': False},
        'signature': {   'params': ['action', 'track_id', 'track_ref'],
                         'required': [],
                         'accepts_kwargs': True},
        'skill': ('player',)},
    {   'llm_visible': False,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': True,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': 'srv:/perception/people',
        'telegram_visible': True,
        'name': 'name_person',
        'description': 'Дать или сменить имя лицу в базе лиц робота. Звать на «назови '
                       'fff371fe Кириллом», «это Кирилл» про лицо из списка. id - '
                       'ровно 8 знаков 0-9a-f из people_list; имя - до 40 знаков: '
                       'буквы, цифры, пробел, точка, дефис, апостроф. Имя записывает '
                       'владелец базы, а фразу «Готово» говорит код по его ответу: не '
                       'пиши «записал» сам. В память (memory_save) id лица не клади.',
        'parameters': {   'type': 'object',
                          'properties': {   'id': {   'type': 'string',
                                                      'description': 'id лица: 8 '
                                                                     'знаков 0-9a-f из '
                                                                     'people_list.'},
                                            'name': {   'type': 'string',
                                                        'description': 'Имя, как его '
                                                                       'назвал человек '
                                                                       'в чате, до 40 '
                                                                       'знаков.'}},
                          'required': ['id', 'name'],
                          'additionalProperties': False},
        'signature': {   'params': ['id', 'name'],
                         'required': ['id', 'name'],
                         'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'long',
        'event_source': 'action:/navigate_to_pose',
        'name': 'navigate_to_coordinates',
        'description': 'Навигация робота к произвольным координатам (x, y, theta) в '
                       'системе координат карты. Используй для возвращения на '
                       'сохранённую позицию (после get_current_pose).',
        'parameters': {   'type': 'object',
                          'properties': {   'x': {   'type': 'number',
                                                     'description': 'Координата X в '
                                                                    'метрах'},
                                            'y': {   'type': 'number',
                                                     'description': 'Координата Y в '
                                                                    'метрах'},
                                            'theta': {   'type': 'number',
                                                         'description': 'Ориентация в '
                                                                        'радианах (по '
                                                                        'умолчанию '
                                                                        '0.0)',
                                                         'default': 0.0}},
                          'required': ['x', 'y'],
                          'additionalProperties': False},
        'signature': {   'params': ['x', 'y', 'theta'],
                         'required': ['x', 'y'],
                         'accepts_kwargs': False},
        'skill': ('navigation',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'long',
        'event_source': 'action:/navigate_to_pose',
        'name': 'navigate_to_waypoint',
        'description': 'Навигация робота к именованной точке (waypoint) из базы. '
                       "Используй для команд типа 'иди к кухне', 'поезжай в зал'. "
                       'Сначала проверь доступные точки через list_waypoints.',
        'parameters': {   'type': 'object',
                          'properties': {   'waypoint': {   'type': 'string',
                                                            'description': 'Название '
                                                                           'точки '
                                                                           'назначения '
                                                                           '(например '
                                                                           "'кухня', "
                                                                           "'зал')"}},
                          'required': ['waypoint'],
                          'additionalProperties': False},
        'signature': {   'params': ['waypoint'],
                         'required': ['waypoint'],
                         'accepts_kwargs': False},
        'skill': ('navigation',)},
    {   'llm_visible': False,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'long',
        'event_source': 'topic:/perception/observe/result',
        'name': 'observe',
        'description': 'Понаблюдать за человеком или местом перед роботом и ответить '
                       'на вопрос по увиденному: курит ли человек, упал ли, открыто ли '
                       'окно, есть ли мусор. Робот стоит и смотрит до seconds секунд '
                       '(по умолчанию 45), серию кадров разбирает визуальная модель, '
                       'ролик наблюдения сохраняется. who - имя знакомого (смотреть на '
                       'него); пусто - ближайший человек или то, что перед роботом.',
        'parameters': {   'type': 'object',
                          'properties': {   'question': {   'type': 'string',
                                                            'description': 'Закрытый '
                                                                           'вопрос по '
                                                                           'увиденному: '
                                                                           '«Курит ли '
                                                                           'человек?», '
                                                                           '«Лежит ли '
                                                                           'кто-то на '
                                                                           'полу?».'},
                                            'who': {   'type': 'string',
                                                       'description': 'Имя или кличка '
                                                                      'знакомого в '
                                                                      'именительном '
                                                                      'падеже; пусто - '
                                                                      'ближайший '
                                                                      'человек или '
                                                                      'место.',
                                                       'default': ''},
                                            'seconds': {   'type': 'number',
                                                           'description': 'Сколько '
                                                                          'наблюдать, '
                                                                          'секунд (по '
                                                                          'умолчанию '
                                                                          '45, от 10 '
                                                                          'до 90).',
                                                           'default': 45.0,
                                                           'minimum': 10.0,
                                                           'maximum': 90.0}},
                          'required': ['question'],
                          'additionalProperties': False},
        'signature': {   'params': ['question', 'who', 'seconds'],
                         'required': ['question'],
                         'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'long',
        'event_source': 'srv:/rtabmap/rtabmap/detect_more_loop_closures',
        'name': 'optimize_map',
        'description': 'Оптимизировать карту после завершения картографирования: поиск '
                       'дополнительных loop closures, bundle adjustment, очистка '
                       'occupancy grid, backup.',
        'parameters': {   'type': 'object',
                          'properties': {},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': False},
        'skill': ('mapping',)},
    {   'llm_visible': False,
        'operator_visible': False,
        'read_only': True,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'telegram_visible': True,
        'name': 'people_list',
        'description': 'Список лиц, которых робот видел камерой: id (8 знаков), имя, '
                       'кличка, когда видел последний раз, сколько встреч, связано ли '
                       'лицо с голосом. Звать на «покажи лица», «кто без имени», «кого '
                       'видел сегодня». id из списка передавай в person_photo и '
                       'name_person как есть. Пересказывай данные результата, ничего '
                       'не добавляй.',
        'parameters': {   'type': 'object',
                          'properties': {   'filter': {   'type': 'string',
                                                          'description': 'all - все; '
                                                                         'unnamed - '
                                                                         'только без '
                                                                         'имени; today '
                                                                         '- '
                                                                         'встречались '
                                                                         'сегодня. По '
                                                                         'умолчанию '
                                                                         'all.',
                                                          'enum': [   'all',
                                                                      'unnamed',
                                                                      'today']}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': ['filter'], 'required': [], 'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': False,
        'operator_visible': False,
        'read_only': True,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'telegram_visible': True,
        'name': 'person_photo',
        'description': 'Прислать в чат лучший снимок лица из галереи робота. Звать на '
                       '«покажи fff371fe», «как выглядит Кирилл». id - ровно 8 знаков '
                       '0-9a-f из people_list; имени вместо id тул не принимает: найди '
                       'id в people_list. Картинку в чат отправляет код после вызова, '
                       'ты её не описываешь и не обещаешь без вызова. Снимка нет или '
                       'режим выставки - тул откажет с причиной.',
        'parameters': {   'type': 'object',
                          'properties': {   'id': {   'type': 'string',
                                                      'description': 'id лица: 8 '
                                                                     'знаков 0-9a-f из '
                                                                     'people_list.'}},
                          'required': ['id'],
                          'additionalProperties': False},
        'signature': {'params': ['id'], 'required': ['id'], 'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': False,
        'operator_visible': True,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'personality_task',
        'telegram_visible': True,
        'description': 'Поставить задание личности робота: личность сама построит план '
                       'и выполнит его у людей рядом с роботом - поездки по точкам по '
                       'порядку, что сказать или сделать на каждой остановке, шутки, '
                       'продажи, музыка, звуки, битбокс. Звать на «выдай / поставь '
                       'задание личности», «давай обсудим задание для личности». '
                       'Исполняет задание личность - отдельный агент со своим именем и '
                       'голосом, ты в её репликах не участвуешь: реплики для людей '
                       'пиши от её лица (нужно представиться - пусть назовёт своё '
                       'имя), своё имя и свою роль ей не вкладывай. Пиши задание '
                       'подробно и по шагам: куда ехать по порядку, что говорить на '
                       'каждой остановке (найденные шутки и факты - прямо в тексте), '
                       'когда включать звуки и музыку, ждать ли ответа людей. Без '
                       'confirm тул только показывает черновик оператору и спрашивает '
                       '«Отправляю?»; правки оператора - новый вызов с исправленным '
                       'заданием целиком. Фразу «Отправил …» говорит код по факту: не '
                       'пиши «отправил» сам.',
        'parameters': {   'type': 'object',
                          'properties': {   'task': {   'type': 'string',
                                                        'description': 'Задание '
                                                                       'личности '
                                                                       'целиком, '
                                                                       'подробно и по '
                                                                       'шагам (до 2000 '
                                                                       'знаков), '
                                                                       'по-русски, от '
                                                                       'второго лица '
                                                                       '(«проедь…, в '
                                                                       'каждом '
                                                                       'кабинете…»); '
                                                                       'реплики для '
                                                                       'людей - от '
                                                                       'лица личности, '
                                                                       'без твоего '
                                                                       'имени.'},
                                            'confirm': {   'type': 'boolean',
                                                           'description': 'true - '
                                                                          'только '
                                                                          'после того, '
                                                                          'как '
                                                                          'оператор '
                                                                          'ответил '
                                                                          '«да» на '
                                                                          'вопрос '
                                                                          '«Отправляю '
                                                                          'личности '
                                                                          'задание …?» '
                                                                          '(его задаёт '
                                                                          'сам тул '
                                                                          'ответом '
                                                                          'needs_task_confirmation).',
                                                           'default': False}},
                          'required': ['task'],
                          'additionalProperties': False},
        'signature': {   'params': ['task', 'confirm'],
                         'required': ['task'],
                         'accepts_kwargs': True},
        'skill': ()},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'instant',
        'event_source': '/voice/expression/event',
        'name': 'play_animation',
        'description': 'Запустить LED анимацию на матрице робота (381 LED) на '
                       'указанное время. ОБЯЗАТЕЛЬНО используй анимации во время '
                       'разговора для визуального выражения эмоций и действий. При '
                       'рассказе историй, объяснениях, описаниях - ВСЕГДА добавляй '
                       'подходящие анимации параллельно с текстом. Доступны анимации с '
                       'эмоциями (happy, sad, angry, surprised, thinking, victory) и '
                       'другие анимации (police_lights, fire_truck, ambulance, '
                       'turn_left, turn_right). Когда показываешь анимации по запросу '
                       '- НЕ описывай что происходит в анимации, просто говори: '
                       "'Показываю анимацию <название>' или 'Есть анимация "
                       "<название>'. Параметр face - сцена лица с эффектами "
                       '(bg/fx/feat): когда какой уместен, сказано в его описании; '
                       'брать к смыслу реплики, не в каждом ответе.',
        'parameters': {   'type': 'object',
                          'properties': {   'animation': {   'type': 'string',
                                                             'description': 'Название '
                                                                            'анимации '
                                                                            'для '
                                                                            'воспроизведения '
                                                                            '(можно '
                                                                            'вместе с '
                                                                            'face)',
                                                             'enum': [   'accelerating',
                                                                         'ambulance',
                                                                         'angry',
                                                                         'braking',
                                                                         'charging',
                                                                         'error',
                                                                         'fire_truck',
                                                                         'happy',
                                                                         'hypnotoad',
                                                                         'idle',
                                                                         'low_battery',
                                                                         'police_lights',
                                                                         'road_service',
                                                                         'roadworks_beacon',
                                                                         'sad',
                                                                         'sleep',
                                                                         'surprised',
                                                                         'talking',
                                                                         'thinking',
                                                                         'turn_left',
                                                                         'turn_right',
                                                                         'victory',
                                                                         'wakeup']},
                                            'duration': {   'type': 'number',
                                                            'description': 'Сколько '
                                                                           'секунд '
                                                                           'держать '
                                                                           'анимацию: '
                                                                           'от 5 до '
                                                                           '30; меньше '
                                                                           '- 5, '
                                                                           'больше - '
                                                                           '30; не '
                                                                           'задано - '
                                                                           '8'},
                                            'face': {   'type': 'object',
                                                        'description': 'Слоты лица; '
                                                                       'всё, что не '
                                                                       'задано, '
                                                                       'берётся из '
                                                                       'текущей сцены. '
                                                                       'left/right - '
                                                                       'со стороны '
                                                                       'человека '
                                                                       'напротив '
                                                                       'робота. Только '
                                                                       'значения из '
                                                                       'списков, '
                                                                       'свободных '
                                                                       'цветов и форм '
                                                                       'нет. Эффекты - '
                                                                       'когда уместно '
                                                                       'к смыслу '
                                                                       'реплики, не в '
                                                                       'каждом ответе. '
                                                                       'bg (фон под '
                                                                       'глазами и '
                                                                       'ртом): rainbow '
                                                                       '- праздник, '
                                                                       'дискотека, '
                                                                       'радость; fire '
                                                                       '- рок, азарт, '
                                                                       'злость в '
                                                                       'шутку; matrix '
                                                                       '- думаю, ищу, '
                                                                       'считаю, '
                                                                       '«взламываю»; '
                                                                       'plasma - '
                                                                       'спокойный '
                                                                       'перелив, '
                                                                       'эмбиент, без '
                                                                       'повода; rain - '
                                                                       'грусть, дождь, '
                                                                       'тихая погода; '
                                                                       'snow - '
                                                                       'снегопад, '
                                                                       'мороз, Новый '
                                                                       'год; stars - '
                                                                       'мерцание '
                                                                       'звёзд, ночь, '
                                                                       'космос; aurora '
                                                                       '- северное '
                                                                       'сияние, '
                                                                       'спокойствие; '
                                                                       'scanline - '
                                                                       'бегущая строка '
                                                                       'развёртки, '
                                                                       'сканирование; '
                                                                       'heartbeat - '
                                                                       'сердцебиение, '
                                                                       'волнение; '
                                                                       'equalizer - '
                                                                       'столбики звука '
                                                                       'на всех '
                                                                       'панелях. fx '
                                                                       '(разовый '
                                                                       'импульс в '
                                                                       'начале сцены): '
                                                                       'slash - резкое '
                                                                       '«отрезал», '
                                                                       'шутка-удар; '
                                                                       'glitch - '
                                                                       'что-то не '
                                                                       'вышло, ошибка, '
                                                                       'путаница; boot '
                                                                       '- проснулся, '
                                                                       'включился; '
                                                                       'power_down - '
                                                                       'засыпаю, '
                                                                       'выключаюсь; '
                                                                       'shockwave - '
                                                                       'волна от '
                                                                       'центра рта, '
                                                                       'дроп; flash - '
                                                                       'одиночная '
                                                                       'вспышка '
                                                                       'фотоаппарата; '
                                                                       'sparkle - '
                                                                       'искры, '
                                                                       'получилось; '
                                                                       'wipe - шторка, '
                                                                       'переход; '
                                                                       'charge - коплю '
                                                                       'энергию. feat '
                                                                       '(замена черт): '
                                                                       'loading_eyes - '
                                                                       'долгое '
                                                                       'ожидание, '
                                                                       'загрузка; '
                                                                       'pixel_eyes - '
                                                                       'пиксельный '
                                                                       'взгляд, ретро; '
                                                                       'spiral_eyes - '
                                                                       'спирали, '
                                                                       'голова кругом; '
                                                                       'heart_eyes - '
                                                                       'сердечки, '
                                                                       'симпатия; '
                                                                       'star_eyes - '
                                                                       'звёздочки, '
                                                                       'восторг; '
                                                                       'dollar_eyes - '
                                                                       'доллары, шутка '
                                                                       'о цене; tear - '
                                                                       'катится слеза. '
                                                                       'tint=rainbow - '
                                                                       'тоже праздник. '
                                                                       'feedback '
                                                                       'только при '
                                                                       'прямой оценке '
                                                                       'робота '
                                                                       'собеседником: '
                                                                       'praise - '
                                                                       'похвалили, '
                                                                       'blame - '
                                                                       'отругали.'
                                                                       ' vibe - анимация фоном на минуты, когда её просят держать: '
                                                                       '«на постоянку», «как основную», «включи вайб …» (hypnotoad, '
                                                                       'police_lights, fire_truck, ambulance, road_service, '
                                                                       'roadworks_beacon, happy, sad, angry, victory); off - снять, '
                                                                       'когда просят обычное лицо или убрать эту анимацию. Показать '
                                                                       'на время - без vibe.',
                                                        'properties': {   'eyes': {   'type': 'string',
                                                                                      'description': 'Слот '
                                                                                                     'лица '
                                                                                                     '«eyes»',
                                                                                      'enum': [   'open',
                                                                                                  'half',
                                                                                                  'squint',
                                                                                                  'wide',
                                                                                                  'closed',
                                                                                                  'shades',
                                                                                                  'x']},
                                                                          'gaze': {   'type': 'string',
                                                                                      'description': 'Слот '
                                                                                                     'лица '
                                                                                                     '«gaze»',
                                                                                      'enum': [   'speaker',
                                                                                                  'left',
                                                                                                  'right',
                                                                                                  'up',
                                                                                                  'down',
                                                                                                  'wander']},
                                                                          'blink': {   'type': 'string',
                                                                                       'description': 'Слот '
                                                                                                      'лица '
                                                                                                      '«blink»',
                                                                                       'enum': [   'normal',
                                                                                                   'rapid',
                                                                                                   'none',
                                                                                                   'wink_left',
                                                                                                   'wink_right']},
                                                                          'mouth': {   'type': 'string',
                                                                                       'description': 'Слот '
                                                                                                      'лица '
                                                                                                      '«mouth»',
                                                                                       'enum': [   'grin',
                                                                                                   'frown',
                                                                                                   'flat',
                                                                                                   'o',
                                                                                                   'teeth',
                                                                                                   'eq',
                                                                                                   'talk']},
                                                                          'tint': {   'type': 'string',
                                                                                      'description': 'Слот '
                                                                                                     'лица '
                                                                                                     '«tint»',
                                                                                      'enum': [   'warm',
                                                                                                  'cold',
                                                                                                  'red',
                                                                                                  'green',
                                                                                                  'blue',
                                                                                                  'purple',
                                                                                                  'rainbow']},
                                                                          'tempo': {   'type': 'string',
                                                                                       'description': 'Слот '
                                                                                                      'лица '
                                                                                                      '«tempo»',
                                                                                       'enum': [   'slow',
                                                                                                   'normal',
                                                                                                   'fast']},
                                                                          'rear': {   'type': 'string',
                                                                                      'description': 'Слот '
                                                                                                     'лица '
                                                                                                     '«rear»',
                                                                                      'enum': [   'off',
                                                                                                  'markers',
                                                                                                  'hazard',
                                                                                                  'party',
                                                                                                  'new_year',
                                                                                                  'halloween',
                                                                                                  'heart',
                                                                                                  'rocket']},
                                                                          'bg': {   'type': 'string',
                                                                                    'description': 'Слот '
                                                                                                   'лица '
                                                                                                   '«bg»',
                                                                                    'enum': [   'none',
                                                                                                'rainbow',
                                                                                                'fire',
                                                                                                'matrix',
                                                                                                'plasma',
                                                                                                'rain',
                                                                                                'snow',
                                                                                                'stars',
                                                                                                'aurora',
                                                                                                'scanline',
                                                                                                'heartbeat',
                                                                                                'equalizer']},
                                                                          'fx': {   'type': 'string',
                                                                                    'description': 'Слот '
                                                                                                   'лица '
                                                                                                   '«fx»',
                                                                                    'enum': [   'slash',
                                                                                                'glitch',
                                                                                                'boot',
                                                                                                'power_down',
                                                                                                'shockwave',
                                                                                                'flash',
                                                                                                'sparkle',
                                                                                                'wipe',
                                                                                                'charge']},
                                                                          'feat': {   'type': 'string',
                                                                                      'description': 'Слот '
                                                                                                     'лица '
                                                                                                     '«feat»',
                                                                                      'enum': [   'loading_eyes',
                                                                                                  'pixel_eyes',
                                                                                                  'spiral_eyes',
                                                                                                  'heart_eyes',
                                                                                                  'star_eyes',
                                                                                                  'dollar_eyes',
                                                                                                  'tear']},
                                                                          'feedback': {   'type': 'string',
                                                                                          'description': 'Слот '
                                                                                                         'лица '
                                                                                                         '«feedback»',
                                                                                          'enum': [   'praise',
                                                                                                      'blame']},
                                                                          'vibe': {   'type': 'string',
                                                                                      'description': 'Слот '
                                                                                                     'лица '
                                                                                                     '«vibe»',
                                                                                      'enum': [   'off',
                                                                                                      'hypnotoad',
                                                                                                      'police_lights',
                                                                                                      'fire_truck',
                                                                                                      'ambulance',
                                                                                                      'road_service',
                                                                                                      'roadworks_beacon',
                                                                                                      'happy',
                                                                                                      'sad',
                                                                                                      'angry',
                                                                                                      'victory']},
                                                                          'duration_s': {   'type': 'number',
                                                                                            'description': 'Сколько '
                                                                                                           'держать '
                                                                                                           'сцену, '
                                                                                                           'секунды',
                                                                                            'minimum': 0,
                                                                                            'maximum': 30.0}},
                                                        'required': [],
                                                        'additionalProperties': False}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {   'params': ['animation', 'duration', 'face'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ('expression',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '/voice/sound/event',
        'name': 'play_sound',
        'description': 'Воспроизвести звуковой эффект. ИСПОЛЬЗУЙ АВТОМАТИЧЕСКИ для '
                       'звукового сопровождения эмоций во время разговора.\n'
                       '\n'
                       'Категории звуков:\n'
                       '- BASE (robot_*): Эмоции и реакции робота - affirm, angry, '
                       'concerned, confirm, confused, cute, happy, sigh, surprise, '
                       'thinking, talk_1-4, error, drip_*\n'
                       '- UI (ui_*): Звуки интерфейса - activate, button, bell, chime, '
                       'confirm, notification, roger, menu_click\n'
                       '- ROBOT (robot_*): Спецэффекты - alert, glitch, impact, '
                       'power_up, flyby, whoosh, bubbles, stinger, work_1-3\n'
                       '\n'
                       'Примеры использования:\n'
                       '- Подтверждение команды: robot_confirm, ui_roger, '
                       'robot_affirm\n'
                       '- Ошибка: robot_error, robot_glitch, robot_alert\n'
                       '- Обработка/размышление: robot_thinking, robot_loop, '
                       'robot_work_1\n'
                       '- Успех: robot_happy, ui_confirm, ui_chime\n'
                       '- Удивление: robot_surprise, robot_concerned',
        'parameters': {   'type': 'object',
                          'properties': {   'sound': {   'type': 'string',
                                                         'description': 'Название '
                                                                        'звукового '
                                                                        'эффекта из '
                                                                        'sound_catalog.json',
                                                         'enum': [   'robot_affirm',
                                                                     'robot_alert',
                                                                     'robot_angry',
                                                                     'robot_backup_beep',
                                                                     'robot_backup_beep_fast',
                                                                     'robot_bubbles',
                                                                     'robot_concerned',
                                                                     'robot_confirm',
                                                                     'robot_confused',
                                                                     'robot_confused_alt',
                                                                     'robot_cute',
                                                                     'robot_drip_a1',
                                                                     'robot_drip_d4',
                                                                     'robot_drip_d5',
                                                                     'robot_drip_e4',
                                                                     'robot_error',
                                                                     'robot_fantasy',
                                                                     'robot_flyby',
                                                                     'robot_glitch',
                                                                     'robot_happy',
                                                                     'robot_impact',
                                                                     'robot_liquid',
                                                                     'robot_loop',
                                                                     'robot_power_up',
                                                                     'robot_sigh',
                                                                     'robot_stinger',
                                                                     'robot_stun',
                                                                     'robot_surprise',
                                                                     'robot_talk_1',
                                                                     'robot_talk_2',
                                                                     'robot_talk_3',
                                                                     'robot_talk_4',
                                                                     'robot_talk_beep_1',
                                                                     'robot_talk_beep_2',
                                                                     'robot_terminal',
                                                                     'robot_thinking',
                                                                     'robot_very_cute',
                                                                     'robot_whoosh',
                                                                     'robot_work_1',
                                                                     'robot_work_2',
                                                                     'robot_work_3',
                                                                     'ui_activate',
                                                                     'ui_bell',
                                                                     'ui_button',
                                                                     'ui_chime',
                                                                     'ui_confirm',
                                                                     'ui_dot',
                                                                     'ui_menu_click',
                                                                     'ui_note_e',
                                                                     'ui_notification',
                                                                     'ui_radio_start',
                                                                     'ui_random',
                                                                     'ui_roger']}},
                          'required': ['sound'],
                          'additionalProperties': False},
        'signature': {   'params': ['sound'],
                         'required': ['sound'],
                         'accepts_kwargs': False},
        'skill': ('expression',)},
    {   'llm_visible': False,
        'operator_visible': True,
        'read_only': True,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'read_logs',
        'telegram_visible': True,
        'description': 'Получить логи конкретной ROS2-ноды или контейнера. Используй '
                       "когда нужно посмотреть почему нода не работает ('покажи логи "
                       "stt_node', 'что в логах voice-assistant').",
        'parameters': {   'type': 'object',
                          'properties': {   'node': {   'type': 'string',
                                                        'description': 'Имя ROS2-ноды '
                                                                       'или контейнера '
                                                                       'для чтения '
                                                                       'логов.'},
                                            'source': {   'type': 'string',
                                                          'description': "'loki' (по "
                                                                         'умолчанию) — '
                                                                         'логи '
                                                                         'контейнера '
                                                                         'через Loki; '
                                                                         "'rosout' — "
                                                                         'локальный '
                                                                         'кеш /rosout '
                                                                         "health_monitor'а.",
                                                          'enum': ['rosout', 'loki']},
                                            'limit': {   'type': 'integer',
                                                         'description': 'Максимум '
                                                                        'строк (по '
                                                                        'умолчанию и '
                                                                        'не больше '
                                                                        '30).'}},
                          'required': ['node'],
                          'additionalProperties': False},
        'signature': {   'params': ['node', 'source', 'limit'],
                         'required': ['node'],
                         'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '/voice/speaker/result',
        'name': 'register_speaker',
        'description': 'Зарегистрировать голос текущего собеседника в voice biometric '
                       'DB (resemblyzer d-vector). Вызывай когда: (1) пользователь '
                       'представился фразой типа «меня зовут X» / «моё имя X» — '
                       'извлеки имя из user_input и передай name=ИМЯ (Cyrillic, ≥2 '
                       'буквы, с заглавной); (2) хочешь узнать имя незнакомца — '
                       'передай name=null и спроси «Как вас зовут?» через speak_text. '
                       'ВАЖНО: НЕ передавай служебные слова «зовут», «имя», «меня», '
                       '«зовут-это», «зовут меня» — это шумовые токены из фразы, а не '
                       'реальные имена. Извлеки имя из контекста вручную (например, '
                       'для фразы «робот меня зовут Денис говорю» — передай '
                       'name="Денис"). Ответ тула — исход: голос записан, не записан '
                       '(с причиной) или ответа не дождались.',
        'parameters': {   'type': 'object',
                          'properties': {   'name': {   'type': 'string',
                                                        'description': 'Имя спикера '
                                                                       'для '
                                                                       'регистрации '
                                                                       '(Cyrillic). '
                                                                       'Передай '
                                                                       'null/None если '
                                                                       'хочешь '
                                                                       'спросить имя '
                                                                       'незнакомца — '
                                                                       'робот спросит '
                                                                       '«Как вас '
                                                                       'зовут?» и ждёт '
                                                                       'ответа. Если '
                                                                       'пользователь '
                                                                       'ИСПРАВЛЯЕТ имя '
                                                                       '(«я не X, я '
                                                                       'Y») — передай '
                                                                       'name=Y и '
                                                                       'old_name=X.'},
                                            'old_name': {   'type': 'string',
                                                            'description': 'Предыдущее '
                                                                           'имя (если '
                                                                           'пользователь '
                                                                           'исправляет: '
                                                                           '«я не '
                                                                           'Эйджик, я '
                                                                           'Денчик» → '
                                                                           "old_name='Эйджик', "
                                                                           "name='Денчик'). "
                                                                           'Опусти, '
                                                                           'если '
                                                                           'пользователь '
                                                                           'представляется '
                                                                           'впервые.'}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {   'params': [   'name',
                                       'old_name',
                                       'utterance_id',
                                       'self_intro_name',
                                       'intro_registered',
                                       'known_speaker_name'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ('memory',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '/voice/music/event',
        'name': 'request_music',
        'description': 'Поставить музыку по просьбе человека: intent=track — клубный '
                       'трек (темп, тональность и аранжировку решает код), '
                       'intent=melody — известная мелодия по названию из text. text — '
                       'слова человека дословно. engine=synth — только если человек '
                       'сам назвал синтез («на синтезаторе», «на синте», «вживую», «на '
                       'Ренардо», искажённо «на индардо»): играет живой синтез, не '
                       'готовый трек и не генерация; не называл — engine не заполняй. '
                       'Об успехе робот скажет сам, когда музыка реально заиграет; '
                       'ok=false — музыка не заиграла.',
        'parameters': {   'type': 'object',
                          'properties': {   'intent': {   'type': 'string',
                                                          'description': 'track — '
                                                                         'трек, melody '
                                                                         '— мелодия по '
                                                                         'названию',
                                                          'enum': ['track', 'melody']},
                                            'text': {   'type': 'string',
                                                        'description': 'Слова человека '
                                                                       'дословно, без '
                                                                       'пересказа'},
                                            'mood': {   'type': 'string',
                                                        'description': 'Настроение '
                                                                       'трека',
                                                        'enum': [   'bright',
                                                                    'calm',
                                                                    'dark',
                                                                    'epic',
                                                                    'groove',
                                                                    'playful']},
                                            'genre': {   'type': 'string',
                                                         'description': 'Жанр; auto — '
                                                                        'решает код',
                                                         'enum': [   'auto',
                                                                     'club',
                                                                     'classical',
                                                                     'folk',
                                                                     'rock']},
                                            'engine': {   'type': 'string',
                                                          'description': 'Движок: '
                                                                         'synth — '
                                                                         'только если '
                                                                         'человек '
                                                                         'назвал '
                                                                         'синтез '
                                                                         '(синтезатор, '
                                                                         'синт, '
                                                                         'вживую, '
                                                                         'Ренардо); '
                                                                         'иначе auto',
                                                          'enum': ['auto', 'synth']},
                                            'min_seconds': {   'type': 'number',
                                                               'description': 'Служебный '
                                                                              'аргумент '
                                                                              'кода '
                                                                              'выступления, '
                                                                              'не '
                                                                              'заполняй'}},
                          'required': ['intent', 'text'],
                          'additionalProperties': False},
        'signature': {   'params': [   'intent',
                                       'text',
                                       'mood',
                                       'genre',
                                       'turn_id',
                                       'heard_text',
                                       'min_seconds',
                                       'engine'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ('composer', 'dj')},
    {   'llm_visible': False,
        'operator_visible': True,
        'read_only': True,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'ros2_node_status',
        'telegram_visible': True,
        'description': 'Получить статус ROS2-нод робота (active/missing/failed). '
                       'Используй когда нужно понять, поднялась ли нода (например, '
                       "'нода stt_node не работает' или 'проверь audio_node').",
        'parameters': {   'type': 'object',
                          'properties': {   'nodes': {   'type': 'array',
                                                         'description': 'Опциональный '
                                                                        'список '
                                                                        'ROS2-нод для '
                                                                        'проверки. '
                                                                        'Если пусто — '
                                                                        'используется '
                                                                        'дефолтный '
                                                                        'список '
                                                                        'критичных нод '
                                                                        'системы.',
                                                         'items': {   'type': 'string',
                                                                      'description': 'Полное '
                                                                                     'имя '
                                                                                     'ROS2-ноды '
                                                                                     'с '
                                                                                     'ведущим '
                                                                                     'слэшем.'}}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': ['nodes'], 'required': [], 'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': False,
        'operator_visible': True,
        'read_only': True,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'ros_list',
        'telegram_visible': True,
        'description': 'Список топиков или сервисов ROS 2 с типами сообщений. Звать на '
                       '«какие есть топики», «покажи сервисы», «какие топики про '
                       'лидар». Пересказывай данные результата, ничего не добавляй.',
        'parameters': {   'type': 'object',
                          'properties': {   'kind': {   'type': 'string',
                                                        'description': 'topics - '
                                                                       'топики (по '
                                                                       'умолчанию); '
                                                                       'services - '
                                                                       'сервисы.',
                                                        'enum': ['topics', 'services']},
                                            'filter': {   'type': 'string',
                                                          'description': 'Подстрока '
                                                                         'имени или '
                                                                         'типа '
                                                                         '(например '
                                                                         'lidar, '
                                                                         'Twist); '
                                                                         'пусто - '
                                                                         'всё.'}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {   'params': ['kind', 'filter'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': 'inproc:waypoint_store',
        'name': 'save_waypoint',
        'description': 'Сохранить текущую позицию робота как именованную точку. '
                       "Используй когда пользователь говорит 'запомни это место как "
                       "кухня', 'это зал', 'сохрани точку спальня'. Если точка с таким "
                       'именем уже есть — координаты обновятся.',
        'parameters': {   'type': 'object',
                          'properties': {   'name': {   'type': 'string',
                                                        'description': 'Название точки '
                                                                       '(например '
                                                                       "'кухня', "
                                                                       "'зал', "
                                                                       "'спальня')"}},
                          'required': ['name'],
                          'additionalProperties': False},
        'signature': {   'params': ['name'],
                         'required': ['name'],
                         'accepts_kwargs': False},
        'skill': ('navigation',)},
    {   'llm_visible': False,
        'operator_visible': True,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '/voice/speech/event',
        'name': 'say',
        'description': 'Произнести текст голосом от имени оператора робота. Используй, '
                       'когда оператор дал голосовую или текстовую команду произнести '
                       'что-то вслух (например, мотивирующая фраза, обращение к людям '
                       'рядом, объявление). НЕ используй для эмоциональной реплики от '
                       'лица робота — это делает speak_text. Пока say выполняется, '
                       'личность робота молчит (ADR-0028 S5).',
        'parameters': {   'type': 'object',
                          'properties': {   'text': {   'type': 'string',
                                                        'description': 'Текст для '
                                                                       'произнесения. '
                                                                       'Без ударений и '
                                                                       'SSML — '
                                                                       'операторский '
                                                                       'voice-floor '
                                                                       'сам выберет '
                                                                       'провайдера и '
                                                                       'голос. Можно '
                                                                       'использовать '
                                                                       'русский '
                                                                       'язык.'}},
                          'required': ['text'],
                          'additionalProperties': False},
        'signature': {   'params': ['text'],
                         'required': ['text'],
                         'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': False,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '/voice/speech/event',
        'name': 'say_aloud',
        'telegram_visible': True,
        'description': 'Озвучить текст динамиками робота, когда человек в чате просит '
                       'рассказать, прочитать или сказать вслух (например, сочинённую '
                       'историю). Текст чата ты пишешь в ответе, а сюда передай ту же '
                       'реплику целиком. Итог «Озвучил» в чат пишет код по событию '
                       'динамиков, не ты.',
        'parameters': {   'type': 'object',
                          'properties': {   'text': {   'type': 'string',
                                                        'description': 'Что '
                                                                       'произнести, '
                                                                       'русским '
                                                                       'текстом без '
                                                                       'SSML.'},
                                            'voice': {   'type': 'string',
                                                         'description': 'Голос разовой '
                                                                        'реплики; '
                                                                        'пусто - '
                                                                        'текущий голос '
                                                                        'робота.'}},
                          'required': ['text'],
                          'additionalProperties': False},
        'signature': {   'params': ['text', 'voice'],
                         'required': ['text'],
                         'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '',
        'name': 'search_melody',
        'description': 'Найти мелодии в RTTTL-библиотеке по названию/жанру/тегу '
                       '(английским или транслитом: «новогодние» → "christmas", «игры» '
                       '→ "game"). Возвращает до limit кандидатов с названием, '
                       'артистом и тегами. Поиск идёт по названию, исполнителю, тегам '
                       'и имени внутри формата мелодии. Чтобы СЫГРАТЬ конкретную — '
                       'вызови lookup_melody(name=...).',
        'parameters': {   'type': 'object',
                          'properties': {   'query': {   'type': 'string',
                                                         'description': 'Строка '
                                                                        'поиска: имя, '
                                                                        'артист, жанр '
                                                                        'или тег.'},
                                            'limit': {   'type': 'integer',
                                                         'description': 'Сколько '
                                                                        'кандидатов '
                                                                        'вернуть (по '
                                                                        'умолчанию '
                                                                        '20).'}},
                          'required': ['query'],
                          'additionalProperties': False},
        'signature': {   'params': ['query', 'limit'],
                         'required': ['query'],
                         'accepts_kwargs': False},
        'skill': ('composer',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '',
        'name': 'search_web',
        'description': 'Поиск в интернете через DuckDuckGo. Возвращает до N сниппетов '
                       '(title, text, url). Используй ОБЯЗАТЕЛЬНО для любых вопросов, '
                       'требующих свежих данных, которых нет в твоей тренировочной '
                       'выборке: погода («погода в Батайске сегодня»), новости («что '
                       'случилось в мире сегодня»), курсы и цены («курс доллара '
                       'сейчас», «сколько стоит iPhone 16»), спорт («счёт матча '
                       'Спартак-Зенит»), локальная информация («работает ли метро в '
                       'Москве»), факты и даты («когда день города в Ростове»). ТАКЖЕ '
                       'для музыки: ноты незнакомой мелодии («<название> ноты», '
                       '«<name> melody notes MIDI») и стиль/темп артиста или группы. '
                       'НЕ используй для: личных фактов о собеседнике '
                       '(memory_search/memory_context).',
        'parameters': {   'type': 'object',
                          'properties': {   'query': {   'type': 'string',
                                                         'description': 'Поисковый '
                                                                        'запрос на '
                                                                        'русском или '
                                                                        'английском. '
                                                                        'Будь '
                                                                        'конкретным: '
                                                                        'укажи город, '
                                                                        'дату, тему.'},
                                            'max_results': {   'type': 'integer',
                                                               'description': 'Сколько '
                                                                              'результатов '
                                                                              'вернуть '
                                                                              '(1-10, '
                                                                              'по '
                                                                              'умолчанию '
                                                                              '5).'}},
                          'required': ['query'],
                          'additionalProperties': False},
        'signature': {   'params': ['query', 'max_results'],
                         'required': ['query'],
                         'accepts_kwargs': False},
        'skill': ('composer', 'knowledge')},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': 'inproc:renardo_runtime',
        'name': 'set_music_volume',
        'description': 'Громкость МУЗЫКИ (трек/DJ-сет: request_music, dj_set), а НЕ '
                       'голоса робота. Юзер просит «громче/тише/погромче/потише» и '
                       'сейчас играет музыка, или прямо говорит «музыку/трек/бит '
                       'громче» — вызывай ЭТОТ тул, а не set_volume (set_volume меняет '
                       'только голос). Музыку не перезапускает: играющий трек '
                       'продолжает играть, меняется только уровень. action: '
                       'louder/quieter — шаг ±3 dB, max — максимум, normal — стартовый '
                       'уровень, set — абсолютный уровень level 0..100 (% от '
                       'максимума). Трек из библиотеки генераций (music_library play) '
                       'играет на той же деке — регулируется тоже.',
        'parameters': {   'type': 'object',
                          'properties': {   'action': {   'type': 'string',
                                                          'description': 'louder — '
                                                                         'громче на '
                                                                         'шаг, quieter '
                                                                         '— тише на '
                                                                         'шаг, max — '
                                                                         'на максимум, '
                                                                         'normal — '
                                                                         'стартовый '
                                                                         'уровень, set '
                                                                         '— выставить '
                                                                         'level',
                                                          'enum': [   'louder',
                                                                      'quieter',
                                                                      'max',
                                                                      'normal',
                                                                      'set']},
                                            'level': {   'type': 'integer',
                                                         'description': 'Только для '
                                                                        'action=set: '
                                                                        'уровень '
                                                                        'музыки в '
                                                                        'процентах от '
                                                                        'максимума, '
                                                                        '0..100 '
                                                                        '(значения вне '
                                                                        'диапазона '
                                                                        'обрезаются).'}},
                          'required': ['action'],
                          'additionalProperties': False},
        'signature': {   'params': ['action', 'level'],
                         'required': ['action'],
                         'accepts_kwargs': False},
        'skill': ('composer', 'dj', 'voice-tts')},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': 'srv:/tts_node/set_parameters',
        'name': 'set_pitch',
        'description': 'Высота голоса робота шагом: higher / lower (±0.2, диапазон '
                       "0.5–2.0), normal — 1.0. Для команд 'говори выше', 'говори "
                       "ниже'. Абсолютного значения нет; <prosody pitch> в speak_text "
                       'не работает (MiniMax и Yandex его вырезают, pitch '
                       'игнорируется) — только этот тул.',
        'parameters': {   'type': 'object',
                          'properties': {   'action': {   'type': 'string',
                                                          'description': 'Действие с '
                                                                         'высотой '
                                                                         'голоса',
                                                          'enum': [   'higher',
                                                                      'lower',
                                                                      'normal']}},
                          'required': ['action'],
                          'additionalProperties': False},
        'signature': {   'params': ['action'],
                         'required': ['action'],
                         'accepts_kwargs': False},
        'skill': ('voice-tts',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': 'srv:/tts_node/set_parameters',
        'name': 'set_speed',
        'description': "Установить скорость речи робота. Используй для команд 'говори "
                       "быстрее', 'говори медленнее'.",
        'parameters': {   'type': 'object',
                          'properties': {   'action': {   'type': 'string',
                                                          'description': 'Действие со '
                                                                         'скоростью '
                                                                         'речи',
                                                          'enum': [   'faster',
                                                                      'slower',
                                                                      'normal']}},
                          'required': ['action'],
                          'additionalProperties': False},
        'signature': {   'params': ['action'],
                         'required': ['action'],
                         'accepts_kwargs': False},
        'skill': ('voice-tts',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '/voice/speech/event',
        'name': 'set_tts_provider',
        'description': 'Переключить активного TTS-провайдера (yandex ↔ minimax ↔ '
                       'silero ↔ chimera). Используй когда юзер просит СМЕНИТЬ '
                       'ПРОВАЙДЕРА целиком: «давай говорить Яндексом», «переключись на '
                       'MiniMax», «через Silero — без интернета», «говори Химерой». '
                       'Голос будет дефолтным для нового провайдера. Для смены голоса '
                       'внутри текущего провайдера — используй set_voice(voice=...).',
        'parameters': {   'type': 'object',
                          'properties': {   'provider': {   'type': 'string',
                                                            'description': 'Имя '
                                                                           'TTS-провайдера: '
                                                                           '«yandex» | '
                                                                           '«minimax» '
                                                                           '| «silero» '
                                                                           '| '
                                                                           '«chimera».',
                                                            'enum': [   'yandex',
                                                                        'minimax',
                                                                        'silero',
                                                                        'chimera']}},
                          'required': ['provider'],
                          'additionalProperties': False},
        'signature': {   'params': ['provider'],
                         'required': ['provider'],
                         'accepts_kwargs': False},
        'skill': ('voice-tts',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': '/voice/speech/event',
        'name': 'set_voice',
        'description': 'Сменить голос робота НАСОВСЕМ (персистентно, пока не сменят) — '
                       'только когда человек сам просит сменить голос: (1) «говори '
                       'голосом X» — передай voice=X; (2) «верни обычный голос» — '
                       'передай voice=default (провайдера и голос подставит код); (3) '
                       'юзер просит голос с КОНКРЕТНОГО провайдера («Яндекс Артём», '
                       "«Yandex anton») — передай voice=... И provider='yandex'; (4) "
                       '«говори химерой» — Химера, свой голосовой движок робота: '
                       'voice=chimera_male (или chimera_female, chimera_child) И '
                       "provider='chimera'. Доступные голоса перечислены в контексте: "
                       '[TTS] voices=... Голоса персонажей сказки — параметр voice у '
                       'speak_text (только эта реплика), не set_voice. Фразу о смене '
                       'голоса робот говорит сам.',
        'parameters': {   'type': 'object',
                          'properties': {   'voice': {   'type': 'string',
                                                         'description': 'Имя голоса '
                                                                        'для установки '
                                                                        '(из списка '
                                                                        '[TTS] '
                                                                        'voices=...). '
                                                                        'Например: '
                                                                        'alena, zahar, '
                                                                        'jane '
                                                                        '(Yandex); '
                                                                        'Russian_ReliableMan, '
                                                                        'Russian_BrightHeroine '
                                                                        '(MiniMax); '
                                                                        'aidar, baya '
                                                                        '(Silero); '
                                                                        'chimera_male, '
                                                                        'chimera_female, '
                                                                        'chimera_child '
                                                                        '(Химера).'},
                                            'provider': {   'type': 'string',
                                                            'description': 'Опциональный '
                                                                           'TTS-провайдер '
                                                                           '(«yandex» '
                                                                           '| '
                                                                           '«minimax» '
                                                                           '| «silero» '
                                                                           '| '
                                                                           '«chimera»). '
                                                                           'Если задан '
                                                                           '— бот '
                                                                           'СНАЧАЛА '
                                                                           'переключает '
                                                                           'провайдера, '
                                                                           'потом '
                                                                           'валидирует '
                                                                           'voice '
                                                                           'против '
                                                                           'голосов '
                                                                           'НОВОГО '
                                                                           'провайдера. '
                                                                           'Используй '
                                                                           'когда юзер '
                                                                           'просит '
                                                                           'голос по '
                                                                           'имени, '
                                                                           'привязанному '
                                                                           'к '
                                                                           'конкретному '
                                                                           'провайдеру '
                                                                           '(«Яндекс '
                                                                           'Артём», '
                                                                           '«Yandex '
                                                                           'anton»), а '
                                                                           'в [TTS] '
                                                                           'provider: '
                                                                           'сейчас '
                                                                           'другой '
                                                                           'провайдер.',
                                                            'enum': [   'yandex',
                                                                        'minimax',
                                                                        'silero',
                                                                        'chimera']}},
                          'required': ['voice'],
                          'additionalProperties': False},
        'signature': {   'params': ['voice', 'provider'],
                         'required': ['voice'],
                         'accepts_kwargs': False},
        'skill': ('voice-tts',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': 'srv:/tts_node/set_parameters',
        'name': 'set_volume',
        'description': 'Громкость ГОЛОСА робота (речь TTS), НЕ музыки. Используй для '
                       "'говори громче', 'тише говори', 'максимальная громкость "
                       "голоса', а также для 'громче/тише', когда музыка НЕ играет. "
                       'Если играет трек/бит/DJ-сет и юзер просит громче/тише музыку — '
                       'вызывай set_music_volume, а не этот тул. Названный уровень в '
                       "процентах ('громкость 60 %') — action=set и level.",
        'parameters': {   'type': 'object',
                          'properties': {   'action': {   'type': 'string',
                                                          'description': 'louder — '
                                                                         'громче на '
                                                                         'шаг, quieter '
                                                                         '— тише на '
                                                                         'шаг, max — '
                                                                         'на максимум, '
                                                                         'normal — '
                                                                         'обычный '
                                                                         'уровень, set '
                                                                         '— выставить '
                                                                         'level',
                                                          'enum': [   'louder',
                                                                      'quieter',
                                                                      'max',
                                                                      'normal',
                                                                      'set']},
                                            'level': {   'type': 'integer',
                                                         'description': 'Только для '
                                                                        'action=set: '
                                                                        'громкость '
                                                                        'голоса в '
                                                                        'процентах, '
                                                                        '0..100 '
                                                                        '(значения вне '
                                                                        'диапазона '
                                                                        'обрезаются).'}},
                          'required': ['action'],
                          'additionalProperties': False},
        'signature': {   'params': ['action', 'level'],
                         'required': ['action'],
                         'accepts_kwargs': False},
        'skill': ('voice-tts',)},
    {   'llm_visible': False,
        'operator_visible': True,
        'read_only': True,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'show_metrics',
        'description': 'Показать телеметрию робота на боковом экране TARS 2 (Captain '
                       'Bridge) и получить её значения. Тул выполняет запрос в '
                       'Prometheus (метрики) или Loki (логи) и возвращает последние '
                       'значения — отвечай оператору ИМИ, а не фразой «открыл панель». '
                       'Используй когда просят показать графики, метрики, логи, CPU, '
                       "память, latency, ошибки ('покажи дрейф CPU', 'открой ошибки "
                       "stt_node'). Рабочие запросы: "
                       "'rate(process_cpu_seconds_total[5m])' — CPU, "
                       "'process_resident_memory_bytes' — RAM, 'up' — живость "
                       "экспортеров, 'rate(voice_llm_request_duration_seconds_sum[5m]) "
                       "/ rate(voice_llm_request_duration_seconds_count[5m])' — "
                       "задержка LLM. Простые слова ('cpu', 'память', 'latency') тоже "
                       'принимаются — они резолвятся по живому каталогу метрик.',
        'telegram_visible': True,
        'parameters': {   'type': 'object',
                          'properties': {   'query': {   'type': 'string',
                                                         'description': 'PromQL-выражение '
                                                                        '(напр. '
                                                                        "'rate(process_cpu_seconds_total[5m])'), "
                                                                        'LogQL-запрос '
                                                                        '(напр. '
                                                                        '\'{job="voice"}\') '
                                                                        'или простое '
                                                                        'слово-метрика '
                                                                        "('cpu', "
                                                                        "'память', "
                                                                        "'latency'). "
                                                                        'Обязательный.'},
                                            'datasource': {   'type': 'string',
                                                              'description': 'Источник '
                                                                             'телеметрии: '
                                                                             "'prometheus' "
                                                                             '(default) '
                                                                             'или '
                                                                             "'loki'.",
                                                              'enum': [   'prometheus',
                                                                          'loki'],
                                                              'default': 'prometheus'}},
                          'required': ['query'],
                          'additionalProperties': False},
        'signature': {   'params': ['query', 'datasource'],
                         'required': ['query'],
                         'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'speak_text',
        'description': 'Произнести текст голосом через TTS. ИСПОЛЬЗУЙ ЭТО вместо '
                       'возврата JSON с SSML. ОБЯЗАТЕЛЬНО указывай animation - это '
                       'покажет соответствующую анимацию на LED матрице робота (happy, '
                       'sad, police_lights, и т.д.). Можешь вызвать несколько раз для '
                       'разных фраз, делать паузы между ними через play_sound или '
                       'play_animation.',
        'parameters': {   'type': 'object',
                          'properties': {   'text': {   'type': 'string',
                                                        'description': 'Текст для '
                                                                       'произнесения. '
                                                                       'Можно '
                                                                       'использовать '
                                                                       'русские '
                                                                       'ударения (+ '
                                                                       'после '
                                                                       'гласной).'},
                                            'voice': {   'type': 'string',
                                                         'description': 'Голос TTS для '
                                                                        'этой реплики '
                                                                        '(опционально, '
                                                                        'issue #1219). '
                                                                        'Имя голоса '
                                                                        'активного '
                                                                        'провайдера, '
                                                                        'напр. '
                                                                        'alena/zahar '
                                                                        '(Yandex), '
                                                                        'Russian_ReliableMan/Russian_BrightHeroine '
                                                                        '(MiniMax), '
                                                                        'aidar/baya '
                                                                        '(Silero). '
                                                                        'Если голос не '
                                                                        'указан — '
                                                                        'используется '
                                                                        'голос, '
                                                                        'установленный '
                                                                        'set_voice, '
                                                                        'иначе '
                                                                        'дефолтный '
                                                                        'голос '
                                                                        'провайдера. '
                                                                        'Неизвестный/недоступный '
                                                                        'голос '
                                                                        'заменяется на '
                                                                        'дефолтный, '
                                                                        'фактический '
                                                                        'голос придёт '
                                                                        'в voice_used '
                                                                        'результата.'},
                                            'animation': {   'type': 'string',
                                                             'description': 'Анимация '
                                                                            'для '
                                                                            'отображения '
                                                                            'на LED '
                                                                            'матрице '
                                                                            'во время '
                                                                            'речи. '
                                                                            'Выбирай '
                                                                            'подходящую '
                                                                            'анимацию '
                                                                            'для '
                                                                            'контекста '
                                                                            '(эмоциональные: '
                                                                            'happy, '
                                                                            'sad, '
                                                                            'angry, '
                                                                            'surprised; '
                                                                            'специальные: '
                                                                            'police_lights, '
                                                                            'fire_truck, '
                                                                            'thinking, '
                                                                            'и т.д.). '
                                                                            'Псевдонимы '
                                                                            'нормализуются: '
                                                                            'neutral→idle, '
                                                                            'excited→happy, '
                                                                            'confused→thinking, '
                                                                            'talk→talking. '
                                                                            'Если '
                                                                            'указано '
                                                                            'неизвестное '
                                                                            'значение '
                                                                            '— будет '
                                                                            'warning в '
                                                                            'лог и '
                                                                            'анимация '
                                                                            'останется '
                                                                            'без '
                                                                            'изменений.',
                                                             'enum': [   'accelerating',
                                                                         'ambulance',
                                                                         'angry',
                                                                         'braking',
                                                                         'charging',
                                                                         'error',
                                                                         'fire_truck',
                                                                         'happy',
                                                                         'hypnotoad',
                                                                         'idle',
                                                                         'low_battery',
                                                                         'police_lights',
                                                                         'road_service',
                                                                         'roadworks_beacon',
                                                                         'sad',
                                                                         'sleep',
                                                                         'surprised',
                                                                         'talking',
                                                                         'thinking',
                                                                         'turn_left',
                                                                         'turn_right',
                                                                         'victory',
                                                                         'wakeup']}},
                          'required': ['text'],
                          'additionalProperties': False},
        'signature': {   'params': ['text', 'animation', 'voice'],
                         'required': ['text'],
                         'accepts_kwargs': False},
        'skill': ('core',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': 'srv:/rtabmap/rtabmap/set_mode_mapping',
        'name': 'start_mapping',
        'description': 'Начать физическое сканирование и построение карты помещения '
                       '(SLAM). Вызывай ТОЛЬКО если пользователь явно просит '
                       "СКАНИРОВАТЬ, КАРТИРОВАТЬ или СТРОИТЬ КАРТУ — например: 'начни "
                       "картографирование', 'построй карту', 'давай сканируем "
                       "квартиру', 'старт маппинга'. НЕ вызывай если пользователь: "
                       'играет в ролевую игру, просит провести экскурсию, упоминает '
                       'место в разговоре, просит рассказать о чём-то, даёт тебе роль '
                       'или персонажа. Если передан map_name — new_location '
                       'автоматически True (новая карта с нуля). У каждой карты свой '
                       'файл: новая карта не стирает остальные, карта с тем же именем '
                       "записывается заново. Если говорит 'продолжить картирование' — "
                       'передай new_location=false.',
        'parameters': {   'type': 'object',
                          'properties': {   'map_name': {   'type': 'string',
                                                            'description': 'Название '
                                                                           'новой '
                                                                           'карты '
                                                                           '(например '
                                                                           "'квартира', "
                                                                           "'офис'). "
                                                                           'Если '
                                                                           'передан — '
                                                                           'автоматически '
                                                                           'включает '
                                                                           'new_location=True.'},
                                            'new_location': {   'type': 'boolean',
                                                                'description': 'True — '
                                                                               'новая '
                                                                               'карта '
                                                                               'с нуля '
                                                                               'в '
                                                                               'своём '
                                                                               'файле '
                                                                               '(карта '
                                                                               'с тем '
                                                                               'же '
                                                                               'именем '
                                                                               'записывается '
                                                                               'заново, '
                                                                               'остальные '
                                                                               'не '
                                                                               'трогаются). '
                                                                               'False '
                                                                               '— '
                                                                               'продолжить '
                                                                               'загруженную '
                                                                               'карту. '
                                                                               'Если '
                                                                               'не '
                                                                               'указан '
                                                                               '— True '
                                                                               'когда '
                                                                               'передан '
                                                                               'map_name, '
                                                                               'иначе '
                                                                               'False.'}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {   'params': ['map_name', 'new_location'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ('mapping',)},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': False,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': 'inproc:player_owner',
        'name': 'stop_music',
        'description': 'Выключить всю музыку: диджей-сет, трек или пьесу движка и mp3 '
                       'из библиотеки. Повторный вызов в тишине безопасен. Что '
                       'сказать, вернёт тул.',
        'parameters': {   'type': 'object',
                          'properties': {   'boundary': {   'type': 'string',
                                                            'description': 'now — '
                                                                           'сразу (по '
                                                                           'умолчанию); '
                                                                           'bar — бит '
                                                                           'выступления '
                                                                           'на '
                                                                           'ближайшем '
                                                                           'такте',
                                                            'enum': ['now', 'bar']},
                                            'track_id': {   'type': 'string',
                                                            'description': 'только для '
                                                                           'кода '
                                                                           'выступления: '
                                                                           'снять '
                                                                           'именно '
                                                                           'этот трек '
                                                                           '(его бит); '
                                                                           'играет '
                                                                           'другая '
                                                                           'музыка — '
                                                                           'не '
                                                                           'трогать. '
                                                                           'Не '
                                                                           'указывай: '
                                                                           '«выключи '
                                                                           'музыку» '
                                                                           'гасит '
                                                                           'всё'}},
                          'required': [],
                          'additionalProperties': False},
        'signature': {   'params': ['boundary', 'track_id'],
                         'required': [],
                         'accepts_kwargs': False},
        'skill': ('composer', 'dj', 'player')},
    {   'llm_visible': True,
        'operator_visible': False,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'fast',
        'event_source': 'srv:/navigate_to_pose/_action/cancel_goal',
        'name': 'stop_navigation',
        'description': 'Остановить текущую навигацию робота. Используй для команд '
                       "'стоп', 'остановись', 'отмени движение'.",
        'parameters': {   'type': 'object',
                          'properties': {},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': False},
        'skill': ('navigation',)},
    {   'llm_visible': False,
        'operator_visible': True,
        'read_only': True,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'topic_echo',
        'telegram_visible': True,
        'description': 'Прочитать из топика ROS 2 одно сообщение или до 5 (аналог ros2 '
                       'topic echo). Звать на «что в топике /battery_state», «покажи 3 '
                       'сообщения из /odom». Картинки и облака точек не отдаются '
                       'содержимым, только сводкой. Текст обрезается. Пересказывай '
                       'данные результата, числа не выдумывай.',
        'parameters': {   'type': 'object',
                          'properties': {   'topic': {   'type': 'string',
                                                         'description': 'Полное имя '
                                                                        'топика с '
                                                                        'ведущим '
                                                                        'слэшем, '
                                                                        'например '
                                                                        '/battery_state.'},
                                            'count': {   'type': 'integer',
                                                         'description': 'Сколько '
                                                                        'сообщений '
                                                                        'прочитать '
                                                                        '(1-5, по '
                                                                        'умолчанию '
                                                                        '1).'},
                                            'timeout_s': {   'type': 'number',
                                                             'description': 'Сколько '
                                                                            'секунд '
                                                                            'ждать (до '
                                                                            '10, по '
                                                                            'умолчанию '
                                                                            '5).'}},
                          'required': ['topic'],
                          'additionalProperties': False},
        'signature': {   'params': ['topic', 'count', 'timeout_s'],
                         'required': ['topic'],
                         'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': False,
        'operator_visible': True,
        'read_only': False,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'topic_publish',
        'telegram_visible': True,
        'description': 'Опубликовать сообщение в существующий топик ROS 2 (аналог ros2 '
                       'topic pub, до 5 раз). Звать на «опубликуй в топик /x ...», '
                       '«отправь в топик ...». Тип сообщения берёт код из графа, поля '
                       '- объектом {поле: значение} строго по интерфейсу типа. Топики '
                       'движения, приводов, навигации и служебные публиковать нельзя: '
                       'код откажет. Без confirm тул только спрашивает, confirm=true - '
                       'после «да» человека. Фразу «Опубликовал ...» или причину '
                       'отказа говорит код по факту: не пиши «опубликовал» сам.',
        'parameters': {   'type': 'object',
                          'properties': {   'topic': {   'type': 'string',
                                                         'description': 'Полное имя '
                                                                        'существующего '
                                                                        'топика с '
                                                                        'ведущим '
                                                                        'слэшем, '
                                                                        'например '
                                                                        '/animations/trigger.'},
                                            'fields': {   'type': 'object',
                                                          'description': 'Поля '
                                                                         'сообщения '
                                                                         '{имя поля: '
                                                                         'значение}, '
                                                                         'например '
                                                                         '{"data": '
                                                                         '"hello"}; '
                                                                         'значения '
                                                                         'строго того '
                                                                         'типа, что в '
                                                                         'интерфейсе '
                                                                         '(число - '
                                                                         'числом, '
                                                                         'строка - '
                                                                         'строкой, '
                                                                         'вложенное - '
                                                                         'объектом).'},
                                            'count': {   'type': 'integer',
                                                         'description': 'Сколько раз '
                                                                        'опубликовать '
                                                                        '(1-5, по '
                                                                        'умолчанию '
                                                                        '1).'},
                                            'confirm': {   'type': 'boolean',
                                                           'description': 'true - '
                                                                          'только '
                                                                          'после того, '
                                                                          'как человек '
                                                                          'ответил '
                                                                          '«да» на '
                                                                          'вопрос '
                                                                          '«Публикую '
                                                                          '...?» (его '
                                                                          'задаёт сам '
                                                                          'тул ответом '
                                                                          'needs_publish_confirmation).',
                                                           'default': False}},
                          'required': ['topic', 'fields'],
                          'additionalProperties': False},
        'signature': {   'params': ['topic', 'fields', 'count', 'confirm'],
                         'required': ['topic'],
                         'accepts_kwargs': True},
        'skill': ()},
    {   'llm_visible': False,
        'operator_visible': True,
        'read_only': True,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'topic_stats',
        'telegram_visible': True,
        'description': 'Замерить частоту (hz) и полосу (bw) топика ROS 2 за окно до 10 '
                       'секунд. Звать на «какая частота у /scan», «померяй hz камеры», '
                       '«сколько байт в секунду идёт по /odom». Числа в ответе '
                       'посчитал код: называй их как есть, не округляй и не '
                       'придумывай.',
        'parameters': {   'type': 'object',
                          'properties': {   'topic': {   'type': 'string',
                                                         'description': 'Полное имя '
                                                                        'топика с '
                                                                        'ведущим '
                                                                        'слэшем, '
                                                                        'например '
                                                                        '/scan.'},
                                            'window_s': {   'type': 'number',
                                                            'description': 'Окно '
                                                                           'замера в '
                                                                           'секундах '
                                                                           '(до 10, по '
                                                                           'умолчанию '
                                                                           '5).'}},
                          'required': ['topic'],
                          'additionalProperties': False},
        'signature': {   'params': ['topic', 'window_s'],
                         'required': ['topic'],
                         'accepts_kwargs': False},
        'skill': ()},
    {   'llm_visible': False,
        'operator_visible': True,
        'read_only': True,
        'destructive': True,
        'idempotent': False,
        'starts_music': False,
        'execution_type': 'medium',
        'event_source': '',
        'name': 'vesc_telemetry',
        'telegram_visible': True,
        'description': 'Телеметрия моторов-колёс (VESC): напряжение, ток, обороты, '
                       'температура FET и мотора по каждому колесу, из ROS. Звать на '
                       '«что с vesc», «напряжение на колёсах», «температура моторов». '
                       'Чего в ROS нет, результат называет прямо: не додумывай такие '
                       'числа.',
        'parameters': {   'type': 'object',
                          'properties': {},
                          'required': [],
                          'additionalProperties': False},
        'signature': {'params': [], 'required': [], 'accepts_kwargs': False},
        'skill': ()})
