# Captain Bridge — Architecture Overview

> Сцена «капитанский мостик» — основное 3D-окружение Meta Quest / WebXR
> клиента. Phase 2 покрывает полную картину: environment + panels +
> teleop + voice + error/help/loading UX.
>
> Документ — high-level overview. Детали реализации смотрите в коде и в
> смежных документах (`meta-quest-api.md`, `minimax-tts-architecture.md`,
> ADR-0027, ADR-0028, ADR-0032).

---

## 1. Что такое Captain Bridge

Captain Bridge — это место, откуда оператор управляет роботом. Метафора:
кресло пилота, перед ним большая стена-экран с фронтальной камерой
робота и LiDAR-overhead, по бокам — floating panels с остальными
видео-камерами (OAK-D depth, ceiling), на стене — ARM- и status-индикаторы.

Двухрежимный вход (по наличию WebXR):

| Режим | Как зайти | Что доступно |
|---|---|---|
| **Desktop fallback** | Браузер без `immersive-vr` (Chromium dev-tools, мобильный) | 2D-рендер, WASD + Space + E |
| **WebXR / VR** | `requestSession("immersive-vr")` в submit-handler | Stereo, XR controllers, hand tracking, voice capture |

Оба режима используют одну и ту же WebSocket-сессию и одну и ту же
`PIN`-аутентификацию. В VR-режиме поверх сцены накладывается WebXR-стерео
рендер, и `window.requestAnimationFrame` заменяется на
`session.requestAnimationFrame` (см. §6).

---

## 2. Module layout

```
src/
├── entry.ts                    HTML-DOM bootstrap
├── main.ts                     Lifecycle, overlays, scene assembly
├── xr_bootstrap.ts             WebXR session manager (request/end, events)
├── scene/
│   ├── captain_bridge.ts       Scene graph (lights, camera, panels, main screen)
│   ├── panel_manager.ts        Pure-data panel state (positions, sizes, topics)
│   ├── video_panel.ts          VideoPanel (Three.js mesh + JPEG ingestion)
│   ├── texture_uploads.ts      Заливки текстур в начале кадра (планировщик, §6.1)
│   ├── lidar_overlay.ts        LiDAR points on the floor
│   ├── lidar_payload.ts        LiDAR wire-format decoder
│   ├── status_hud.ts           Таблица статуса над экраном-стеной: разбор robot_status и рисование (§7.4)
│   ├── status_cells.ts         Таблица статуса: шесть ячеек, раскладка, кегли — чистая логика (§7.4)
│   ├── tts_picker_menu.ts      TTS picker: 3D-меню голосов (AV-27)
│   └── bridge_assets.ts        CC0 GLB + HDR loader (DRACO + KTX2 + Meshopt)
├── input/
│   ├── teleop_fsm.ts           FSM: idle → armed → emergency
│   ├── teleop_config.ts        XR button indices (oculus-touch-v2)
│   ├── desktop_teleop.ts       WASD/Space/E → teleop_fsm
│   ├── xr_teleop.ts            XR controllers → teleop_fsm
│   ├── xr_haptics.ts           Отклик контроллера на события руля (§5.2.1)
│   └── voice_capture.ts        Mic PCM 16 kHz → WSS VOICE_AUDIO
├── wire/
│   ├── connection.ts           WSS client (HELLO/WELCOME/subscribe/binary)
│   ├── protocol.ts             Binary frame codec
│   ├── msgpack.ts              Минимальный msgpack-декодер (robot_status)
│   └── messages.ts             JSON_CMD/JSON_EVENT TypeScript types
└── ui/
    ├── loading_screen.ts       Async-asset loading overlay
    ├── error_overlay.ts        Disconnect-watchdog overlay (>5s)
    ├── help_overlay.ts         H-key hotkey cheat sheet
    └── mode_manager.ts         Client UI-state store (voice mode / armed)
```

Каждый модуль — **pure logic** (тестируется без Three.js / DOM), либо
**Three.js scene-graph** (тестируется с jsdom + mock-Three). `main.ts`
склеивает всё в один bootstrap-pipeline.

---

## 3. Lifecycle / Boot order

```
window.DOMContentLoaded
    ↓
entry.ts: find DOM elements (canvas, pin-overlay, status, help-toggle, body)
    ↓
main.ts bootstrap(opts)
    │
    ├─ Создать Phase 2.3 overlays:
    │   • loading_screen (на body)
    │   • error_overlay + DisconnectWatchdog (5 s threshold)
    │   • help_overlay (H key + help-toggle button)
    │   • mode_manager (UI-state стор)
    │
    ├─ CaptainBridge.createCaptainBridge({ canvas, enableXr: true })
    │   • THREE.WebGLRenderer
    │   • Scene: ambient + dir light, fog, floor, grid
    │   • PerspectiveCamera (70°, pos (0, 1.6, 0))
    │   • PanelManager.resetLayout() — боковые panels (±75°)
    │   • mainScreen (front wall screen для MAIN_SCREEN_TOPIC)
    │
    ├─ bridge.loadEnvironment()             ← Promise<BridgeAssetHandle>
    │     loading.watch(promise, "Loading environment…")
    │     (success → loading.hide(); fail → loading.fail(reason))
    │
    ├─ TeleopFSM, DesktopTeleop, XrBootstrap, VoiceCapture
    │   • register XR controllers (когда ready)
    │
    ├─ World rAF loop: teleop loop + render loop
    │
    └─ PIN form submit handler
        ├─ validate 6-digit PIN
        ├─ Connection.open()      ← onStateChange('connected' → watchdog.markConnected)
        └─ autoEnterVr()          ← requestSession в user-activation submit
```

LIFECYCLE invariants:

1. **Overlays создаются ДО loadEnvironment** — иначе loading-screen не успеет
   перекрыть canvas.
2. **PIN submit → Connection.open + autoEnterVr атомарны** — WebXR
   `requestSession` требует user-activation ЖЕСТКО в submit-handler,
   иначе браузер отклонит (Quest Browser 2026+).
3. **`session.requestAnimationFrame` обязателен в VR** — `window.rAF`
   заморожен immersive-сессией.
4. **`exitVr()` сбрасывает arm/voice state** — иначе grip-стейк останется
   «зажатым» после выхода из VR.

---

## 4. Scene graph

```
THREE.Scene
├── AmbientLight (0xffffff, 0.6)
├── DirectionalLight (0xffffff, 0.4, pos (2,4,1))
├── Floor (MeshStandardMaterial, 20x20, color #14181f)
├── GridHelper (20x20, color #444a52/#2a2f36)
├── CC0 environment (Phase 2.1)
│   ├── bridge_floor.optimized.glb
│   ├── bridge_walls.optimized.glb
│   ├── bridge_props.optimized.glb
│   ├── bridge_nav.optimized.glb         (navmesh / walkable regions)
│   ├── bridge_occluders.optimized.glb   (occluder meshes)
│   └── bridge_env_1k.hdr                (не грузится: IBL выключен, см. §4.2)
├── PanelManager.panels: 1× VideoPanel (SIDE_PANEL_ANGLES_DEG)
│   └── angle +108° from "forward" → camera_oak_depth
├── mainScreen: VideoPanel (front wall, MAIN_SCREEN_TOPIC = camera_rear)
├── ceilingScreen: VideoPanel (над головой, camera_ceiling)
├── TARS 1 / TARS 2: крылья по бокам экрана-стены (текст и метрики)
├── consoleRig: Group — пульты, едет по высоте за глазами оператора (§4.1)
│   ├── «ГОЛОС»  (voice_pipeline_panel.ts)  азимут −38°
│   ├── «РЕЖИМЫ» (supervisor_panel.ts)      азимут +38°
│   ├── «ПОТОКИ» (streams_panel.ts)         азимут +98°
│   ├── в каждом пульте — кнопка «СКРЫТЬ» (console_fold.ts, правый верхний угол)
│   └── вкладки «ПОКАЗАТЬ …» — на месте кнопки, видны, пока пульт скрыт
├── LiDAR overlay (Group в центре робота: Points на плоскости луча
│      y=0.4765 м + вертикальный «занавес» до пола)
├── VR controller visuals (только в WebXR)
├── Arm-state HUD (text-sprite справа вверху на стене)
├── Status HUD (text-sprite слева вверху: BAT / WIFI / SPD / RTT / MODE)
├── Hover frame (hover_frame.ts: рамка на кнопке под лучом)
└── TTS picker menu (AV-27: header + строки голосов + APPLY/STOP/CLOSE + footer,
       renderOrder 20 — поверх видеопанелей)
```

LiDAR строится от начала координат сцены — это `base_link` робота, то есть
пол ровно под оператором. Точки лежат на реальной высоте плоскости луча N10
(0.4765 м, `rob_box.xacro:338`), с учётом смещения лидара на 0.17 м назад.
ROS→сцена: «вперёд робота» (+x REP-103) = −Z сцены, «влево» (+y) = −X.
Точки рисуются без тумана и поверх геометрии комнаты (`alwaysVisible`),
потому что скан достаёт до 10 м, а виртуальная комната ~7×8 м.

`camera_oak_color` (0x1003) на панель не выводится: это тот же сенсор, что
и на экране-стене (`camera_rear` = 0x1001 через ROS). Панель глубины стоит на
+108° — за крылом ТАРС 2 (его сектор 34°…88°).

**У каждой камеры своё место, выбора потока нет (issue #5750).** Камер у робота три: цветная — на экране-стене,
потолочная — над головой, глубина — на боковой панели. До 14.12.2026 нажатие на боковую панель открывало меню
всех видеопотоков из `stream_list`, и ни один вариант, кроме самой глубины, не работал: у `camera_front` и
`camera_oak_color` нет источника (консоль подтверждает подписку, кадров нет), а кадры `camera_rear` и
`camera_ceiling` уходят только своему экрану — на панели замирал последний кадр глубины. Меню убрано: нажатие на
видеопанель ничего не выбирает, панель двигают перетаскиванием. Если в сохранённой раскладке на боковой панели
остался другой поток, при загрузке ей возвращается глубина, а место и размер, заданные оператором, остаются
(`restrictPanelTopics`, `scene/panel_layout_store.ts`). Появится четвёртая камера — ей нужно своё место в сцене,
а не строка в меню.

Camera: `PerspectiveCamera(70°, aspect, 0.05, 50)` в позиции
`(0, 1.6, 0)` — высота глаз ~1.6 м. Y-offset для panels — та же высота
(см. `panel_manager.ts: panelYOffset = 1.6`).

### 4.1 Пульты: где стоит управление (issue #5550)

> **Состояние.** Раскладка, вёрстка трёх пультов и их сворачивание проверены числами (тесты) и снимками симулятора
> на ПК. **В шлеме не проверены.**

![Пульты мостика: снимки симулятора](img/captain-bridge-consoles.jpg)

До 12.12.2026 панели управления висели за спиной оператора: «ГОЛОС» на −100°, «РЕЖИМЫ» на −145°, «ПОТОКИ»
на +145°, все в 2,4 м. Чтобы нажать кнопку, оператор оборачивался. Текст был около 11 dmm. Панель «РЕЖИМЫ»
была скрыта и открывалась только клавишей `M` — в шлеме её нельзя было открыть вовсе.

dmm — миллиметр на расстоянии 1 м: размер в миллиметрах, делённый на расстояние в метрах.

**Правила, по которым стоят пульты** (источники — в конце раздела):

| Правило | Значение | Как выполнено |
|---|---|---|
| Видео — в центре, управление — в нижней периферии | — | пульты стоят ниже экрана-стены и крыльев ТАРС |
| Расстояние до интерфейса | 1–2 м, не ближе 0,5 м | 1,2 м от глаз (`CONSOLE_DISTANCE_M`) |
| Панель перпендикулярна взгляду | — | пульт наклонён к глазам (`consolePose`, `faceEye`) |
| Поворот головы | удобно ±30°, предел ±55° | «ГОЛОС» −38°, «РЕЖИМЫ» +38°; «ПОТОКИ» +98° — сбоку |
| Взгляд вниз | удобно до −12°, предел −40° | полоса пульта −22°…−60°: нижняя треть — за пределом, туда смотрит луч, а не глаза |
| Цель для луча | от 64 dmm | «ГОЛОС»: 65–80 dmm; «РЕЖИМЫ»: 86–90 dmm; кнопка «СКРЫТЬ» и вкладка «ПОКАЗАТЬ …»: 67 dmm; «ПОТОКИ»: 66–69 dmm (цель больше нарисованной кнопки, см. ниже) |
| Текст | 20–24 dmm | «ГОЛОС»: подписи 22–24 dmm, подсказки 20 dmm; «РЕЖИМЫ»: подписи 28 dmm, подсказки 20 dmm, баннер отказа 22 dmm; «ПОТОКИ»: подписи 22 dmm, цифры трафика 20 dmm |

**Что где.** Спереди — то, что нужно в каждом сеансе: слева речь («ГОЛОС» под консолью ТАРС 1), справа управление
(«РЕЖИМЫ» под метриками ТАРС 2). «ПОТОКИ» настраивают раз за сеанс, под канал связи: они стоят сбоку справа, под
видеопанелью глубины. Центр свободен — там пол перед роботом: карта, лидар, цель навигации.

**Почему не три пульта в ряд.** Пульт наклонён, и его нижняя кромка ближе к оси оператора, чем верхняя. По азимуту
пульт занимает ±16° у верхней кромки и ±27° у нижней. Три пульта через 38° перекрывались бы нижними углами
(тест `would overlap if all three stood in a row`).

**Высота: якорь глаз.** Экраны стоят в 4 м: лишние 40 см роста сдвигают их на 6°. Пульт стоит в 1,2 м — те же 40 см
сдвигают его на 18°, и у сидящего оператора он закрыл бы низ экранов. Поэтому пульты собраны в группу `consoleRig`,
и она едет по высоте за глазами (`updateEyeAnchor`):

- после входа в шлем первая устойчивая высота глаз принимается точно;
- дальше группа идёт за глазами, только если они ушли больше чем на 25 см и держатся там 1,5 с (сел, встал);
  наклон к пульту её не двигает;
- высоты вне 0,9–2,0 м (шлем на столе, потерян пол) пропускаются;
- группа доезжает плавно, без скачка.

**Меню над пультом.** Меню выбора голоса открывается над пультом «ГОЛОС», как экран над клавиатурой: вертикально,
от кромки пульта вверх. Оно ужато так, что самый длинный список кончается на +22° (`consoleMenuPlacement`).

**Содержимое «РЕЖИМОВ».** Панель была скрыта, и её вёрстку никто не видел: кнопки «руль» лежали под тумблером
диалога, строка «голос» уходила за край канваса. Теперь ряды идут один за другим; тест держит «все кнопки на
канвасе и не пересекаются». Кнопок режима три — по режимам, которые принимает супервизор (`WIRE_MODES`).
«Только рулю» и «Только голос» убраны: на них супервизор всегда отвечал `bad_request`.

**Указатель.** Три правки, без которых пульты не работали бы:

- рамка наведения берёт размер кнопки в её собственной плоскости (`hover_frame.ts`); раньше — мировой bbox, и на
  наклонённой панели рамка не совпадала с кнопкой;
- нажатие в угол кнопки — клик; раньше угол (12 % × 12 %) у любой цели считался ручкой изменения размера, и клик
  пропадал;
- порог «клик или перетаскивание» считается на сфере той цели, которую нажали; раньше — на сфере прошлого захвата.

**Вёрстка «ГОЛОСА».** Канвас пульта — 512×640, один пиксель на нём — 1,08 dmm. Норму дают 60 px на цель и 19 px
на строку текста, и под это пульт пересобран: тумблеры STT и LLM стоят в одном ряду в порядке пути реплики, выбор
голоса — строкой ниже; «Без стиля» — первая ячейка сетки стилей (рамкой, а не заливкой: это выход из переписывания,
а не ещё один стиль); языки — одним рядом. Раньше канвас был 744 px с рядами по 40–44 px: цели 37–41 dmm, подписи
15 dmm, подсказки 11 dmm. Тест держит «каждая кнопка от 64 dmm по высоте и ширине, весь текст от 20 dmm».

**Стиль и язык — две независимые оси** (issue #5680, `state/voice_style.ts`). Выбрал язык, отличный от своего, —
робот сразу переводит, стиль для этого не нужен; стиль накладывается поверх («По понятиям» + HI — по понятиям на
хинди); «Без стиля» на своём языке — дословно, без LLM. Отдельной кнопки «Перевод» в сетке стилей нет: перевод — это
выбор языка, а пресет `translate` клиент шлёт сам, когда язык выбран без стиля. Подпись тумблера LLM говорит, что
ступень делает: «дословно», «перевод: HI», «стиль», «стиль + перевод: HI». Тумблер выключает ступень, не стирая
выбора: выбранные стиль и язык остаются на пульте жёлтыми — выбраны, но не применяются. Раньше перевод был одним из
стилей, «Без стиля» выключал LLM целиком, а выбор языка включал LLM с последним стилем — оператор, выбравший язык,
получал дословный повтор либо переписывание вместо перевода.

**Сворачивание пультов** (`console_fold.ts`). Пульт закрывает пол за собой: цель навигации туда не поставить, карту и
лидар за ним не видно. У каждого пульта в правом верхнем углу, в строке заголовка, стоит кнопка «СКРЫТЬ» — там же,
где у окна кнопка закрытия. Пульт скрыт — на её месте остаётся вкладка «ПОКАЗАТЬ ГОЛОС / РЕЖИМЫ / ПОТОКИ». Луч после
нажатия остаётся на вкладке: вернуть пульт — второе нажатие, руку двигать не нужно.

- Над верхней кромкой вкладке места нет: у «ГОЛОСА» и «РЕЖИМОВ» там рамка экрана-стены и крылья ТАРС. Поэтому кнопка
  и вкладка стоят внутри прямоугольника пульта, а заголовки пультов оставляют под кнопку место (`consoleHideRectPx`).
- Кнопка «СКРЫТЬ» — дочерний меш пульта: она едет с ним при перетаскивании («ГОЛОС») и прячется вместе с ним.
  Вкладка живёт рядом и встаёт туда, где пульт стоит сейчас.
- Что скрыто, запоминается в `localStorage` (`rob_box_quest.console_folds.v1`): оператор, убравший «ПОТОКИ», не
  убирает их заново в каждом сеансе. Сброс раскладки (`R`) показывает все пульты.
- На десктопе клавиши `M` («РЕЖИМЫ») и `P` («ПОТОКИ») идут тем же путём, что и луч.

До этого в шлеме убирались только «ПОТОКИ» — вкладкой над пультом; у «ГОЛОСА» и «РЕЖИМОВ» способа не было.

**Вёрстка «ПОТОКОВ» и «РЕЖИМОВ».** Те же 512×640 и 1,08 dmm на пиксель. В «ПОТОКАХ» восемь строк, и на строку
остаётся 61 px: нарисованная кнопка — 57 px (61 dmm), ниже нормы. Поэтому цель для луча больше кнопки: она занимает
весь шаг строки, цели соседних строк стыкуются без зазора (66 dmm); цель профиля тянется вниз, в зазор перед строками
(69 dmm). Рамка наведения показывает цель, а не кнопку. Цифры трафика — 19 px вместо 14 (20 dmm вместо 15), под них
отдана ширина за счёт колонок имени и частоты. В «РЕЖИМАХ» подсказки под кнопками — 19 px вместо 17, баннер отказа —
20 px вместо 16; самая длинная подсказка ужимается по ширине кнопки на 4 %. Тесты держат «каждая цель от 64 dmm,
цели не пересекаются между собой и с кнопкой „СКРЫТЬ“, весь текст от 20 dmm» для всех трёх пультов.

Таблица статуса над экраном-стеной (#5762): шесть значений вместо двенадцати, подписи 45 px — 20 dmm, значения
58 px — 26 dmm (пиксель канваса с места оператора — 0,45 dmm); состав и правила — §7.4.

**Что не сделано (#5550).** Текст консоли ТАРС мельче 20 dmm. Имена потоков на пульте «ПОТОКИ» — служебные
(`camera_rear`, `map_2d`), а не слова для оператора.

Источники правил:

- Google I/O 2017, «Designing Screen Interfaces for VR»: https://www.youtube.com/watch?v=ES9jArHRFHQ
- Mike Alger, «Visual Design Methods for VR»: https://aperturesciencellc.com/vr/VisualDesignMethodsforVR_MikeAlger.pdf
- Meta, spatial-layout: https://github.com/meta-quest/agentic-tools/blob/main/skills/hz-immersive-designer/references/spatial-layout.md
- Meta, Hands UI best practices: https://developers.meta.com/vr/design/hands-ui-best-practices/

### 4.2 Окружение грузится без остановки кадра (issue #5579)

Модели окружения (`bridge_assets.ts`) качаются с открытия страницы. По локальной сети они приходят раньше, чем оператор
введёт PIN; по медленному каналу (туннель, интернет) — уже во время сеанса. Всё, что в сеансе занимает главный поток, —
это рывок картинки и тишина в канале: ping и команды руля живут в том же потоке. Без команд руль на сервере гаснет
через 0,5 с, а сторож сеанса рвёт соединение после 1,5 с без ping (до 14.12.2026 — после 0,6 с, issue #5579).

Замер в симуляторе на ПК: ответ на первый запрос цепочки моделей задержан на 8 с, чтобы их разбор пришёлся на сеанс и
не смешивался с первым кадром (по два прогона):

| | Дыра в таймере 100 мс в момент прихода моделей | Длинные задачи в этот момент |
|---|---|---|
| до #5582 | **790 мс** и **511 мс** | 452 + 268 мс; 281 + 144 мс |
| после | нет (порог записи 180 мс) | 65 мс; 51 + 50 мс |

Профиль CPU первых 10 с, синхронная компиляция шейдеров three.js (`onFirstUse`):

| Когда | Было | Стало |
|---|---|---|
| первый кадр сцены (до входа в консоль) | 795 мс | 746 мс — не менялось |
| карта окружения из HDR (PMREM) | 249 мс | 0 — HDR не грузится |
| первый кадр с моделями окружения | 353 + 48 мс | 115 + 42 мс |
| шейдеры, собранные в кадре после входа (счёт `linkProgram`) | 2 программы; ожидание готовности 180–228 мс | 0 программ; 38–43 мс |

- **HDR не грузится.** `bridge_env_1k.hdr` (1,7 МБ — больше всех моделей вместе) скачивался, разбирался и превращался в карту
  окружения, которую никто не использует: IBL выключен, потому что яркий HDR засвечивал металлические стены. Включить —
  `loadHdr: true`.
- **Шейдеры моделей компилируются до показа** (`addPrecompiled`): модель попадает в сцену после `renderer.compileAsync` —
  драйвер компилирует в фоне (KHR_parallel_shader_compile), кадр не ждёт. Всё, что меняет вариант шейдера (`transparent`),
  выставляется до компиляции. Если компиляция упала или не уложилась в 4 с, модель добавляется как есть.
- **Шейдер карты пола и эмблемы собирается до входа** (`floor_overlay.ts`). Раньше их материалы до первой картинки были
  скрыты и без текстуры, и программа собиралась с первой картой с робота — в первые секунды каждого сеанса. Теперь оба
  материала с первого кадра стоят в сцене с прозрачной заглушкой 1×1 (`transparentPixel`), и с приходом картинки меняется
  только текстура. Рисуются в один проход (`forceSinglePass`): у прозрачного двустороннего материала два прохода — это
  две программы и пересчёт ключа программы дважды за кадр.

Правило на будущее: материал, который покажут позже, должен с первого кадра стоять в сцене в конечном варианте шейдера
(те же признаки: текстура, прозрачность, сторона, туман), а появляться — сменой текстуры или прозрачности. Скрытый
материал three.js не компилирует, и его программа соберётся в кадре первого показа.

**В шлеме не измерено.** У Quest графический процессор слабее, и паузы там длиннее; насколько — покажет замер в шлеме.
Фоновая компиляция опирается на `KHR_parallel_shader_compile`; есть ли расширение в браузере Quest — не проверено.
Первый кадр сцены по-прежнему компилирует шейдеры синхронно, но это до входа в консоль. То, что появляется по действию
оператора (меню потоков, выбор голоса), может собрать новую программу при первом показе, если такого варианта шейдера в
сцене ещё не было, — не измерено.

---

## 5. State machines

### 5.1 Connection lifecycle (`wire/connection.ts`)

```
   ┌─ idle ─┐
   │        ↓
   │   connecting ─── HELLO sent
   │        ↓
   │   authenticating ── wait WELCOME
   │     ↓          ↓
   │  connected   auth_failed (close socket, PIN overlay reopens)
   │     ↓
   │  reconnecting (exponential backoff 1→30 s)
   │     ↓         ↓
   │  connected   closed (финал)
   ↓
  disposed
```

Each transition emits `onStateChange`. Phase 2.3 wires `error_overlay`
через `DisconnectWatchdog`: при `reconnecting` стартует 5-секундный
таймер, по истечении — `error_overlay.show("Connection lost", "{N}s…")`.
При восстановлении (`connected`) — `error_overlay.dismiss()`.

**Один сокет и одна пауза на один разрыв (issue #5579).** Поводов переподключиться два: сервер закрыл сокет
(его сторож сеанса, код 4002) и сторож клиента — от сервера 0,8 с нет ничего. При заминке сети приходят оба.
Правила:

- сторож клиента сам бросает молчащий сокет (`close(4000, "client_watchdog")`) и снимает его ping;
- у каждого сокета свой номер поколения: события брошенного сокета (сообщения, `close`, запоздалое `open`)
  текущего не касаются; брошенный сокет, который всё-таки открылся, закрывается без HELLO;
- переподключение назначается один раз: второй повод не ставит второй таймер и не удлиняет паузу;
- пауза растёт (1 → 30 с) только от неудачной попытки к следующей; после WELCOME отсчёт снова с секунды.

До правки сокет после срабатывания сторожа клиента оставался открытым. Сервер закрывал его своим сторожем, это
закрытие назначало второе переподключение: два сокета разом, под брошенный сервер держал сеанс и рвал его, каждое
такое закрытие обнуляло живой сокет и удваивало паузу. Вход в консоль робота 12.12.2026 в 17:54Z: после заминки
сети — пять поводов подряд с паузами 1, 2, 4, 8 и 16 с, последние 16,5 с оператор ждал связи.

Замер на консоли площадки (katana, родной образ, без робота): туннель с ПК заморожен на 1,3 с посреди сеанса.

| | от «RECONNECTING…» до «CONNECTED» | поводов переподключения в журнале клиента |
|---|---|---|
| клиент из образа `dev-c483e5c` | 2,9 с | 2 (`attempt 2, next 2000ms`) |
| клиент с правкой | 1,1 с | 1 (`attempt 1, next 1000ms`) |

В шлеме не проверено.

### 5.2 Teleop FSM (`input/teleop_fsm.ts`)

```
idle ─[deadman=true]→ armed ─[tick]→ emits teleop_twist @ 30 Hz
                                 ↓
                          triggerEmergency()
                                 ↓
                          emergency (one-shot)
                                 ↓
                          armed (auto-release after 1 s)
```

`deadman` — флаг, который должен быть `true` на каждом `teleop_twist`,
иначе сервер игнорирует пакет (страховка от «отпустил grip, пакет
пришёл позже»).

#### 5.2.1 Отклик контроллера на события руля (`input/xr_haptics.ts`, issue #5550)

Плитка TELEOP висит над экраном-стеной, выше удобной зоны взгляда, а оператор в езде смотрит на видео. Руль у него
снимают без спроса несколько раз за сеанс (сторож арбитра 0,5 с и заминки сети, #5579). О руле сообщает ещё и рука,
которая щёлкает стиком (правая, `DEFAULT_BINDINGS.armHandedness`):

| Событие | Толчок | Когда |
|---|---|---|
| руль взят | короткий: сила 0,6, 60 мс | плитка перешла в `ARM` — арбитр подтвердил руль |
| руль потерян | долгий сильный: 1,0, 380 мс | взвод снят не оператором: руль снят, связь прервалась, заявка осталась без ответа |
| клик отклонён | средний слабый: 0,35, 200 мс | взвода не было, и клик его не поставил: руль у другого или неизвестен |

Оператор сам снял взвод кликом — отклика нет. Каждый отклик — один вызов привода (`hapticActuators[0].pulse`, у
настольного Chrome — `vibrationActuator.playEffect`), без таймеров. Привода нет — молча ничего не происходит.

Проверено в эмуляторе шлема (IWER) против стенда: толчки приходят по одному на событие, с названными силой и
длительностью. **В настоящем шлеме не проверено**: ощущаются ли три толчка как разные и не мешает ли долгий — скажет
только оператор.

### 5.3 Voice mode state (`ui/mode_manager.ts`)

```
       ┌───────── off ─────────┐
       ↓                       ↑
   radio ──────→ robot_voice ──┘
  (правый grip)   (левый grip → STT → LLM → TTS)
```

Управляется XR-контроллерами (grip-кнопки). Приоритет: `robot_voice`
> `radio` если оба зажаты (робот-голос интереснее с т.з. demo-flow).
Edge-triggered — клиент шлёт `voice_ptt_start{mode}` / `voice_ptt_stop{mode}`.

Перед `voice_ptt_start{robot_voice}` клиент обязан отправить
`voice_mode{mode:"ttts_proxy"}` — иначе supervisor не переключит
`voice_input_mode=respeaker` → STT не услышит (ADR-0028 §5).

### 5.4 Panel manager (`scene/panel_manager.ts`)

Не state-machine в строгом смысле — pure-data store:

```
resetLayout() → создать panels по углам из опции angles (дефолтные topics)
createPanel(topic, pos, facing) → новый panel
movePanel(id, pos) → обновить position (с clamping)
resizePanel(id, size) → обновить size
deletePanel(id) → удалить
setTopic(id, topic) → поменять topic (триггерит set_panel_topic по WSS)
list() / get(id) → queries
```

Persistence: layout в localStorage НЕ сохраняется (дропнут в `d6548abb
refactor(quest): drop lil-gui and orphaned voice/layout modules`). Каждый
вход — дефолтная раскладка. Wave 3.B добавит persistence
(`rob_box_quest.panel_layout.v1`) и drag/resize панелей.

---

## 6. WebXR session lifecycle

```
PIN submit (user-activation!)
    ↓
xr.isSupported("immersive-vr")  ← Promise<boolean>
    ↓ true
xr.requestSession("immersive-vr")  ← Promise<XRSession>
    ↓
xr.bindSession(session)
session.addEventListener("inputsourceschange", refreshCache)
bridge.attachXrSession(session)  ← stereo renderer, controllers overlay
    ↓
session.requestAnimationFrame(xrFrame)  ← teleop + render loop
    ↓ user presses Meta button / endSession()
xr.endSession()
    ↓ finally
session.cancelAnimationFrame(xrRafId)
modeManager.setTeleopState("disarmed")
applyVoicePtt(false, false)
xrTeleopHandle.destroy()
```

Invariants:
- В immersive-vr `window.requestAnimationFrame` НЕ работает. Используется
  только `session.requestAnimationFrame`.
- Текстуры заливаются в начале кадра, до `renderer.render()` (§6.1).
- `inputsourceschange` событие обязательно для refresh контроллеров —
  иначе после добавления/удаления controller он «застревает».
- `xr.endSession()` ВСЕГДА в try/finally, иначе контроллер-стейк не
  очистится и grip останется «зажатым».

### 6.1 Кадр: заливки текстур — до отрисовки (issue #5539)

Один кадр — функция `renderFrame()` в `scene/captain_bridge.ts`, общая для
десктопного цикла и цикла XR:

```
tickFps()            анимация панелей; панели помечают текстуры
uploads.flush()      все заливки текстур на GPU — пока в кадре ничего не отрисовано
renderer.render()    отрисовка; текстуры внутри неё не заливаются
```

Почему порядок такой. three.js заливает изменившуюся текстуру лениво — в
момент привязки материала, то есть между draw-вызовами. В VR глаза
рисуются по очереди, сначала левый, и все ленивые заливки кадра
приходятся на его проход. Буфер кадра XR на Quest — с MSAA; заливка
вперемешку с draw-вызовами на мобильном GPU даёт мерцание (three.js
#33458, #29294). У оператора это рябь в левом глазу (#2144, #5539).

Правила для кода сцены (`scene/texture_uploads.ts`):

- Панель не пишет `texture.needsUpdate = true`. Она зовёт
  `markTextureDirty(texture)`; кадр камеры и карта идут через
  `requestTextureUpload(texture, bytes, prepare)` — источник в текстуру
  подставляется в момент заливки. Тест-сторож
  (`tests/texture_uploads.test.ts`) падает на `needsUpdate` мимо планировщика.
- Бюджет заливки — 2 МБ на кадр, но не меньше одной текстуры. Очередь идёт
  по времени первой заявки.
- Прогрев `warmSceneTextures()`: всё, что ещё не на GPU, заливается сразу, а
  не при первом повороте головы к панели. Зовётся в первом кадре, затем раз
  в 90 кадров (меню и панели, созданные на ходу), перед первым кадром
  сессии VR и после загрузки окружения.
- Счётчик `uploadStats().lateUploads` считает заливки, пришедшиеся на
  `renderer.render()`. Должен быть 0. В браузере (и на шлеме через
  удалённые DevTools): `__robBoxBridge.uploadStats()`, в симуляторе —
  `__robBoxSim.uploadStats()`.

Замер симулятора 12.12.2026 (ПК, не шлем; простаивающий мостик, 20 с):
заливок после начала отрисовки кадра было 28,1 в секунду, стало 0.

### 6.2 Панели перерисовываются по изменению (issue #5539)

Перерисовка canvas — это заливка всей его текстуры. Поэтому:

| Панель | Правило |
|---|---|
| Консоль ТАРС 1 (`tars1_text_panel.ts`) | Слои. Основа 1280×720 (рамка, «служебное», «контекст») перерисовывается, когда сменились строки справа. Персонаж — четыре меша, поза и яркость без текстур. Подпись состояния — узкая текстура. Строка консоли — своя текстура 1280×28; печать реплики трогает одну строку и не чаще 25 раз в секунду. Курсор — меш, мигает видимостью |
| Таблица статуса (`status_hud.ts`) | Та же картинка — без перерисовки. Плавные показатели (заряд, задержка, кадры, ход) — не чаще раза в секунду. Руль, тревога, навигация, аварийный стоп — сразу |
| «ПОТОКИ» (`streams_panel.ts`) | Скрытая не перерисовывается; видимая — когда изменились цифры |
| Видеопанели (`video_panel.ts`) | Кадр всегда идёт `ImageBitmap` прямо в текстуру. Подпись топика — отдельный меш со своей текстурой |

Новая анимация на панели делается мешем или отдельной малой текстурой, а
не перерисовкой всего canvas панели.

Замер симулятора 12.12.2026 (ПК, не шлем), заливки canvas-текстур панелей
без кадров камер: в покое было 25,9 МБ/с, стало 3,2 МБ/с; пока ТАРС печатает
реплику — было 61,2 МБ/с (консоль 1280×720 в каждом кадре), стало 7,7 МБ/с.

Не покрыто: буферы геометрии (точки лидара, путь Nav2) обновляются внутри
`render()`, как раньше. На шлеме порядок не измерен.

---

## 7. Phase 2.3 UX overlays (NEW)

Phase 2.3 добавил три overlay-модуля + один client-side state store:

### 7.1 Loading screen

Показывается с момента bootstrap до завершения `bridge.loadEnvironment()`
(CC0 GLB). Содержит spinner + текст. `minVisibleMs=250` чтобы не
мигать на быстром кеше. При ошибке загрузки — текст становится красным,
spinner останавливается.

### 7.2 Error overlay + Disconnect watchdog

`error_overlay` — UI-карточка с headline + detail + dismiss button.
`DisconnectWatchdog` — обёртка, которая показывает overlay через **5 секунд**
после `markDisconnected()`. До этого пользователь не видит UI-тревоги —
только `status: RECONNECTING…`. Если reconnect успешен за 5 с —
overlay вообще не появляется. Это снижает «flapping» тревогу при
кратковременных сетевых разрывах.

При `closed` (финал, не reconnect) — overlay показывается сразу, без
5-секундного порога.

### 7.3 Help overlay (H key)

Список горячих клавиш, сгруппированный по `Desktop` / `WebXR` / `Global`.
Тогглится клавишей `H` или кликом по `?`-кнопке в HUD. Закрывается
повторным `H`, `Escape`, или кликом вне карточки.

Игнорирует `H`/`Esc` когда фокус в `<input>` / `<textarea>` /
`contenteditable` — иначе H печаталась бы в PIN-инпуте.

### 7.4 Таблица статуса (#5762)

Полоса над экраном-стеной, левый слот HUD-полосы: спрайт 3,0 × 0,5 м в 4,33 м от глаз, канвас 1536×256 — один пиксель
канваса с места оператора 0,45 dmm. Шесть ячеек, два ряда по три; подписи 45 px (20 dmm), значения 58 px (26 dmm).
До #5762 ячеек было до двенадцати в четыре колонки — подписи 12 dmm, значения 17 dmm при норме текста от 20, — и
половина повторяла пульты или была написана словами разработчика (`FLOOR T: my`, `TELEOP: idle`).

| Ячейка | Что показывает | Источник | Нет источника |
|---|---|---|---|
| `РУЛЬ` | `МОЙ` / `СВОБОДЕН` / `ЗАНЯТ`; при аварийном стопе — `СТОП`; сервер без арбитра — `БЕЗ АРБИТРА` | руль у арбитра (`STATE_UPDATE`), `robot_status.mode` | `?` |
| `СВЯЗЬ` | задержка до консоли, мс | ping → pong (эхо `ts_ms`) | `—` до первого pong |
| `ЗАРЯД` | проценты, иначе вольты | `robot_status.battery_pct`, `battery_v`; узел консоли берёт заряд из `/battery_state` (#5558) | `—` |
| `ХОД` | скорость, м/с | `robot_status.vel_linear` (из `/odom`) | `—` |
| `WI-FI` | уровень сигнала робота, дБм | `robot_status.wifi_rssi` | `—` |
| шестая | `ЦЕЛЬ` — строка навигации, пока она есть; иначе `СБОРКА старая` — страница устарела (#5721); иначе `КАДРЫ` — кадров в секунду в шлеме | `nav/nav_state.ts`, сверка сборки, счётчик кадров | `—` |

Цвет значения: зелёный / жёлтый (Wi-Fi ≤ −75 дБм, связь ≥ 200 мс, кадры < 30, руль занят) / красный (заряд ≤ 20 %,
связь ≥ 400 мс, кадры < 15, аварийный стоп) / серый (нет источника). Прочерк вместо нуля намеренно: «0 %» и «нет
данных о заряде» — разные вещи.

Правила раскладки (`layoutStatusCells`):

- **Длинная цель** («НЕ ДОЕХАЛ: 5.4 м», «НЕ ПРИНЯТО: руль у другого») и на наименьшем кегле в одну колонку не влезает —
  она занимает две, Wi-Fi на это время уступает место. Значение ужимается не ниже 45 px; не влезло — хвост обрезается.
- **Тревога** (`robot_alert`, «нет связи с консолью», «робот не отвечает») встаёт плашкой на место второго ряда во всю
  ширину, текст 58 px. Первый ряд — руль, связь, заряд — остаётся в полный размер: раньше строка тревоги сжимала всю
  таблицу до 8–12 dmm как раз тогда, когда оператор на неё смотрит.
- Тревога уровня `error` стоит, пока активна. Предупреждение (`warn`: заряд, слабый Wi-Fi) закрывает второй ряд 8 с
  и уступает ему место — под плашкой живые значения, — а пока оно активно, кант таблицы жёлтый. То же предупреждение,
  присланное ещё раз, отсчёт не начинает заново.

Из таблицы ушли: режим аватара (он на пульте «РЕЖИМЫ»), руль голоса (плитка «ГОЛОС»), трафик (пульт «ПОТОКИ»),
режим телеопа (слит с ячейкой «РУЛЬ»).

Перерисовка: только когда картинка изменилась; плавные показатели — не чаще раза в секунду, срочное (руль, тревога,
навигация, аварийный стоп) — сразу (§6.2).

Что показывать и где — чистые функции `formatStatusCells`, `layoutStatusCells`, `fitText`, `plaqueCoversRow`
(`scene/status_cells.ts`, тесты без Three.js и canvas, в том числе «кегль с места оператора не мельче 20 dmm»).
Рисование и разбор payload (`parseRobotStatus` поверх минимального msgpack-декодера `wire/msgpack.ts`) —
`scene/status_hud.ts`.

### 7.5 Mode manager (client UI-state)

Маленький observable-стор:
- `voiceMode: "off" | "radio" | "robot_voice"`
- `teleopState: "disarmed" | "armed"`
- `currentVoice: string | null`
- `currentPreset: VoicePreset | null`

Используется в `main.ts` для синхронизации UI-state с реальным
arm-стейтом и voice-режимом. `currentVoice` / `currentPreset` наполняются
из серверных `voice_list.active_voice` и `voice_set_ack` (AV-27) — клиент
своё значение не выдумывает; до ответа сервера там `null`, и picker
показывает прочерк.

### 7.6 TTS picker (AV-27, 3D-меню выбора голоса)

Точка входа — строка **ГОЛОС** на пульте «ГОЛОС» (`openTtsPickerNearPipeline`):
меню встаёт над пультом (§4.1). В VR клавиатуры нет, поэтому вход обязан быть
кликабельным объектом; на десктопе дополнительно работает клавиша **V** — она
открывает меню у экрана-стены.

Пять состояний (`state/tts_picker_state.ts`, чистый редьюсер):

| Состояние | Когда | Что видно |
|---|---|---|
| `loading` | открыли меню → отправили `list_voices` | плашка `◐ loading voices…`, footer `waiting for voice_list…` |
| `empty` | сервер ответил `{voices: []}` | дословно `Provider does not expose a voice list` — голоса НЕ выдумываем |
| `ready` | список пришёл | строки `{display_name · language}` + `{provider · gender · presets}`, активный голос подсвечен `ACTIVE` |
| previewing | нажали `PREVIEW` строки | footer `PREVIEW <voice>: chunk N/total…` + активная кнопка `STOP` |
| applying | нажали `APPLY` | header `APPLYING <voice>…`, строки и кнопки залочены до `voice_set_ack`/`_nack` |

Отрисовка — `scene/tts_picker_menu.ts`: каждая интерактивная зона это
отдельный меш с canvas-текстурой и целью указателя `tts:*` (`voice:<id>`,
`preview:<id>`, `apply`, `stop`, `close`, `launch`), `renderOrder = 20`. Мёртвые кнопки (`APPLY` без
выбора, `STOP` без preview) в PointerSystem не регистрируются: кнопка,
которая ловит луч и ничего не делает, обманывает оператора.

Аудио preview — `ui/preview_audio_sink.ts`. Сервер шлёт
`JSON_EVENT{preview_voice_audio, request_id, content_type, seq, total}`, а
следом `BINARY_FRAME` **со `stream_id = 0`** (control): у него нет топика в
`subscribe_ack`, поэтому `main.ts` роутит нулевой stream в sink, а не в
видео-панели. Чанки копятся под `request_id` (лимит 4 МБ), на
`preview_voice_done` склеиваются и играются через `decodeAudioData` +
`AudioBufferSourceNode` (в immersive-vr автоплей media-элементов режется,
WebAudio — единственный надёжный путь). `preview_voice_error` показывается
инлайном как `ERROR: <reason>`.

Разрыв связи → `disconnected`: активный голос обнуляется, picker уходит в
`loading`, preview обрывается. После реконнекта `list_voices` уходит
заново, если меню открыто (провайдер мог смениться, а старый список — не факт).

---

## 8. WSS protocol (high level)

Captain Bridge использует subprotocol `robbox-quest-v1`. Полная спецификация
— [meta-quest-api.md](./meta-quest-api.md). Главные эндпоинты:

| Категория | Команды | События |
|---|---|---|
| **Стримы** | `subscribe`, `unsubscribe`, `stream_list` | `subscribe_ack`, `subscribe_nack`, `stream_list` |
| **Видео** | `set_panel_topic`, `stream_select` — в протоколе есть, мостик их не шлёт (#5750: у панели свой поток) | `stream_select_ack` |
| **Teleop** | `teleop_twist`, `stop_emergency` | `safety_stop` |
| **Голос** | `voice_mode`, `voice_ptt_start`/`_stop`, `set_voice`, `list_voices`, `preview_voice` | `voice_mode_ack`, `voice_state`, `voice_list`, `voice_set_ack`/`_nack`, `preview_voice_audio`/`_done`/`_error` |
| **System** | `ping`, `admin_logs`, `admin_logs_stop` | `pong`, `heartbeat`, `robot_alert`, `admin_logs_chunk`/`_end` |

Голосовой канал (`voice_ptt_start`) публикуется в бинарный поток
`VOICE_AUDIO` (PCM 16 kHz int16) — см. `wire/protocol.ts`.

**TTS picker (`list_voices` / `set_voice` / `preview_voice`)** реализован:
сервер — AV-27 (`ws_server.py` + supervisor + `tts_voice_registry`), клиент —
`state/tts_picker_state.ts` + `scene/tts_picker_menu.ts` + `ui/preview_audio_sink.ts`
(см. §7.6). Синтез самого preview на сервере в MVP ещё не сделан — сервер
честно отвечает `preview_voice_error{preview_synthesis_not_implemented_in_mvp}`,
и picker показывает это как `ERROR: …`, а не как «сыграло».
**`set_panel_topic` НЕ реализован** — в клиенте есть только TypeScript-тип
(`wire/messages.ts`), сервер этой команды не знает.
`voice_state` (0x1202) есть в registry, но публикатора на сервере нет.

---

## 9. Acceptance checklist (Phase 2.3)

- [x] Bridge environment загружается (CC0 GLB + HDR, 5 файлов ≤ 130 KB total)
- [x] Layout reset создаёт боковые panels (Wave 3.A: 2 шт, ±75°), facing inward
- [x] Camera в (0, 1.6, 0), looking forward (no lookAt — задаётся через panel facing)
- [x] WebXR auto-entry после PIN submit (immersive-vr)
- [x] Desktop fallback (WASD + Space + E)
- [x] XR controllers — left stick movement, right stick arm toggle, B/Y emergency
- [x] Voice PTT: left grip = robot_voice (STT→LLM→TTS), right grip = radio (passthrough)
- [x] Loading screen пока грузятся ассеты (~<500 ms на dev-машине)
- [x] Error overlay при disconnect > 5s, auto-hide при восстановлении
- [x] Help overlay по H — список горячих клавиш
- [x] Tooltips на status + help-toggle кнопках (HTML `title` attr)
- [x] `npm run build` + `npm test` зелёные (142/142 tests, build < 600 KB JS)
- [x] `npm run gltf:verify` PASS (6/6 assets compliant, KTX2 — warning only)
- [ ] FPS ≥ 60 на Meta Quest 2 — best effort, метрика в Phase 3 (telemetry)
- [x] Status HUD: battery / Wi-Fi / speed / RTT / mode (Wave 3.A, R8)
- [ ] LocalStorage layout persistence — Wave 3.B

---

## 10. См. также

- [meta-quest-api.md](./meta-quest-api.md) — WSS protocol контракт
- ADR-0027 — Meta Quest AR control design
- ADR-0028 — Avatar Supervisor FSM
- ADR-0032 — Meta Quest WebXR stack + assets
- `src/rob_box_quest/webxr_client/README.md` — client code quickstart
- `docs/e2e/captain-bridge-phase2-checklist.md` — manual E2E checklist
- `docs/research/2026-08-26-meta-quest-webxr-best-practices.md` — research
