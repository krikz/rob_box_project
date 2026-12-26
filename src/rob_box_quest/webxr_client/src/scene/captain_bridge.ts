// Captain Bridge scene: пол, освещение, сетка, рендерер, анимация loop.

import * as THREE from "three";
import type { StopAction } from "../state/emergency_lock";
import { LidarOverlay } from "./lidar_overlay";
import { createFloorOverlay, type FloorOverlayHandle } from "./floor_overlay";
import {
  PANEL_VIEW_INSET_XR_DEG,
  PanelViewGate,
  StreamWidthSelector,
  type PanelInView,
  type StreamPanelView,
  type StreamWidthOverride
} from "./video_lod";
import { VideoPanel } from "./video_panel";
import { MAP_AREA_TARGET_ID } from "./map_panel";
import { createWallPlan, type WallPlanHandle } from "./wall_plan";
import { createRoomDock, type RoomControls } from "./room_dock";
import { createWingTabs } from "./wing_tabs";
import { createMindPanel, type MindPanelHandle } from "./mind_panel";
import { createTaskDraftPanel, type TaskDraftPanelHandle } from "./task_draft_panel";
import { createFacesPanel, type FacesPanelHandle } from "./faces_panel";
import { DEPTH_OVERLAY_TOPIC, createDepthOverlay, type DepthOverlayHandle } from "./depth_overlay";
import { createDetectionOverlay, type DetectionOverlayHandle } from "./detection_overlay";
import { createFrontPersonCard, type FrontPersonCardHandle } from "./front_person_card";
import { createRobotEyes, type RobotEyesHandle, type RobotEyesState } from "./robot_eyes";
import { createObservePanel, type ObservePanelHandle } from "./observe_panel";
import { createCodePanel, type CodePanelHandle } from "./code_panel";
import { liftOverFloor, liftWallScreenOverFloor } from "./wing_render_order";
import { PanelManager } from "./panel_manager";
import {
  applyLayout,
  createLayoutSaver,
  parseLayout,
  restrictPanelTopics,
  serializeLayout,
  PANEL_LAYOUT_STORAGE_KEY,
  type LayoutStorage
} from "./panel_layout_store";
import { FpsMeter } from "./fps_meter";
import { readXrSnapshot, type XrSnapshot } from "../diag/xr_snapshot";
import { handRenderLoopToXr, isStrayRender, takeRenderLoopFromXr } from "./xr_render_loop";
import { createBridgeShell, type HudBezelRect } from "./bridge_shell";
import {
  DEFAULT_SURROUNDINGS,
  OPEN_CAMERA_FAR_M,
  OPEN_FOG,
  createBridgeBackdrop,
  type BridgeBackdropHandle,
  type BridgeSurroundings
} from "./bridge_backdrop";
import { createStatusHud, type RobotStatus, type StatusHud } from "./status_hud";
import { PointerSystem, type PointerRay } from "../interaction/pointer";
import { createPointerBeam, type PointerBeamHandle } from "../interaction/pointer_beam";
import { resizeSize } from "../interaction/pointer_math";
import { createNavLayer, type NavLayerHandle, type NavPlan } from "../nav/nav_layer";
import { gridRect } from "../nav/map_panel_view";
import type { NavCancelCmd, NavGoalCmd } from "../wire/protocol_generated";
import { createTtsPickerMenu, TTS_MENU_HEIGHT_M, type TtsPickerMenuHandle } from "./tts_picker_menu";
import {
  CONSOLE_DRAG_MIN_Y_M,
  OPERATOR_EYE_HEIGHT_M,
  consoleMenuPlacement,
  createEyeAnchor,
  recalibrateEyeAnchor,
  sightAngles,
  updateEyeAnchor
} from "./console_layout";
import { createHoverFrame } from "./hover_frame";
import { parseTtsTargetId, type TtsPickerState, type TtsPickerTarget } from "../state/tts_picker_state";
import {
  createStreamsPanel,
  parseStreamsTargetId,
  STREAMS_PANEL_H_M,
  STREAMS_PANEL_W_M,
  type StreamsAction,
  type StreamsPanelHandle
} from "./streams_panel";
import type { SubscriptionsView } from "../state/subscription_manager";
import type { DockView } from "../state/dock";
import { createDockTile, DOCK_TARGET_PREFIX, type DockTileCommand } from "./dock_tile";
import { ARM_HUD_TITLE, ARM_HUD_WORDS, armNoteLines, type ArmHudState } from "../state/supervisor_state";
import { streamTitle } from "../state/bridge_words";
import {
  createVoicePipelinePanel,
  parsePipelineTargetId,
  PIPELINE_DRAG_TARGET_ID,
  VOICE_PIPELINE_H_M,
  VOICE_PIPELINE_W_M,
  type VoicePipelineAction,
  type VoicePipelinePanelHandle
} from "./voice_pipeline_panel";
import { createConsoleFolds, type ConsoleKey } from "./console_fold";
import { TARS_FLARE_RAD, TARS_PANEL_SIZE, TARS_PANEL_Y, TARS_WING_X, TARS_WING_Z } from "./tars_wing_geometry";
import {
  loadBridgeAssets,
  placeOnFloor,
  fitScreenFrame,
  countShaderPrograms,
  precompileHidden,
  BRIDGE_SCREEN_FACE,
  type BridgeAssetHandle,
} from "./bridge_assets";
import {
  createVoiceStateIndicator,
  parseVoiceState,
  type VoiceStateFrame,
  type VoiceStateIndicator
} from "../ui/voice_state_indicator";
import {
  createTars1TextPanel,
  type Tars1TextPanelHandle
} from "./tars1_text_panel";
import {
  createTars2MetricsPanel,
  type Tars2MetricsPanelHandle
} from "./tars2_metrics_panel";
import {
  TextureUploadScheduler,
  activateTextureUploads,
  activeTextureUploads,
  markTextureDirty,
  warmSceneTextures,
  watchLateUploads,
  type FlushTiming,
  type TextureUploadStats,
  type UploadSourceCount
} from "./texture_uploads";

// Фронтальная камера робота — выводится на большой экран-стену перед
// оператором. Это OAK-D color (0x1001), которая в protocol/topics.py
// исторически названа "camera_rear", хотя это и есть передняя камера
// (та же, что в Telegram: /camera/camera/color/image_raw).
export const MAIN_SCREEN_TOPIC = "camera_rear";

// Потолочная камера робота (USB /dev/video0, registry: camera_ceiling).
// Смотрит вверх — и в сцене её экран висит над оператором (см. ниже,
// CEILING_SCREEN_*).
export const CEILING_SCREEN_TOPIC = "camera_ceiling";

// Экран-стена: центр и размер видео-прямоугольника. Рамка
// (bridge_screen.optimized.glb) подгоняется ровно под него (fitScreenFrame).
export const MAIN_SCREEN_CENTER = { x: 0, y: 1.5, z: -3.9 } as const;
export const MAIN_SCREEN_SIZE = { width: 4.8, height: 2.7 } as const;
/** Толщина рамки экрана, м (модель 0.131 → ×0.6). */
export const SCREEN_FRAME_DEPTH_M = 0.08;
/** Зазор между передним кантом рамки и плоскостью видео, м. */
export const SCREEN_FRAME_GAP_M = 0.01;
/** Цвет палубы: графит вместо белого металла (см. placeHeroProps). */
export const DECK_TINT = 0x5c6670;
/** Потолок metalness рамки (IBL выключен — см. placeHeroProps). */
const SCREEN_FRAME_MAX_METALNESS = 0.35;

// Боковые панели (Wave 3.A). Экран-стена занимает фронт, потолочная камера — верх; последней боковой была панель
// глубины OAK-D за крылом ТАРС 2. Её убрали (#5785, слово владельца 17.12.2026: «отдельную панель глубины можно
// убрать, она лишняя»): глубина — только слоем поверх экрана-стены (`depth_overlay.ts`, галочка «ГЛУБИНА»).
// Механика боковых панелей (перетаскивание, раскладка в localStorage) осталась — новых панелей по умолчанию нет.
export const SIDE_PANEL_TOPICS: readonly string[] = [];

/**
 * Потоки, которые могли остаться в сохранённой раскладке боковых панелей (issue #5750): до 14.12.2026 панель
 * открывала меню со всеми видеопотоками консоли, и выбранный поток сохранялся вместе с местом панели. По этому
 * списку раскладку читаем; на панель при этом возвращается её собственный поток (`restrictPanelTopics`).
 */
export const STORED_PANEL_TOPICS: ReadonlySet<string> = new Set([
  "camera_rear",
  "camera_front",
  "camera_oak_color",
  "camera_oak_depth",
  "camera_ceiling"
]);

// Углы боковых панелей по умолчанию. Фронт до ±88° занят экраном-стеной и крыльями TARS (tarsWingSectorDeg); панель
// глубины стояла справа ЗА крылом TARS2 на 108° (панель 1.2 м на радиусе 2 м — ±16.7°, сектор 91°…125°) до #5785.
//
// Панели управления — не на флангах, а на пультах внизу, в 1,2 м от глаз
// (issue #5550, console_layout.ts):
//   слева  −38° «ГОЛОС» (под TARS1 — речью);
//   справа +98° «ПОТОКИ» (там, где стояла панель глубины). Пульт «РЕЖИМЫ» (+38°) убран (#5844).
export const SIDE_PANEL_ANGLES_DEG: readonly number[] = [];

// ── Потолочный экран ────────────────────────────────────────────────────
//
// Раскладка экранов повторяет геометрию камер на роботе. В URDF
// (rob_box.xacro) обе камеры стоят практически в одной точке на осевой
// линии: OAK-D на xyz=(-0.1158, -0.0002, 0.4595), потолочная на
// xyz=(-0.1707, 0.065, 0.4615) — на 55 мм позади и 65 мм левее, на той
// же высоте. Различаются они только направлением взгляда: OAK-D вперёд,
// потолочная вверх.
//
// Значит в сцене они обязаны делить азимут и различаться только
// наклоном: смотришь прямо — видишь, что перед роботом; поднимаешь
// голову — видишь, что над ним. Держать потолочный вид сбоку, на панели
// рядом с depth, значит ломать эту связь: оператор не может «посмотреть
// вверх», он должен вспомнить, на какой панели верх.
//
// Экран стоит РОВНО над головой (x = z = 0), а не сдвинут вперёд: сдвиг
// превращал его в ещё одну наклонную панель над экраном-стеной, и чтобы
// её увидеть, надо было смотреть вперёд-вверх, а не вверх. Потолок
// комнаты мостика на 3 м (bridge_scene_meta.json), экран висит на 2.85 —
// под ним, но заметно выше вытянутой руки: на 2.7 он висел почти на
// голове.
//
// Размер 4:3 — потолочная камера отдаёт 640×480 (usb_cam), 16:9 растянул
// бы кадр. 3.2×2.4 вместо 2.4×1.8: подъём с 2.7 до 2.85 уводит экран от
// глаз (1.10 м → 1.25 м, −12% видимого размера), и без увеличения он бы
// стал МЕНЬШЕ, а не больше. Множитель 4/3 перекрывает этот минус и
// добавляет сверху.
export const CEILING_SCREEN_POS = { x: 0, y: 2.85, z: 0 };
export const CEILING_SCREEN_SIZE = { width: 3.2, height: 2.4 };
/** Высота глаз оператора — экран доворачивается нормалью именно в неё. */
export const EYE_HEIGHT_M = OPERATOR_EYE_HEIGHT_M;

/**
 * Наклон потолочного экрана: нормаль плоскости смотрит из центра экрана
 * в глаза оператора. Чистая функция — считается из позиции, а не задана
 * числом, чтобы сдвиг экрана не оставил его смотрящим мимо.
 *
 * Плоскость по умолчанию смотрит в +Z; поворот вокруг X на угол φ уводит
 * её нормаль в (0, −sin φ, cos φ). Нужна нормаль вдоль вектора
 * «экран → глаза», отсюда φ = atan2(y − eyeY, z_eye − z).
 */
export function ceilingScreenPitchRad(
  pos: { y: number; z: number } = CEILING_SCREEN_POS,
  eyeY: number = EYE_HEIGHT_M
): number {
  return Math.atan2(pos.y - eyeY, -pos.z);
}

/**
 * Разворот кадра потолочной камеры вокруг нормали экрана (радианы).
 *
 * При нулевом значении «верх кадра» ложится на +Z сцены — то есть за
 * спину оператора. Это верно, если камера смотрит вверх и её кадр
 * развёрнут верхом назад по ходу робота. Реального крепления мы не
 * знаем: в URDF (`rob_box.xacro:343`) потолочная камера объявлена
 * обычным макросом `usb_camera` с `rpy="0 0 0"`, то есть её optical
 * frame смотрит ВПЕРЁД, а не вверх — модель тут расходится с железом и
 * ориентацию по ней не восстановить.
 *
 * Поэтому разворот вынесен сюда отдельной константой: увидев на потолке
 * перевёрнутый или боком лежащий кадр, ставим π (перевернуть) или ±π/2
 * (довернуть на четверть) — одно число, без правки геометрии.
 */
export const CEILING_SCREEN_ROLL_RAD = 0;

// ── Крылья TARS (issue #2113) ───────────────────────────────────────────
// Числа и сектор крыльев — в tars_wing_geometry.ts: их читает и раскладка табличек мест (#5866), которой
// импортировать сцену нельзя. Отсюда — реэкспорт, прежние импорты из captain_bridge работают.
export {
  TARS_FLARE_RAD,
  TARS_PANEL_SIZE,
  TARS_PANEL_Y,
  TARS_WING_GAP_M,
  TARS_WING_X,
  TARS_WING_Z,
  tarsWingSectorDeg
} from "./tars_wing_geometry";

/**
 * Угловая полуширина панели шириной `widthM` на радиусе `radiusM`, градусы.
 * Для проверки «панель не заходит в сектор крыла».
 */
export function panelHalfSpanDeg(widthM: number, radiusM: number): number {
  return (Math.atan2(widthM / 2, radiusM) * 180) / Math.PI;
}

// ── HUD-полоса над экраном-стеной ──────────────────────────────────────
// Статус (таблица), голос и ARM стоят в один ряд в «шапке» над рамкой
// экрана-стены: верх рамки ≈ 3.04 м (fitScreenFrame), полоса — 3.10…3.60,
// потолок оболочки — 3.8 (bridge_shell.ts). Раньше спрайты висели на
// y = 2.85–2.95, наезжали на верх видео, а статус торчал выше потолка.
/** Плоскость спрайтов полосы (чуть перед видео, z = −3.9). */
export const HUD_STRIP_Z = -3.85;
/** Центр полосы по высоте. */
export const HUD_STRIP_Y = 3.35;
/** Слоты полосы: центр по X и размер спрайта, м. Слева направо. */
export const HUD_STRIP_SLOTS = {
  status: { x: -0.95, width: 3.0, height: 0.5 },
  voice: { x: 1.05, width: 0.8, height: 0.375 },
  arm: { x: 1.95, width: 0.8, height: 0.375 }
} as const;

// ── Плитка TELEOP: канвас и кегли ──────────────────────────────────────

function createStopButton(action: StopAction | "stop") {
  const canvas = document.createElement("canvas");
  canvas.width = 384;
  canvas.height = 180;
  const ctx = canvas.getContext("2d")!;
  ctx.fillStyle = action === "stop" ? "#b41324" : "#604600";
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  ctx.strokeStyle = ctx.fillStyle = "#fff";
  ctx.lineWidth = 6;
  ctx.strokeRect(4, 4, canvas.width - 8, canvas.height - 8);
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.font = "bold 110px sans-serif";
  if (action === "stop") ctx.fillText("СТОП", 192, 96, 346);
  else {
    ctx.font = "bold 74px sans-serif";
    ctx.fillText(action === "reset" ? "СНЯТЬ" : "ВЗЯТЬ", 192, 52, 346);
    ctx.fillText(action === "reset" ? "СТОП" : "РУЛЬ", 192, 135, 346);
  }
  const map = new THREE.CanvasTexture(canvas);
  map.name = `emergency-${action}`;
  map.colorSpace = THREE.SRGBColorSpace;
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(0.8, 0.375),
    new THREE.MeshBasicMaterial({ map, transparent: true, depthTest: false, depthWrite: false })
  );
  mesh.name = `emergency:${action}`;
  mesh.renderOrder = 14;
  mesh.visible = false;
  return mesh;
}

/** Канвас плитки TELEOP, px; спрайт — HUD_STRIP_SLOTS.arm. Пропорции те же, что у индикатора голоса. */
export const ARM_HUD_CANVAS_W = 512;
export const ARM_HUD_CANVAS_H = 240;
/** Кегль состояния (ВЫКЛ / ЖДУ РУЛЬ / ВКЛ), px канваса — 24 dmm с места оператора. */
export const ARM_HUD_STATE_PX = 72;
/**
 * Кегль подписи плитки («УПРАВЛЕНИЕ»), px канваса — 20 dmm. Раньше подпись шла в 30 px (10 dmm) и в шлеме не
 * читалась; слово «ВЫКЛ» без неё не говорит, что выключено (issue #5837).
 */
export const ARM_HUD_LABEL_PX = 60;
/** Кегль пояснения, px канваса — 21 dmm; норма текста — от 20 (console_layout.dmm). */
export const ARM_HUD_NOTE_PX = 64;
/** Поля текста: слева (за цветной меткой) и справа, px. */
export const ARM_HUD_TEXT_X = 44;
export const ARM_HUD_TEXT_RIGHT_PAD = 16;

export interface ArmHudLayout {
  /** Центр подписи плитки («УПРАВЛЕНИЕ») по Y; null — подпись убрана, место занято пояснением. */
  labelY: number | null;
  /** Центр строки состояния по Y. */
  stateY: number;
  /** Центры строк пояснения по Y. */
  noteYs: number[];
}

/**
 * Где на плитке TELEOP стоят строки (центры по Y, px канваса).
 *
 * Без пояснения — подпись плитки и состояние, как у плитки диалога. С пояснением подпись уступает место:
 * состояние и строки причины идут кеглем, который в шлеме читается (#5550). Пояснение бывает только при «ВЫКЛ»
 * и держится пять секунд — плитку в это время узнают по месту.
 */
export function armHudLayout(noteLines: number): ArmHudLayout {
  if (noteLines <= 0) return { labelY: 44, stateY: ARM_HUD_CANVAS_H / 2 + 30, noteYs: [] };
  const gap = 6;
  const stateY = 10 + ARM_HUD_STATE_PX / 2;
  const firstNoteY = stateY + ARM_HUD_STATE_PX / 2 + gap + ARM_HUD_NOTE_PX / 2;
  return {
    labelY: null,
    stateY,
    noteYs: Array.from({ length: noteLines }, (_, index) => firstNoteY + index * (ARM_HUD_NOTE_PX + gap))
  };
}

/** Прямоугольник, который занимает HUD-полоса (под подложку в оболочке). */
export function hudStripBezel(): HudBezelRect {
  const slots = Object.values(HUD_STRIP_SLOTS);
  const left = Math.min(...slots.map((s) => s.x - s.width / 2));
  const right = Math.max(...slots.map((s) => s.x + s.width / 2));
  const height = Math.max(...slots.map((s) => s.height));
  return {
    center: { x: (left + right) / 2, y: HUD_STRIP_Y, z: HUD_STRIP_Z },
    width: right - left,
    height
  };
}

export interface CaptainBridgeOptions {
  canvas: HTMLCanvasElement;
  enableXr?: boolean;
  /**
   * Сброс раскладки (R) пересоздал панели с топиками по умолчанию — набор
   * видеотопиков сцены мог поменяться целиком (#3150: менеджер подписок
   * должен узнать об этом, иначе подписки остаются на старые топики).
   */
  onVideoTopicsReset?(topics: string[]): void;
  /**
   * AV-27: оператор ткнул лучом в TTS picker (строку/PREVIEW/APPLY/STOP/
   * CLOSE). Сцена не знает ни про WSS, ни про состояние стора — она только
   * сообщает, куда попал луч.
   */
  onTtsPickerAction?(action: TtsPickerTarget): void;
  /**
   * Клик по кнопке панели голосового пайплайна (W6-2 / спека §3.6):
   *   `stt` / `llm` — тумблеры ступеней (клиент решает, какой `voice_mode`
   *   слать); `tts` — открыть TTS picker; `preset:<id>` / `lang:<lang>` —
   *   сменить стиль/язык. Сцена сама не знает транспорт — это ответственность
   *   bootstrap.
   */
  onPipelineAction?(action: VoicePipelineAction): void;
  /**
   * Клик по панели «ПОТОКИ» (issue #3150): профиль / вкл-выкл потока /
   * частота. Сцена не знает про подписки — это `SubscriptionManager` в
   * bootstrap.
   */
  onStreamsAction?(action: StreamsAction): void;
  /**
   * #3151: навигационный слой просит отправить nav_goal / nav_cancel.
   * `false` — связи нет (слой скажет оператору, что команда не ушла).
   * Сцена транспорта не знает — как у остальных панелей.
   */
  onNavCommand?(cmd: NavGoalCmd | NavCancelCmd): boolean;
  onEmergencyStop?(): void;
  rooms?: RoomControls;
  onRobotYaw?(yaw: number): void;
  onStopAction?(action: StopAction): void;
  /** #3151: короткое уведомление навигационного слоя (тост). */
  onNavNotify?(text: string, level: "info" | "warn"): void;
  /**
   * Плитка «СТАНЦИЯ» (#6302): оператор нажал «НА СТАНЦИЮ», «СО СТАНЦИИ» или «ОТМЕНА». Сцена транспорта не знает:
   * руль под команду и саму команду решает вызывающий (main.ts).
   */
  onDockCommand?(command: DockTileCommand): void;
  /**
   * Optional override for the environment base URL. Defaults to
   * `/models/environment/`. Pass `null` to disable environment loading
   * (e.g. unit tests that only exercise panels/LiDAR).
   */
  environmentBaseUrl?: string | null;
  /**
   * Вид окружения (issue #5663): открытое пространство («void», «stars»,
   * «blackhole») или прежняя комната со стенами («room»). По умолчанию —
   * `DEFAULT_SURROUNDINGS`.
   */
  surroundings?: BridgeSurroundings;
  /**
   * AV-25: layout-store. Если не передавать — используется window.localStorage.
   * Для unit-тестов инжектится in-memory store. `null` отключает persist
   * (например, для тестов, которые не должны трогать реальный storage).
   */
  layoutStorage?: LayoutStorage | null;
  /**
   * AV-25: дебаунс записи layout (мс). Дефолт 500. `0` — синхронно.
   */
  layoutSaveDebounceMs?: number;
  /**
   * Кадр нарисован (и на десктопе, и в XR): момент начала кадра по
   * `performance.now()` и сколько заняла отрисовка, мс. `stray` — отрисовку
   * в сеансе XR позвали вне кадра XR: так быть не должно, рисует только
   * цикл XR. Для сводки `client_report` (issues #5539, #5579).
   */
  onFrame?: (nowMs: number, renderMs: number, stray: boolean) => void;
  /**
   * Ширина кадра видеопотока сменилась (issue #5788): сцена посчитала, сколько точек панель занимает в кадре.
   * `null` — кадр как есть. Вызывающий несёт её в подписку (SUBSCRIBE.max_width).
   */
  onStreamWidth?: (topic: string, maxWidth: number | null) => void;
  /** Держать заданную ширину вместо расчёта (параметр адреса `cam_w`, опыт в шлеме). */
  streamWidthOverride?: StreamWidthOverride;
}

/** Счётчики заливок текстур (issue #5539), `CaptainBridgeHandle.uploadStats()`. */
export interface BridgeUploadStats extends TextureUploadStats {
  /**
   * Заливок, пришедшихся на отрисовку кадра (внутри `renderer.render()`).
   * Должно быть 0: всё заливается до отрисовки. Ненулевое число — какая-то
   * текстура идёт мимо планировщика (`texture_uploads.ts`).
   */
  lateUploads: number;
  /** Всего заливок через контекст рендерера. */
  totalUploads: number;
}

/** Время кадра за окно (#5977): заливки (`flush`) и самая долгая работа кадра до `renderer.render()`, мс. */
export interface FrameTiming extends FlushTiming {
  prepMaxMs: number;
}

export interface CaptainBridgeHandle {
  scene: THREE.Scene;
  renderer: THREE.WebGLRenderer;
  camera: THREE.PerspectiveCamera;
  lidar: LidarOverlay;
  /**
   * Пол мостика: SLAM-карта под ногами + логотип поверх неё. Карта
   * кормится кадрами map_2d (0x1103) через `ingestMapFrame`.
   */
  floor: FloorOverlayHandle;
  panels: PanelManager;
  videoPanels: Map<string, VideoPanel>;
  /**
   * Потолочный экран над оператором (CEILING_SCREEN_TOPIC): смотришь
   * вверх — видишь, что над роботом.
   */
  ceilingScreen: VideoPanel;
  /** Большой экран-стена с фронтальной камерой (MAIN_SCREEN_TOPIC). */
  mainScreen: VideoPanel;
  /** Экран-стена в двух видах (issue #5766): камера во всю стену или план этажа с камерой-вставкой. */
  wallPlan: WallPlanHandle;
  /**
   * Loaded environment handle once `loadEnvironment()` resolves. `null`
   * until then, or if `environmentBaseUrl === null` was passed.
   */
  environment: BridgeAssetHandle | null;
  /** Async-load the Phase 2.1 Captain Bridge environment (GLB + HDR). */
  loadEnvironment(): Promise<BridgeAssetHandle | null>;
  initLayout(): void;
  /** AV-25: сброс раскладки панелей к default + стирание localStorage. */
  resetPanelLayout(): void;
  attachXrSession(session: XRSession): Promise<void>;
  /** Visual feedback: подсветить grip контроллеров (deadman зажат). */
  setControllerActive(active: boolean): void;
  /** Arm-state HUD на стене (справа вверху): true=ARM, false=DISARM. */
  /** Плитка TELEOP: состояние взвода и руля и строка-пояснение (почему руль не выдан или снят). */
  setArmState(state: ArmHudState, note?: string): void;
  setStopAction(action: StopAction | null): void;
  /** Плитка «СТАНЦИЯ» (#6302): состояние стыковки и какие кнопки доступны. */
  setDock(view: DockView): void;
  /** Status HUD на стене (слева вверху): battery / Wi-Fi / speed / RTT. */
  statusHud: StatusHud;
  /**
   * 3D-панель голосового пайплайна оператора (W6-2 / спека §3.6):
   * `голос → STT → LLM → TTS → динамик` + быстрые настройки ступеней.
   * Левый пульт (это не HUD-оверлей, а панель на мостике).
   */
  voicePipeline: VoicePipelinePanelHandle;
  /** 3D-панель «ПОТОКИ» (issue #3150): профили подписок, частоты, трафик. */
  streamsPanel: StreamsPanelHandle;
  /** Перерисовать панель «ПОТОКИ» (и перерегистрировать её кнопки). */
  renderStreams(view: SubscriptionsView): void;
  /**
   * Скрыть показанный пульт или показать скрытый (issue #5550). В шлеме то
   * же делают кнопка «СКРЫТЬ» в углу пульта и вкладка «ПОКАЗАТЬ …» на её
   * месте; на десктопе — клавиша P («ПОТОКИ»). Возвращает,
   * виден ли пульт теперь. Что скрыто, запоминается между сеансами.
   */
  toggleConsole(key: ConsoleKey): boolean;
  isConsoleVisible(key: ConsoleKey): boolean;
  /**
   * Поток видеотопика выключен (#3150): `lines` — текст заглушки на всех
   * экранах этого топика; `null` — поток снова идёт.
   */
  setVideoPlaceholder(topic: string, lines: readonly string[] | null): void;
  /**
   * TARS 1 — текстовое полотно (issue #2113, quest #2112). Слева от
   * FRONT CAM, лицом к оператору. Показывает текст, который TARS
   * произносит (mirror `/avatar/tts/request`). API: append / clear /
   * setStreaming (см. tars1_text_panel.ts).
   */
  tars1Panel: Tars1TextPanelHandle;
  /**
   * Экран «ГОЛОВА» на крыле ТАРС 2 (issue #5895): схема хода робота по событиям `mind_event` / `mind_snapshot`.
   * Основной вид крыла; графики ТАРС 2 под ним. Вкладка в углу крыла (и клавиша U) переключает. API: push /
   * pushSnapshot / toggle / yieldFor.
   */
  mind: MindPanelHandle;
  wing: ReturnType<typeof createWingTabs>;
  /**
   * Задание личности от ТАРС (issue #5917) — поверх «ГОЛОВЫ» на крыле ТАРС 2: черновик целиком, «отправлено» или
   * отказ, из итога хода ТАРС (`avatar_command_result`, тул `personality_task`). API: show / dismiss.
   */
  taskDraft: TaskDraftPanelHandle;
  /**
   * Экран «ЛИЦА» (ADR-0135, #6033) на крыле ТАРС 2: кого робот встречал — снимок, имя, встречи. Данные — у владельца
   * лиц на роботе через консоль (`face_list` / `face_photo`). API: bind / open / close / setList / setPhoto.
   */
  faces: FacesPanelHandle;
  /**
   * Панель «НАБЛЮДЕНИЕ» (#6158) на крыле ТАРС 2: итог «понаблюдай» — вопрос, ответ, объяснение модели, решающая мозаика
   * кадров, история. Итоги и мозаику держит main.ts (`state/observe.ts`); API: show / available.
   */
  observe: ObservePanelHandle;
  /**
   * Панель «КОД» (#6949, Ж4) на крыле ТАРС 2: живой код трека, который играет робот. Карточку держит main.ts
   * (`state/music_code.ts`); API: show / available.
   */
  code: CodePanelHandle;
  /**
   * Рамки детекций поверх главного экрана (#6037) и галочка «РАМКИ». API: onToggle / setEnabled / update (кадр
   * потока person_detections).
   */
  detections: DetectionOverlayHandle;
  /**
   * Глубина поверх главного экрана (#5785): галочка «ГЛУБИНА» и прозрачность. API: onChange / setEnabled /
   * setOpacity; кадры — через ingestPanelFrame (цвет и глубина подбираются по штампам съёмки).
   */
  depthOverlay: DepthOverlayHandle;
  /**
   * Вид «глазами робота» (#5796): кнопка в ряду кнопок главного экрана, экран по оси камеры и пол, увеличенный до
   * высоты глаз. API: active / onToggle.
   */
  robotEyes: RobotEyesHandle;
  /**
   * Карточка «кто перед роботом» (#5767) в левом нижнем углу видео: снимок, имя, кличка, встречи. Кого показать —
   * решает main.ts (`state/front_person.ts`) по кадрам рамок; API: show / setSize.
   */
  frontPerson: FrontPersonCardHandle;
  /**
   * TARS 2 — дашборд метрик (issue #2113, quest #2112). Справа от
   * FRONT CAM, симметрично TARS 1. URL Grafana-панели (Prometheus /
   * Loki) приходит через `/avatar/tars/panel_url` и рисуется ТЕКСТОМ на
   * canvas-preview (host/path) — реального рендера Grafana-контента в
   * immersive-WebXR нет и в этой карточке не появился (DOM/iframe не
   * проецируется в VR-сцену; см. tars2_metrics_panel.ts, шапка файла, и
   * PR #2114 "TARS2 — честное инженерное решение"). API: setPanelUrl /
   * clear / setState (см. tars2_metrics_panel.ts).
   */
  tars2Panel: Tars2MetricsPanelHandle;
  /**
   * Топики, которые сцена умеет показывать — на них клиент подписывается
   * после WELCOME (main screen + боковые панели).
   */
  videoTopics(): string[];
  /**
   * Отдать JPEG-кадр панели с этим topic. `false` — панели с таким
   * топиком в сцене нет (или кадр дропнут, GPU занят).
   */
  ingestPanelFrame(topic: string, jpeg: Uint8Array): boolean;
  /**
   * map_2d (0x1103) → карта на полу. `false` — кадр битый или в нём нет
   * позы робота (карту тогда некуда класть).
   */
  ingestMapFrame(payload: Uint8Array): boolean;
  /** robot_status (0x1201) → HUD. */
  setRobotStatus(status: RobotStatus | null): void;
  /**
   * voice_state (0x1202) → центральный HUD-индикатор. Парсит msgpack-payload
   * и обновляет визуальное состояние + a11y live-region. Если payload
   * битый — кадр пропускается (молча, без падения).
   */
  /**
   * Возвращает распарсенный кадр (или `null`, если payload битый/пустой) —
   * чтобы `main.ts` кормил им трекер стадий реплики, не парся msgpack
   * второй раз.
   */
  setVoiceState(payload: Uint8Array | null): VoiceStateFrame | null;
  /**
   * Кадр указателя (мышь на десктопе, луч контроллера в VR). `null` —
   * указателя нет: наведение снимается, начатый драг корректно закрывается.
   */
  updatePointer(ray: PointerRay | null): void;
  /** Слой указателя — сюда регистрируются будущие кликабельные объекты. */
  pointer: PointerSystem;
  /**
   * #3151: навигационный слой на полу — путь Nav2 (nav_path), след робота,
   * nav-цель лучом (прицел A/X или G), кнопка отмены, строка NAV на HUD.
   */
  nav: NavLayerHandle;
  /**
   * AV-27: 3D-меню TTS picker'а. Сцена только рисует и ловит клики —
   * состояние и WS-команды живут в `main.ts`: сцена про WSS ничего не знает.
   */
  renderTtsPicker(state: TtsPickerState): void;
  /** Открыть меню TTS picker'а (рядом с экраном-стеной). */
  openTtsPicker(): void;
  /** Открыть меню TTS picker'а рядом с панелью голосового пайплайна. */
  openTtsPickerNearPipeline(): void;
  closeTtsPicker(): void;
  isTtsPickerOpen(): boolean;
  /** Счётчики заливок текстур: сколько залито и сколько — посреди кадра (#5539). */
  uploadStats(): BridgeUploadStats;
  /** Заливки по панелям (`texture.name`) с прошлого вызова; счётчики начинаются заново (#5977). */
  uploadSources(): UploadSourceCount[];
  /** Время заливок и подготовки кадра с прошлого вызова; счётчики начинаются заново (#5977). */
  frameTiming(): FrameTiming;
  /** Сеанс XR сейчас: частота дисплея, фовеация, буфер кадра. Вне VR — `{ active: false }`. */
  xrSnapshot(): XrSnapshot;
  /**
   * Сколько программ шейдеров собрано у рендерера. После первых секунд сеанса число должно стоять: выросло —
   * программа собиралась посреди сеанса, в кадре (issue #5805). Идёт в сводку `client_report`.
   */
  shaderPrograms(): number;
  start(): () => void;
  resize(): void;
  dispose(): void;
}

export function createCaptainBridge(opts: CaptainBridgeOptions): CaptainBridgeHandle {
  const renderer = new THREE.WebGLRenderer({
    canvas: opts.canvas,
    antialias: true,
    alpha: false,
    powerPreference: "high-performance"
  });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.setSize(window.innerWidth, window.innerHeight);
  // Открытое пространство или комната со стенами (issue #5663).
  const surroundings = opts.surroundings ?? DEFAULT_SURROUNDINGS;
  const backdrop: BridgeBackdropHandle | null = surroundings === "room" ? null : createBridgeBackdrop(surroundings);
  const backgroundColor = backdrop ? backdrop.fogColor : 0x0a0d11;
  renderer.setClearColor(backgroundColor, 1);

  // Заливки текстур — в начале кадра, до отрисовки (issue #5539). Планировщик
  // ставим до создания панелей: все их `markTextureDirty` идут через него.
  const uploads = new TextureUploadScheduler();
  activateTextureUploads(uploads);
  const lateUploads = watchLateUploads(renderer.getContext());

  const scene = new THREE.Scene();
  // В комнате дымка прячет край пола за стенами (6 → 16 м). В открытом
  // пространстве она уводит палубу в цвет горизонта, а камера видит до купола.
  scene.fog = backdrop
    ? new THREE.Fog(backgroundColor, OPEN_FOG.near, OPEN_FOG.far)
    : new THREE.Fog(backgroundColor, 6, 16);

  const camera = new THREE.PerspectiveCamera(
    70,
    window.innerWidth / window.innerHeight,
    0.05,
    backdrop ? OPEN_CAMERA_FAR_M : 50
  );
  camera.position.set(0, EYE_HEIGHT_M, 0);

  // Освещение (видео-панели MeshBasicMaterial — освещение не нужно,
  // но LiDAR/ground лучше читаются с лёгким светом).
  const ambient = new THREE.AmbientLight(0xffffff, 0.6);
  scene.add(ambient);
  const dir = new THREE.DirectionalLight(0xffffff, 0.4);
  dir.position.set(2, 4, 1);
  scene.add(dir);

  if (backdrop) {
    // Открытое пространство: небо, палуба до горизонта и её сетка у ног.
    scene.add(backdrop.object);
  } else {
    // Комната: пол 20 × 20 м с сеткой, край прячут стены.
    const grid = new THREE.GridHelper(20, 20, 0x444a52, 0x2a2f36);
    grid.position.y = 0;
    scene.add(grid);
    const floorGeom = new THREE.PlaneGeometry(20, 20);
    const floorMat = new THREE.MeshStandardMaterial({
      color: 0x14181f,
      roughness: 0.95,
      metalness: 0.0
    });
    const floor = new THREE.Mesh(floorGeom, floorMat);
    floor.rotation.x = -Math.PI / 2;
    scene.add(floor);
  }

  // Оболочка мостика (bridge_shell.ts). Процедурная — стоит и без
  // GLB-окружения. В комнате это стены по бокам и сзади, потолок и шапка под
  // HUD-полосой; в открытом пространстве — одна подложка HUD-полосы.
  const shell = createBridgeShell({ hudBezel: hudStripBezel(), enclosure: backdrop === null });
  scene.add(shell.object);

  // Маркер позиции пользователя.
  const origin = new THREE.Mesh(
    new THREE.CylinderGeometry(0.1, 0.1, 0.01, 24),
    new THREE.MeshBasicMaterial({ color: 0x2ec27e })
  );
  origin.position.set(0, 0.005, 0);
  scene.add(origin);

  // LiDAR строится от центра робота = начало координат сцены (пол под
  // оператором), на реальной высоте плоскости луча. Подробности и причины
  // настроек видимости — в lidar_overlay.ts.
  const lidar = new LidarOverlay({ center: { x: 0, y: 0, z: 0 } });
  scene.add(lidar.object);

  // Пол: карта SLAM под ногами + логотип поверх неё. Тот же центр, что у
  // лидара (начало координат = робот), поэтому карта и точки скана
  // совмещены один-в-один.
  const floorOverlay = createFloorOverlay();
  scene.add(floorOverlay.object);

  // Panel manager + video panels: экран-стена спереди (mainScreen ниже)
  // + боковые панели с остальными камерами (Wave 3.A).
  const panelMgr = new PanelManager({
    defaultTopics: [...SIDE_PANEL_TOPICS],
    angles: [...SIDE_PANEL_ANGLES_DEG]
  });
  const videoPanels = new Map<string, VideoPanel>();

  // AV-25: layout-store (localStorage) + дебаунс-запись. Если opts
  // выставил layoutStorage === null, persist отключён (для тестов).
  const layoutStorage: LayoutStorage | null =
    opts.layoutStorage === null
      ? null
      : opts.layoutStorage ?? (typeof window !== "undefined" && window.localStorage
        ? (window.localStorage as LayoutStorage)
        : null);
  const layoutSaver = layoutStorage
    ? createLayoutSaver(layoutStorage, opts.layoutSaveDebounceMs ?? 500)
    : null;

  /**
   * Восстановить раскладку из store. Возвращает true, если что-то
   * применили; false — store пуст / битый / отключён (тогда мостик
   * остаётся на дефолтной раскладке, как до AV-25).
   *
   * applyLayout сам создаёт недостающие панели через
   * `state.createPanel(id, topic, ...)` с id из saved state. В
   * production PanelManager.createPanelWithId реализует именно эту
   * сигнатуру; обычный `createPanel(topic, ...)` (без id) используется
   * для пользовательских панелей, не приходящих из store.
   */
  function applyStoredLayout(): boolean {
    if (!layoutStorage) return false;
    const raw = layoutStorage.getItem(PANEL_LAYOUT_STORAGE_KEY);
    const parsed = parseLayout(raw, STORED_PANEL_TOPICS);
    if (!parsed) return false;
    // У боковой панели свой поток, и выбрать другой больше нечем (issue #5750). В сохранённой раскладке
    // другой поток мог остаться от прежнего меню панели или от времён, когда потолочная камера жила на
    // боковой панели: такая панель получает свой поток, а место и размер, заданные оператором, остаются.
    const panels = restrictPanelTopics(parsed.panels, SIDE_PANEL_TOPICS);
    if (panels.some((panel, index) => panel !== parsed.panels[index]) || panels.length !== parsed.panels.length) {
      // eslint-disable-next-line no-console
      console.info("[captain_bridge] сохранённая раскладка приведена к потокам боковых панелей");
    }
    if (panels.length === 0) return false;
    applyLayout({ ...parsed, panels }, panelMgr);
    return true;
  }

  // Указатель: наведение / клик / перетаскивание панелей лучом.
  // Центр сферы драга — голова оператора (панели катаются вокруг него,
  // расстояние не меняется, facing всегда в центр). Сюда же потом
  // регистрируются кнопки пультов и карта.
  const pointer = new PointerSystem({
    center: { x: 0, y: 1.6, z: 0 },
    handlers: {
      onHover: () => refreshHighlights(),
      onSelect: (id) => {
        if (id.startsWith("emergency:")) {
          if (id === "emergency:stop") opts.onEmergencyStop?.();
          if (id === "emergency:reset") opts.onStopAction?.("reset");
          if (id === "emergency:acquire") opts.onStopAction?.("acquire");
          return;
        }
        // Плитка «СТАНЦИЯ» (dock:*, #6302): недоступная кнопка нажатие глотает.
        if (id.startsWith(DOCK_TARGET_PREFIX)) {
          const command = dockTile.select(id);
          if (command !== null) opts.onDockCommand?.(command);
          return;
        }
        // #3151: кнопка отмены nav-цели (nav:*).
        if (id.startsWith("nav:")) {
          navLayer.handleSelect(id);
          return;
        }
        // Вкладка «ПЛАН ЭТАЖА», кнопки плана и вставка камеры (plan:*, map:*, issue #5766).
        if (wallPlan.select(id)) {
          refreshHighlights();
          return;
        }
        // Галочка «РАМКИ» на главном экране (detections:toggle, #6037).
        if (detectionOverlay.select(id)) {
          refreshHighlights();
          return;
        }
        // «ГЛУБИНА» и её прозрачность (depth:*, #5785).
        if (depthOverlay.select(id)) {
          refreshHighlights();
          return;
        }
        // «ГЛАЗАМИ РОБОТА» (eyes:toggle, #5796): рамку наведения переставит смена вида (applyRobotEyes).
        if (robotEyes.select(id)) return;
        if (roomDock?.select(id)) {
          refreshHighlights();
          return;
        }
        if (wing.select(id)) {
          refreshHighlights();
          return;
        }
        if (facesPanel.select(id)) {
          refreshHighlights();
          return;
        }
        if (taskDraftPanel.select(id)) {
          refreshHighlights();
          return;
        }
        // Кнопка «СКРЫТЬ» пульта и вкладка «ПОКАЗАТЬ …» (fold:*): в шлеме
        // клавиши P нет, пульт убирают и возвращают лучом.
        if (consoleFolds.handleSelect(id)) {
          refreshHighlights();
          return;
        }
        // W6-2: клик по панели голосового пайплайна (vpl:*) — раньше
        // всего остального: его цели на том же слое указателя.
        const pipelineTarget = parsePipelineTargetId(id);
        if (pipelineTarget !== null) {
          opts.onPipelineAction?.(pipelineTarget);
          return;
        }
        // AV-27: клик по TTS picker'у (вкладка VOICE, строка, PREVIEW,
        // APPLY, STOP, CLOSE) — раньше всего остального: его цели живут
        // на том же слое указателя, что панели.
        const ttsTarget = parseTtsTargetId(id);
        if (ttsTarget !== null) {
          handleTtsTarget(ttsTarget);
          return;
        }
        // issue #3150: кнопки панели «ПОТОКИ» (prefix `str:`).
        const streamsAction = parseStreamsTargetId(id);
        if (streamsAction !== null) {
          opts.onStreamsAction?.(streamsAction);
          return;
        }
        // Нажатие на видеопанель или на фон пульта «ГОЛОС» ничего не выбирает (issue #5750): у панели
        // один поток — свой, меню выбора нет. Панель и пульт двигают перетаскиванием (onDrag).
      },
      onDrag: (id, position) => {
        // Фон панели голосового пайплайна — ручка перетаскивания.
        if (id === PIPELINE_DRAG_TARGET_ID) {
          // Луч даёт точку в мире, пульт живёт в группе пультов.
          voicePipeline.setPosition(position.x, position.y - consoleRig.position.y, position.z);
          return;
        }
        panelMgr.move(id, position.x, position.z, position.y);
        const s = panelMgr.get(id);
        if (s) videoPanels.get(id)?.setState(s);
        scheduleLayoutSave();
      },
      onDragEnd: () => {
        refreshHighlights();
        flushLayoutSave();
        savePipelinePos();
      },
      onResize: (id, corner, position) => {
        const s = panelMgr.get(id);
        if (!s) return;
        const next = resizeSize(s.position, s.size, position, s.facing, corner);
        const changed = panelMgr.resize(id, next.width, next.height);
        if (changed) {
          const updated = panelMgr.get(id);
          if (updated) videoPanels.get(id)?.setState(updated);
          scheduleLayoutSave();
        }
      },
      onResizeEnd: () => flushLayoutSave()
    }
  });

  // Пульты (issue #5550): «ГОЛОС» и «ПОТОКИ» стоят внизу в
  // одной группе. Группа ездит по высоте за глазами оператора (якорь —
  // `updateEyeAnchor` в renderFrame): пульт в 1,2 м от глаз, и у сидящего
  // оператора без этого он закрыл бы низ экранов.
  const consoleRig = new THREE.Group();
  scene.add(consoleRig);
  const eyeAnchor = createEyeAnchor();

  // 3D-панель голосового пайплайна (W6-2 / спека §3.6): оператор видит и
  // настраивает путь «голос → STT → LLM → TTS → динамик». Это панель на
  // мостике, а не всплывающее меню. Кнопки — отдельные меши на слое
  // указателя (prefix `vpl:`), фон панели — ручка перетаскивания.
  const voicePipeline = createVoicePipelinePanel();
  consoleRig.add(voicePipeline.object);
  for (const t of voicePipeline.targets()) {
    pointer.addTarget({ id: t.id, object: t.object, draggable: false });
  }

  // Панель «ПОТОКИ» (issue #3150): пульт сбоку справа.
  // Набор строк меняется вместе с набором потоков, поэтому цели указателя
  // перерегистрируются при каждой пересборке хит-мешей.
  const streamsPanel = createStreamsPanel();
  consoleRig.add(streamsPanel.object);

  // Плитка «СТАНЦИЯ» (#6302): мини-пульт докстанции справа от центра, между полом перед роботом и «ПОТОКАМИ».
  const dockTile = createDockTile();
  consoleRig.add(dockTile.object);
  for (const t of dockTile.targets()) {
    pointer.addTarget({ id: t.id, object: t.object, draggable: false });
  }

  // Сворачивание пультов (console_fold.ts): кнопка «СКРЫТЬ» в углу каждого
  // пульта и вкладка «ПОКАЗАТЬ …» на её месте. В шлеме это единственный
  // способ убрать пульт с пола перед роботом: клавиш M и P там нет.
  const consoleFolds = createConsoleFolds(
    {
      voice: {
        object: voicePipeline.object,
        widthM: VOICE_PIPELINE_W_M,
        heightM: VOICE_PIPELINE_H_M,
        setVisible: (visible) => voicePipeline.setVisible(visible),
        isVisible: () => voicePipeline.isVisible()
      },
      streams: {
        object: streamsPanel.object,
        widthM: STREAMS_PANEL_W_M,
        heightM: STREAMS_PANEL_H_M,
        setVisible: (visible) => streamsPanel.setVisible(visible),
        isVisible: () => streamsPanel.isVisible()
      }
    },
    layoutStorage
  );
  for (const tab of consoleFolds.tabs()) consoleRig.add(tab);
  for (const t of consoleFolds.targets()) {
    pointer.addTarget({ id: t.id, object: t.object, draggable: false });
  }

  // Фон пульта «ГОЛОС» тащит весь пульт по сфере вокруг оператора. Цель
  // регистрируется после всех кнопок пульта, включая «СКРЫТЬ»: кнопки —
  // потомки той же группы, и указатель отдаёт попадание той цели, что
  // зарегистрирована раньше.
  pointer.addTarget({
    id: PIPELINE_DRAG_TARGET_ID,
    object: voicePipeline.object,
    draggable: true,
    minY: CONSOLE_DRAG_MIN_Y_M
  });

  let streamsTargetIds: string[] = [];
  function renderStreams(view: SubscriptionsView): void {
    if (!streamsPanel.render(view)) return;
    for (const id of streamsTargetIds) pointer.removeTarget(id);
    const targets = streamsPanel.targets();
    for (const t of targets) pointer.addTarget({ id: t.id, object: t.object, draggable: false });
    streamsTargetIds = targets.map((t) => t.id);
  }

  // Большой экран-стена перед оператором: на него выводим фронтальную
  // камеру. Стена мостика стоит на z = -4.56 (ROOM_D/2, ADR-0076 R1,
  // ROOM_D = 9.12); экран висит чуть ближе (z = -3.9), лицом к
  // пользователю (facing +Z).
  const mainScreen = new VideoPanel(
    {
      id: "main_screen",
      topic: MAIN_SCREEN_TOPIC,
      position: { ...MAIN_SCREEN_CENTER },
      facing: { x: 0, z: 1 },
      size: { ...MAIN_SCREEN_SIZE },
      selected: false
    },
    { showLabel: false, canvasWidth: 1280, canvasHeight: 720 }
  );
  scene.add(mainScreen.mesh);
  // Рамки детекций поверх видео главного экрана (#6037): дочерние к его мешу, галочка «РАМКИ» в левом верхнем углу.
  const detectionOverlay = createDetectionOverlay({ size: MAIN_SCREEN_SIZE });
  mainScreen.mesh.add(detectionOverlay.object);
  for (const t of detectionOverlay.targets()) {
    pointer.addTarget({ id: t.id, object: t.object, draggable: false });
  }
  // Глубина поверх видео главного экрана (#5785): галочка «ГЛУБИНА» и «◂ 40 % ▸» — в ряду за «РАМКИ».
  const depthOverlay = createDepthOverlay({ size: MAIN_SCREEN_SIZE });
  mainScreen.mesh.add(depthOverlay.object);
  for (const t of depthOverlay.targets()) {
    pointer.addTarget({ id: t.id, object: t.object, draggable: false });
  }
  // Карточка «кто перед роботом» (#5767): левый край видео, поверх рамок; лучом не выбирается.
  const frontPersonCard = createFrontPersonCard({ size: MAIN_SCREEN_SIZE });
  mainScreen.mesh.add(frontPersonCard.object);
  // Вид «глазами робота» (#5796): кнопка — в том же ряду, за «◂ 40 % ▸». Слои пола узнают о нём в applyRobotEyes.
  const robotEyes = createRobotEyes({
    screen: mainScreen.mesh,
    center: MAIN_SCREEN_CENTER,
    size: MAIN_SCREEN_SIZE,
    openSpace: backdrop !== null,
    storage: layoutStorage
  });
  mainScreen.mesh.add(robotEyes.object);
  for (const t of robotEyes.targets()) {
    pointer.addTarget({ id: t.id, object: t.object, draggable: false });
  }
  // Экран-стена со всем дочерним — над слоями пола: лидар и подписи точек на полу за экраном светились поверх нижней
  // половины видео и карточки (запись шлема 18.12.2026, #5767). Порядок — ниже вкладки плана и пультов.
  liftWallScreenOverFloor(mainScreen.mesh);

  // Экран-стена в двух видах (issue #5766): камера во всю стену или план этажа, а камера вставкой в углу.
  // План показывает ту же текстуру карты, что лежит на полу, и те же подписи точек — второй заливки нет.
  const wallPlan: WallPlanHandle = createWallPlan({
    center: MAIN_SCREEN_CENTER,
    size: MAIN_SCREEN_SIZE,
    distanceM: Math.abs(MAIN_SCREEN_CENTER.z),
    placeCamera: (rect) => {
      mainScreen.setState({
        id: "main_screen",
        topic: MAIN_SCREEN_TOPIC,
        position: { x: rect.x, y: rect.y, z: rect.z },
        facing: { x: 0, z: 1 },
        size: { width: rect.width, height: rect.height },
        selected: false
      });
      detectionOverlay.setSize(rect.width, rect.height);
      depthOverlay.setSize(rect.width, rect.height);
      frontPersonCard.setSize(rect.width, rect.height);
      // Последним: в виде «глазами робота» экран во всю стену уходит на ось камеры (#5796).
      robotEyes.setPlanOpen(wallPlan.isOpen());
    },
    onGo: (goal) => navLayer.sendGoalMap(goal),
    onCancelGoal: () => navLayer.cancel()
  });
  scene.add(wallPlan.object);
  // План до первого открытия скрыт; его программы шейдеров собираются заранее вместе со всей сценой — см.
  // `precompileHidden` в конце createCaptainBridge (issue #5579, #5805).
  for (const t of wallPlan.targets()) {
    pointer.addTarget({ id: t.id, object: t.object, draggable: false });
  }
  floorOverlay.onMapTexture((texture, grid) => wallPlan.panel.setMap(texture, grid ? gridRect(grid) : null));

  // #3150: заглушки «поток выключен» по топику — держим здесь, чтобы
  // панели, пересозданные syncPanels (сброс раскладки, смена топика),
  // сразу получали актуальную заглушку, а не чёрный экран до следующего тика.
  const videoPlaceholders = new Map<string, readonly string[]>();

  // Потолочный экран: тот же азимут, что у экрана-стены, но над головой —
  // «смотрю прямо» / «смотрю вверх» повторяет пару камер на роботе.
  // Это фиксированный экран, а не панель PanelManager: панели живут на
  // горизонтальной окружности вокруг оператора (facing только в XZ) и
  // наклон по определению не умеют.
  const ceilingScreen = new VideoPanel(
    {
      id: "ceiling_screen",
      topic: CEILING_SCREEN_TOPIC,
      position: { ...CEILING_SCREEN_POS },
      facing: { x: 0, z: 1 },
      size: { ...CEILING_SCREEN_SIZE },
      selected: false
    },
    { showLabel: false, canvasWidth: 960, canvasHeight: 540 }
  );
  // VideoPanel.applyTransform умеет только rotation.y (панели стоят
  // вертикально). Наклон ставим сами — setState по этому экрану не
  // вызывается, так что перезатирания не будет.
  ceilingScreen.mesh.rotation.x = ceilingScreenPitchRad();
  ceilingScreen.mesh.rotation.z = CEILING_SCREEN_ROLL_RAD;
  scene.add(ceilingScreen.mesh);

  // TARS 1 + TARS 2 (issue #2113, quest #2112) — «кокпит из трёх одинаковых
  // экранов-стен» (решение Шифу 2026-09-08, поверх ADR-0074/0076).
  //
  // Главный экран (FRONT CAM) не трогаем: 4.8 × 2.7, центр (0, 1.5, -3.9).
  // TARS1/TARS2 — две КОПИИ главного экрана того же размера 4.8 × 2.7,
  // по бокам. Каждое крыло шарнирно прижато своей внутренней кромкой к краю
  // главного экрана (вертикальная кромка x = ±2.4 при z = -3.9) и развёрнуто
  // к оператору. Угол между боковым и главным экраном — 130° (внутренний),
  // то есть крыло отогнуто на 50° от плоскости главного (эскиз Шифу:
  // «48 / 48 / 48 при 130°», R39 к главному).
  //
  // Пересечений НЕТ по построению: шарнир крыла сдвинут от кромки главного
  // на TARS_WING_GAP_M (0.2 м) — между ними явный зазор, они не касаются.
  // Дальняя кромка крыла уходит в x = ±(2.6 + 4.8·cos 50°) ≈ ±5.69,
  // поэтому декоративный короб комнаты расширен по ширине ROOM_W 7 → 11.6 м
  // (build_bridge_assets.mjs). ROOM_D не менялся (крылья не выходят за него:
  // far-z ≈ -0.22 лежит внутри [−4.56, +4.56]).
  // Левое крыло (TARS 1): local +X меша направлен к шарниру (краю главного),
  // разворот +50° вокруг вертикали уводит крыло влево-вперёд к оператору.
  const tars1Panel = createTars1TextPanel({ typewriterCps: 90 });
  tars1Panel.mesh.position.set(-TARS_WING_X, TARS_PANEL_Y, TARS_WING_Z);
  tars1Panel.mesh.scale.set(TARS_PANEL_SIZE.width, TARS_PANEL_SIZE.height, 1);
  tars1Panel.mesh.rotation.y = TARS_FLARE_RAD;
  scene.add(tars1Panel.mesh);
  const roomDock = opts.rooms && createRoomDock(tars1Panel.mesh, opts.rooms);
  if (roomDock) {
    scene.add(roomDock.root);
    for (const t of roomDock.buttons) pointer.addTarget({ id: t.id, object: t.object, draggable: false });
  }


  // Правое крыло (TARS 2) — зеркально левому: разворот −50°.
  const tars2Panel = createTars2MetricsPanel();
  tars2Panel.mesh.position.set(TARS_WING_X, TARS_PANEL_Y, TARS_WING_Z);
  tars2Panel.mesh.scale.set(TARS_PANEL_SIZE.width, TARS_PANEL_SIZE.height, 1);
  tars2Panel.mesh.rotation.y = -TARS_FLARE_RAD;
  scene.add(tars2Panel.mesh);

  // Экран «ГОЛОВА» (issue #5895) — основной вид правого крыла (слово владельца 15.12: «может, голову перенести на
  // ТАРС 2?»). Под ним — графики ТАРС 2: открыт экран — графики спрятаны, и наоборот; ТАРС показал графики — экран
  // уступает крыло на время (`yieldFor`, main.ts). Вкладки вынесены над крылом. Шейдеры — в
  // precompileHidden.
  const mindPanel = createMindPanel({ size: TARS_PANEL_SIZE, tabSide: "left" });
  mindPanel.object.position.set(TARS_WING_X, TARS_PANEL_Y, TARS_WING_Z);
  mindPanel.object.rotation.y = -TARS_FLARE_RAD;
  scene.add(mindPanel.object);

  // Вкладка задания доступна, пока жив черновик или ответ ТАРС.
  const taskDraftPanel = createTaskDraftPanel({ size: TARS_PANEL_SIZE });
  taskDraftPanel.object.position.set(TARS_WING_X, TARS_PANEL_Y, TARS_WING_Z);
  taskDraftPanel.object.rotation.y = -TARS_FLARE_RAD;
  scene.add(taskDraftPanel.object);
  for (const t of taskDraftPanel.targets()) {
    if (t.object === taskDraftPanel.tab) continue;
    pointer.addTarget({ id: t.id, object: t.object, draggable: false });
  }
  // Экран «ЛИЦА» (ADR-0135, #6033) использует общий ряд вкладок.
  const facesPanel = createFacesPanel({ size: TARS_PANEL_SIZE });
  facesPanel.object.position.set(TARS_WING_X, TARS_PANEL_Y, TARS_WING_Z);
  facesPanel.object.rotation.y = -TARS_FLARE_RAD;
  scene.add(facesPanel.object);
  // Панель «НАБЛЮДЕНИЕ» (#6158): вкладка в общем ряду, доступна с первого итога; целей луча нет.
  const observePanel = createObservePanel({ size: TARS_PANEL_SIZE });
  observePanel.object.position.set(TARS_WING_X, TARS_PANEL_Y, TARS_WING_Z);
  observePanel.object.rotation.y = -TARS_FLARE_RAD;
  scene.add(observePanel.object);
  // Панель «КОД» (#6949, Ж4): вкладка в общем ряду, доступна, пока код звучит; целей луча нет.
  const codePanel = createCodePanel({ size: TARS_PANEL_SIZE });
  codePanel.object.position.set(TARS_WING_X, TARS_PANEL_Y, TARS_WING_Z);
  codePanel.object.rotation.y = -TARS_FLARE_RAD;
  scene.add(codePanel.object);
  const wing = createWingTabs(mindPanel, tars2Panel.mesh, facesPanel, taskDraftPanel, observePanel, codePanel);
  scene.add(wing.root);
  for (const t of [...wing.buttons, ...facesPanel.targets()]) {
    if (t.object === facesPanel.tab) continue;
    pointer.addTarget({ id: t.id, object: t.object, draggable: false });
  }
  // Крылья — поверх слоёв пола (#5913): карта этажа за крылом больше не светится поверх его нижней части.
  for (const wing of [tars1Panel.mesh, tars2Panel.mesh, mindPanel.object, taskDraftPanel.object]) liftOverFloor(wing);
  liftOverFloor(facesPanel.object);
  liftOverFloor(observePanel.object);
  liftOverFloor(codePanel.object);

  // Arm-state HUD: правый слот HUD-полосы над экраном-стеной.
  // Sprite всегда повёрнут к камере — читается из любой позы оператора.
  // Канвас 512×240 — те же пропорции и стиль, что у индикатора голоса.
  const armCanvas = document.createElement("canvas");
  armCanvas.width = ARM_HUD_CANVAS_W;
  armCanvas.height = ARM_HUD_CANVAS_H;
  const armCtx = armCanvas.getContext("2d");
  if (!armCtx) {
    throw new Error("captain_bridge: failed to acquire arm HUD 2D context");
  }
  const armTexture = new THREE.CanvasTexture(armCanvas);
  armTexture.name = "arm-hud";
  armTexture.minFilter = THREE.LinearFilter;
  armTexture.magFilter = THREE.LinearFilter;
  const armSprite = new THREE.Sprite(
    new THREE.SpriteMaterial({ map: armTexture, depthTest: false, transparent: true })
  );
  armSprite.position.set(HUD_STRIP_SLOTS.arm.x, HUD_STRIP_Y, HUD_STRIP_Z);
  armSprite.scale.set(HUD_STRIP_SLOTS.arm.width, HUD_STRIP_SLOTS.arm.height, 1);
  armSprite.renderOrder = 14; // поверх карты/лидара, как статус
  scene.add(armSprite);

  // В шлеме DOM-кнопки не видно. Дублируем её справа от состояния управления.
  const stopButton = createStopButton("stop");
  const resetButton = createStopButton("reset");
  const acquireButton = createStopButton("acquire");
  stopButton.position.set(HUD_STRIP_SLOTS.arm.x + 0.9, HUD_STRIP_Y, HUD_STRIP_Z);
  resetButton.position.set(-2.95, HUD_STRIP_Y, HUD_STRIP_Z);
  acquireButton.position.set(-3.85, HUD_STRIP_Y, HUD_STRIP_Z);
  const stopControls = [stopButton, resetButton, acquireButton];
  for (const button of stopControls) {
    scene.add(button);
    pointer.addTarget({ id: button.name, object: button, draggable: false });
  }
  let stopAction: StopAction | null = null;
  function setStopAction(action: StopAction | null): void {
    stopAction = action;
    resetButton.visible = stopButton.visible && action === "reset";
    acquireButton.visible = stopButton.visible && action === "acquire";
  }

  // Три состояния плитки (#5594): взвод стика и руль — разные вещи. «ЖДУ РУЛЬ» — стик взведён, арбитр руль
  // ещё не подтвердил, twist не идёт. Пояснение note под состоянием — почему руль не выдан или снят: в шлеме
  // другой подсказки нет (тосты клиента — DOM, в immersive-vr не видны). Оно идёт в две строки крупным кеглем
  // (armHudLayout): одной строкой в 30 px его было не прочесть — 10 dmm при норме от 20 (#5550).
  // Слова плитки — в state/supervisor_state.ts (ARM_HUD_TITLE, ARM_HUD_WORDS): по-русски, как «ЖДУ РУЛЬ»; до
  // #5837 рядом с ним стояли DISARM и ARM.
  const ARM_HUD_COLORS: Record<ArmHudState, string> = {
    disarmed: "#8b98a5",
    waiting: "#f5c211",
    armed: "#2ec27e"
  };

  function drawArmHud(state: ArmHudState, note: string): void {
    const ctx = armCtx!;
    ctx.clearRect(0, 0, armCanvas.width, armCanvas.height);
    const look = { text: ARM_HUD_WORDS[state], color: ARM_HUD_COLORS[state] };
    // Тёмная подложка + holo-кант — единый стиль HUD-полосы.
    ctx.fillStyle = "rgba(10, 13, 17, 0.82)";
    ctx.fillRect(0, 0, armCanvas.width, armCanvas.height);
    ctx.strokeStyle = "rgba(68, 221, 255, 0.55)";
    ctx.lineWidth = 4;
    ctx.strokeRect(2, 2, armCanvas.width - 4, armCanvas.height - 4);
    // Цветной индикатор слева.
    ctx.fillStyle = look.color;
    ctx.fillRect(0, 0, 16, armCanvas.height);
    // Подпись слота мелко сверху и состояние крупно; с пояснением — состояние и строки причины.
    const noteLines = armNoteLines(note);
    const layout = armHudLayout(noteLines.length);
    ctx.textBaseline = "middle";
    if (layout.labelY !== null) {
      ctx.fillStyle = "#8b98a5";
      ctx.font = `bold ${ARM_HUD_LABEL_PX}px monospace`;
      ctx.fillText(ARM_HUD_TITLE, ARM_HUD_TEXT_X, layout.labelY);
    }
    ctx.fillStyle = look.color;
    ctx.font = `bold ${ARM_HUD_STATE_PX}px monospace`;
    ctx.fillText(look.text, ARM_HUD_TEXT_X, layout.stateY);
    ctx.fillStyle = "#f5c211";
    ctx.font = `bold ${ARM_HUD_NOTE_PX}px monospace`;
    const noteRoom = ARM_HUD_CANVAS_W - ARM_HUD_TEXT_X - ARM_HUD_TEXT_RIGHT_PAD;
    noteLines.forEach((line, index) => ctx.fillText(line, ARM_HUD_TEXT_X, layout.noteYs[index], noteRoom));
    markTextureDirty(armTexture);
  }
  drawArmHud("disarmed", "");

  let shownArmState: ArmHudState = "disarmed";
  let shownArmNote = "";

  function setArmState(state: ArmHudState, note = ""): void {
    // Плитку зовут на каждом тике teleop: канвас перерисовывается только при перемене.
    if (state === shownArmState && note === shownArmNote) return;
    shownArmState = state;
    shownArmNote = note;
    drawArmHud(state, note);
  }

  // Status HUD (Wave 3.A / R8): battery, Wi-Fi, скорость, RTT, режим.
  // Левый (широкий) слот HUD-полосы над экраном-стеной.
  const statusHud = createStatusHud({
    position: { x: HUD_STRIP_SLOTS.status.x, y: HUD_STRIP_Y, z: HUD_STRIP_Z },
    scale: { x: HUD_STRIP_SLOTS.status.width, y: HUD_STRIP_SLOTS.status.height }
  });
  scene.add(statusHud.sprite);

  // #3151: навигационный слой (путь Nav2, след, nav-цель, отмена). Кормится
  // позой из map_2d (ingestMapFrame) и лучом указателя (updatePointer).
  const navLayer: NavLayerHandle = createNavLayer({
    send: (cmd) => opts.onNavCommand?.(cmd) ?? false,
    onStatusLine: (line) => statusHud.setNav(line),
    notify: (text, level) => opts.onNavNotify?.(text, level),
    pointer,
    onPlan: (plan) => showPlanOnWall(plan)
  });
  scene.add(navLayer.overlay.object);

  /** План этажа на экране-стене: то же, что слой навигации кладёт на пол, мебель и стены; подписи — из его атласа. */
  function showPlanOnWall(plan: NavPlan): void {
    const labels = navLayer.overlay.waypoints.atlas();
    wallPlan.panel.setLabelAtlas(labels.texture, labels.cells, labels.planCells);
    wallPlan.panel.setPlan(plan);
  }

  // Voice state indicator (AV-20): средний слот HUD-полосы, между
  // таблицей статуса и ARM. Компактнее статуса: это не «главный HUD», а
  // индикатор активности микрофона при работе с PTT на гриппах (аудит §4-bis).
  const voiceIndicator: VoiceStateIndicator = createVoiceStateIndicator({
    position: { x: HUD_STRIP_SLOTS.voice.x, y: HUD_STRIP_Y, z: HUD_STRIP_Z },
    scale: { x: HUD_STRIP_SLOTS.voice.width, y: HUD_STRIP_SLOTS.voice.height }
  });
  voiceIndicator.sprite.renderOrder = 14;
  scene.add(voiceIndicator.sprite);

  // Phase 2.1 environment (loaded lazily via loadEnvironment()).
  let environment: BridgeAssetHandle | null = null;
  const environmentBaseUrl = opts.environmentBaseUrl === null ? null : (opts.environmentBaseUrl ?? "/models/environment/");

  // Hero props (Tripo3D, 2026-09-26) — расставляются после загрузки
  // environment-GLB. Масштаб моделей Tripo3D неизвестен заранее, поэтому
  // позиция/размер вычисляются из bounding box под целевые размеры сцены.
  function placeHeroProps(env: BridgeAssetHandle): void {
    const g = env.groups;

    // Палуба (bridge_floor.glb) — белый металл без карты окружения, на
    // экране выходила светло-серой плитой: карта и лидар на ней терялись.
    // Притемняем до графита — голо-слои (карта аддитивная) читаются на ней.
    g.floor?.traverse((obj) => {
      const mat = (obj as THREE.Mesh).material as THREE.MeshStandardMaterial | undefined;
      if (mat && "color" in mat) {
        mat.color.setHex(DECK_TINT);
        mat.needsUpdate = true;
      }
    });

    // Подиум — под оператором (спавн (0,0,0)), диаметр ~2 м.
    if (g.heroPlatform) placeOnFloor(g.heroPlatform, 0, 0, { width: 2 });

    // Рамка экрана — ЗА главным экраном: полотно рамки ровно под видео
    // (4.8 × 2.7, центр (0, 1.5, −3.9)), видео на 1 см впереди переднего
    // канта, вокруг остаётся безель. Геометрия модели и почему масштаб
    // раздельный по осям — BRIDGE_SCREEN_FACE / fitScreenFrame.
    if (g.heroScreen) {
      g.heroScreen.scale.setScalar(1);
      g.heroScreen.position.set(0, 0, 0);
      g.heroScreen.updateMatrixWorld(true);
      const fit = fitScreenFrame(new THREE.Box3().setFromObject(g.heroScreen), BRIDGE_SCREEN_FACE, {
        center: { ...MAIN_SCREEN_CENTER },
        width: MAIN_SCREEN_SIZE.width,
        height: MAIN_SCREEN_SIZE.height,
        depth: SCREEN_FRAME_DEPTH_M,
        gap: SCREEN_FRAME_GAP_M,
      });
      if (fit) {
        g.heroScreen.scale.set(fit.scale.x, fit.scale.y, fit.scale.z);
        g.heroScreen.position.set(fit.position.x, fit.position.y, fit.position.z);
      }
      // Материал модели — metalness 1 / roughness 1. IBL на мостике выключен
      // (bridge_assets: HDR засвечивал стены), а чистый металл без карты
      // окружения ambient/directional почти не отражает — безель выходил
      // чёрным пятном на тёмной стене. Приглушаем металл, текстура остаётся.
      g.heroScreen.traverse((obj) => {
        const mat = (obj as THREE.Mesh).material as THREE.MeshStandardMaterial | undefined;
        if (mat && "metalness" in mat && mat.metalness > SCREEN_FRAME_MAX_METALNESS) {
          mat.metalness = SCREEN_FRAME_MAX_METALNESS;
          mat.needsUpdate = true;
        }
      });
      g.heroScreen.visible = !robotEyes.active();
    }
  }

  async function loadEnvironment(): Promise<BridgeAssetHandle | null> {
    if (environment) return environment;
    if (environmentBaseUrl === null) return null;
    // Логотип на палубу. Грузится параллельно окружению и намеренно НЕ
    // ожидается: это декорация, из-за неё мостик не должен ждать.
    void floorOverlay.loadLogo();
    try {
      // Камера — чтобы шейдеры моделей компилировались в фоне, до показа:
      // окружение догружается уже во время сеанса, и синхронная компиляция
      // в кадре — это рывок и тишина в канале дольше порога сторожа (#5579).
      // HDR не грузим: карта окружения на мостике не используется.
      environment = await loadBridgeAssets(scene, renderer, {
        baseUrl: environmentBaseUrl,
        camera,
        // В открытом пространстве стен нет (issue #5663).
        walls: backdrop === null,
      });
      placeHeroProps(environment);
      // Текстуры окружения — на GPU сразу, а не когда оператор впервые
      // повернёт к ним голову (#5539).
      warmSceneTextures(renderer, scene);
    } catch (err) {
      // Fail soft: keep the procedural fallback floor + grid so the scene
      // remains usable in environments where the GLB cannot be served
      // (offline dev, missing static server, CDN failure). Log once.
      // eslint-disable-next-line no-console
      console.warn("[captain_bridge] bridge environment failed to load, falling back to procedural scene:", err);
      environment = null;
    }
    return environment;
  }

  function syncPanels(): void {
    const states = panelMgr.list();
    const seen = new Set<string>();
    for (const s of states) {
      seen.add(s.id);
      let vp = videoPanels.get(s.id);
      if (!vp) {
        vp = new VideoPanel(s);
        scene.add(vp.mesh);
        videoPanels.set(s.id, vp);
        // Панель становится целью указателя: наводится, кликается, тянется.
        pointer.addTarget({ id: s.id, object: vp.mesh, draggable: true });
      } else {
        vp.setState(s);
      }
      // Подпись в углу панели — имя потока словами оператора, а не именем каталога (issue #5837).
      vp.setLabel(streamTitle(s.topic));
      vp.setPlaceholder(videoPlaceholders.get(s.topic) ?? null);
      vp.setHighlight(highlightFor(s.id, s.selected));
    }
    for (const [id, vp] of videoPanels.entries()) {
      if (!seen.has(id)) {
        scene.remove(vp.mesh);
        pointer.removeTarget(id);
        vp.dispose();
        videoPanels.delete(id);
      }
    }
  }

  function highlightFor(id: string, selected: boolean): "none" | "hover" | "selected" {
    if (selected) return "selected";
    return pointer.getHovered() === id ? "hover" : "none";
  }

  // Рамка наведения для кнопок: один меш, переезжает на цель под лучом
  // (hover_frame.ts).
  const hoverFrame = createHoverFrame();
  scene.add(hoverFrame.object);

  /** Поставить рамку на цель под лучом (или спрятать, если цели нет). */
  function updateHoverFrame(): void {
    const id = pointer.getHovered();
    // Панели подсвечиваются своим тоном — рамка им не нужна и только
    // перекрывала бы кадр видео.
    // Область карты на плане — тоже: рамка вокруг всей карты ничего не говорит, точку под лучом план метит сам.
    if (id === null || videoPanels.has(id) || id === PIPELINE_DRAG_TARGET_ID || id === MAP_AREA_TARGET_ID) {
      hoverFrame.place(null);
      return;
    }
    hoverFrame.place(pointer.getTarget(id)?.object ?? null);
  }

  function refreshHighlights(): void {
    for (const s of panelMgr.list()) {
      videoPanels.get(s.id)?.setHighlight(highlightFor(s.id, s.selected));
    }
    updateHoverFrame();
  }

  /** Вид сменился (#5796): всё, что лежит на полу робота, — в масштаб вида, рамка и вкладка экрана — за экраном. */
  function applyRobotEyes({ active, view }: RobotEyesState): void {
    lidar.setView(view);
    floorOverlay.setView(view);
    navLayer.setView(view);
    wallPlan.placeTab(active ? mainScreen.mesh : null);
    // Рамка и подложка HUD-полосы над ней — железо на стене мостика: в окне «глазами робота» его нет. В комнате
    // оболочка — это ещё и стены, и она остаётся.
    const frame = environment?.groups.heroScreen;
    if (frame) frame.visible = !active;
    if (backdrop) shell.object.visible = !active;
    updateHoverFrame();
  }
  robotEyes.start(applyRobotEyes);

  function initLayout(): void {
    // AV-25: пробуем восстановить сохранённую раскладку; если в
    // localStorage пусто/битый JSON/чужой version — берём дефолт.
    if (!applyStoredLayout()) {
      panelMgr.resetLayout();
    }
    syncPanels();
    restorePipelinePos();
    // Пульт «ГОЛОС» мог встать на сохранённое место — вкладка идёт за ним.
    consoleFolds.syncTab("voice");
  }

  // AV-25: дебаунс-сохранение раскладки (500мс после последнего
  // изменения). На каждый кадр драга писать в localStorage — слишком
  // дорого; на отпускание делаем flush, чтобы схваченный layout не
  // потерялся при экстренном закрытии страницы.
  function scheduleLayoutSave(): void {
    layoutSaver?.schedule(() => serializeLayout(panelMgr.list()));
  }
  function flushLayoutSave(): void {
    layoutSaver?.flush(() => serializeLayout(panelMgr.list()));
  }

  // AV-25-расширение: позиция панели голосового пайплайна тоже переживает
  // перезапуск клиента. Отдельный ключ — панель не видео-поток и живёт вне
  // PanelManager. Битый JSON/чужой version → дефолт (молча не молчим: warn).
  const PIPELINE_POS_STORAGE_KEY = "rob_box_quest.voice_pipeline_pos.v1";
  // Версия записи. 2 — панель переехала с +60° на −100° (ребаланс флангов
  // 29.09): сохранённая позиция v1 стояла бы перед крылом TARS2, её
  // отбрасываем — как раскладку панелей (PANEL_LAYOUT_VERSION). 3 — панель
  // стала пультом спереди-внизу (#5550): позиция v2 оставила бы её за плечом
  // в 2,4 м. Координаты — в группе пультов, то есть относительно расчётной
  // высоты глаз: запись не зависит от того, сидел оператор или стоял.
  const PIPELINE_POS_VERSION = 3;

  // Диагностика 2026-09-08 (nightly-review-fix, issue "voice button stuck
  // on main screen"): в отличие от panel_layout_store (там позиция всегда
  // пересчитывается из angleDeg + ФИКСИРОВАННОГО радиуса 2.0, см.
  // panel_layout_store.ts:positionFromAngleAndHeight — устойчиво к любым
  // изменениям геометрии), этот ключ хранит СЫРЫЕ мировые координаты и до
  // сих пор восстанавливал их без всякой проверки. Раскопки git log
  // показали: 2026-09-03 (b0c338a9) панель стала перетаскиваемой и её
  // позиция начала сохраняться; 2026-09-03..09-08 в PointerSystem.radiusOf
  // жил баг (issue #2143 / ADR-0072), тянувший панель к лицу оператора с
  // каждым повторным захватом ("после 3-4 захватов — 0.3 м от лица").
  // Баг в pointer.ts пофиксили (setCenter + честный 3D radiusOf), но САМ
  // ключ в localStorage — нет: если у оператора уже была захвачена
  // "убежавшая" позиция, она восстанавливается по сей день, и фикс #2150
  // на неё не влияет никак. Отсюда и "чиним - а на шлеме всё как было".
  //
  // Минимальная защита без версионирования (версия геометрии панели не
  // менялась после b0c338a9, так что version-bump тут не поможет сам по
  // себе): отбрасываем сохранённую позицию, если её 3D-расстояние от
  // дефолтного центра оператора (0, EYE_HEIGHT_M, 0) выходит за разумные
  // границы — либо "прилипло к лицу" (создуп-баг), либо улетело за пределы
  // мостика. Пульт по умолчанию стоит в CONSOLE_DISTANCE_M (1,2 м) от глаз;
  // границы дают запас на осознанный драг оператора, но отсекают явный
  // мусор.
  const PIPELINE_POS_MIN_DIST_M = 0.8;
  const PIPELINE_POS_MAX_DIST_M = 4.0;

  function savePipelinePos(): void {
    if (!layoutStorage) return;
    const p = voicePipeline.getPosition();
    layoutStorage.setItem(
      PIPELINE_POS_STORAGE_KEY,
      JSON.stringify({ version: PIPELINE_POS_VERSION, x: p.x, y: p.y, z: p.z })
    );
  }

  function restorePipelinePos(): void {
    if (!layoutStorage) return;
    const raw = layoutStorage.getItem(PIPELINE_POS_STORAGE_KEY);
    if (!raw) return;
    try {
      const d = JSON.parse(raw) as { version?: number; x?: number; y?: number; z?: number };
      if (
        d &&
        d.version === PIPELINE_POS_VERSION &&
        typeof d.x === "number" &&
        typeof d.y === "number" &&
        typeof d.z === "number"
      ) {
        const dist = Math.hypot(d.x - 0, d.y - EYE_HEIGHT_M, d.z - 0);
        if (dist < PIPELINE_POS_MIN_DIST_M || dist > PIPELINE_POS_MAX_DIST_M) {
          // eslint-disable-next-line no-console
          console.warn(
            `[captain_bridge] restorePipelinePos: сохранённая позиция на расстоянии ${dist.toFixed(2)} м ` +
              `от оператора вне допустимых границ [${PIPELINE_POS_MIN_DIST_M}, ${PIPELINE_POS_MAX_DIST_M}] м ` +
              "(похоже на наследие бага #2143 drag-creep) — игнорируем, стираем ключ, панель остаётся на дефолтной позиции"
          );
          layoutStorage.removeItem(PIPELINE_POS_STORAGE_KEY);
          return;
        }
        voicePipeline.setPosition(d.x, d.y, d.z);
      } else if (d && typeof d.version === "number" && d.version !== PIPELINE_POS_VERSION) {
        // Позиция под старые дефолты — стираем, панель встаёт на новое место.
        // eslint-disable-next-line no-console
        console.info(`[captain_bridge] restorePipelinePos: version ${d.version} ≠ ${PIPELINE_POS_VERSION} — дефолтная позиция`);
        layoutStorage.removeItem(PIPELINE_POS_STORAGE_KEY);
      }
    } catch (err) {
      // eslint-disable-next-line no-console
      console.warn("[captain_bridge] restorePipelinePos: invalid JSON, using default", err);
    }
  }

  // AV-25: сброс к default по клавише R (desktop) или из help-overlay.
  // Стираем сохранённое и пересоздаём панели.
  function resetPanelLayout(): void {
    layoutStorage?.removeItem(PANEL_LAYOUT_STORAGE_KEY);
    layoutSaver?.cancel();
    panelMgr.resetLayout();
    syncPanels();
    // Раскладка по умолчанию — все пульты показаны.
    consoleFolds.showAll();
    refreshHighlights();
    opts.onVideoTopicsReset?.(videoTopics());
  }

  // Видимый луч + курсор в точке попадания. Держим на уровне сцены, а не
  // как child контроллера: PointerSystem считает попадание в мировых
  // координатах, и рисовать надо ровно то, что он посчитал.
  const pointerBeam: PointerBeamHandle = createPointerBeam();
  scene.add(pointerBeam.object);

  function updatePointer(ray: PointerRay | null): void {
    // Сфера драга живёт вокруг головы оператора. Камера в VR может
    // уехать из (0, 1.6, 0) — local-floor mode позволяет отойти от
    // стартовой точки и наклониться. Без `setCenter` каждый кадр
    // панели катались бы вокруг начала координат, а не вокруг
    // оператора: чем дальше он ушёл, тем сильнее панель «прилипала
    // не туда» (issue #2143 §1.1). Центр обновляем ДО update(ray), и
    // в частности ДО первого `radiusOf(id)` в момент justPressed —
    // иначе при захвате панели в стороне от старта координат
    // `dragRadius` посчитается от старого центра.
    pointer.setCenter({
      x: camera.position.x,
      y: camera.position.y,
      z: camera.position.z
    });
    pointer.update(ray);
    pointerBeam.update(ray, pointer.getHit());
    // #3151: жест nav-цели. Панель/кнопка под лучом приоритетнее пола.
    navLayer.updatePointer(ray, pointer.getHit().id !== null);
    // #5766: булавка и протяжка на плане этажа.
    wallPlan.pointer(pointer.getHit());
  }

  // ---------- AV-27: TTS picker (3D-меню выбора голоса) ----------
  //
  // Постоянной точки входа в сцене нет: меню открывается по кнопке TTS на
  // панели голосового пайплайна (`openTtsPickerNearPipeline`) или клавишей V
  // на десктопе (`openTtsPicker`). Отдельная вкладка VOICE, что висела
  // всегда слева у экрана-стены, убрана — она торчала на главном экране.

  const ttsPicker: TtsPickerMenuHandle = createTtsPickerMenu();
  scene.add(ttsPicker.object);

  // Позиция открытия клавишей V: у экрана-стены, той же ориентации (facing
  // +Z) — там, где раньше висела вкладка VOICE.
  const TTS_MENU_ANCHOR = new THREE.Vector3(-1.35, 0.95, -3.85);

  /** Пере-регистрация целей меню: только пока оно открыто. */
  let ttsTargetIds: string[] = [];

  function syncTtsTargets(): void {
    for (const id of ttsTargetIds) pointer.removeTarget(id);
    ttsTargetIds = [];
    if (!ttsPicker.isVisible()) return;
    for (const t of ttsPicker.targets()) {
      pointer.addTarget({ id: t.id, object: t.object, draggable: false, modal: true });
      ttsTargetIds.push(t.id);
    }
  }

  function renderTtsPicker(state: TtsPickerState): void {
    ttsPicker.render(state);
    // Набор активных целей зависит от состояния (APPLY/STOP гаснут,
    // строки появляются) — держим PointerSystem в синхроне.
    syncTtsTargets();
  }

  function openTtsPicker(): void {
    if (ttsPicker.isVisible()) return;
    // Ставим меню на точку привязки, чтобы оно оказалось на том же
    // радиусе и повороте, что панели.
    const p = TTS_MENU_ANCHOR;
    ttsPicker.show(new THREE.Vector3(p.x, p.y, p.z), 0);
    syncTtsTargets();
  }

  function openTtsPickerNearPipeline(): void {
    if (ttsPicker.isVisible()) return;
    // Меню встаёт над пультом «ГОЛОС», как экран над клавиатурой: на его
    // азимуте (пульт могли перетащить), вертикально, от кромки пульта вверх,
    // и ужато так, что самый длинный список кончается на +22° — оператор
    // поднимает глаза от кнопки и видит его целиком. В позе самого пульта
    // меню 1,3 × 2 м легло бы на колени.
    const azimuthDeg = sightAngles(voicePipeline.getPosition()).azimuthDeg;
    const placement = consoleMenuPlacement(azimuthDeg, TTS_MENU_HEIGHT_M);
    ttsPicker.showAbove(
      new THREE.Vector3(placement.bottom.x, placement.bottom.y + consoleRig.position.y, placement.bottom.z),
      placement.yawRad,
      placement.scale
    );
    syncTtsTargets();
  }

  function closeTtsPicker(): void {
    if (!ttsPicker.isVisible()) return;
    ttsPicker.hide();
    syncTtsTargets();
  }

  function handleTtsTarget(action: TtsPickerTarget): void {
    if (action.kind === "launch") {
      if (ttsPicker.isVisible()) closeTtsPicker();
      else openTtsPicker();
    } else if (action.kind === "close") {
      closeTtsPicker();
    }
    // Остальные действия (select / preview / apply / stop) — забота
    // main.ts: только он знает про сокет и стор. Открытие/закрытие
    // обрабатываем здесь, потому что это чистая геометрия сцены.
    opts.onTtsPickerAction?.(action);
  }

  function videoTopics(): string[] {
    // Поток глубины — слой экрана-стены (#5785): строка пульта «ПОТОКИ» есть, подписка — пока стоит галочка.
    const topics = new Set<string>([MAIN_SCREEN_TOPIC, CEILING_SCREEN_TOPIC, DEPTH_OVERLAY_TOPIC]);
    for (const s of panelMgr.list()) topics.add(s.topic);
    return [...topics];
  }

  function ingestMapFrame(payload: Uint8Array): boolean {
    const before = floorOverlay.lastMapFrame();
    const ok = floorOverlay.ingestMapPayload(payload);
    // #3151: поза робота → навигационный слой. Только из НОВОГО кадра:
    // битый кадр не должен освежать старую позу.
    const after = floorOverlay.lastMapFrame();
    if (after && after !== before) {
      navLayer.setPose(after.robot);
      if (after.robot) opts.onRobotYaw?.(after.robot.yaw);
    }
    return ok;
  }

  function setVideoPlaceholder(topic: string, lines: readonly string[] | null): void {
    if (lines) videoPlaceholders.set(topic, lines);
    else videoPlaceholders.delete(topic);
    if (topic === MAIN_SCREEN_TOPIC) mainScreen.setPlaceholder(lines);
    if (topic === CEILING_SCREEN_TOPIC) ceilingScreen.setPlaceholder(lines);
    for (const vp of videoPanels.values()) if (vp.topic === topic) vp.setPlaceholder(lines);
  }

  function toggleConsole(key: ConsoleKey): boolean {
    const visible = consoleFolds.toggle(key);
    refreshHighlights();
    return visible;
  }

  function ingestPanelFrame(topic: string, jpeg: Uint8Array): boolean {
    if (topic === MAIN_SCREEN_TOPIC) {
      // #5785: к кадру цвета — глубина, снятая почти одновременно (штампы в JPEG).
      depthOverlay.noteColor(jpeg, performance.now());
      return mainScreen.ingestJpeg(jpeg);
    }
    if (topic === DEPTH_OVERLAY_TOPIC) depthOverlay.ingestDepth(jpeg);
    if (topic === CEILING_SCREEN_TOPIC) return ceilingScreen.ingestJpeg(jpeg);
    for (const vp of videoPanels.values()) {
      if (vp.topic === topic) return vp.ingestJpeg(jpeg);
    }
    return false;
  }

  function setRobotStatus(status: RobotStatus | null): void {
    statusHud.setStatus(status);
  }

  /**
   * Voice state (0x1202) → индикатор. Парсинг в чистой функции
   * (parseVoiceState) — битый payload не падает, мы просто его пропускаем.
   * До первого кадра показываем «—» (state="unknown").
   */
  function setVoiceState(payload: Uint8Array | null): VoiceStateFrame | null {
    if (!payload) {
      voiceIndicator.setState(null);
      return null;
    }
    const frame: VoiceStateFrame | null = parseVoiceState(payload);
    if (frame) voiceIndicator.setState(frame);
    return frame;
  }

  // ---------- render loop ----------

  let running = false;
  let raf = 0;
  // AV-25 / B4: FPS-счётчик. Скользящее среднее по 60 кадрам,
  // значение в HUD обновляется раз в 500мс (а не на каждый кадр —
  // иначе цифра дрожит, а текстура перерисовывается 90 раз/сек).
  const fpsMeter = new FpsMeter({ windowSize: 60 });

  function tickFps(now: number): void {
    // Один вызов на кадр и в desktop-loop, и в XR animation loop: печать/
    // курсор/статус консоли ТАРС 1 (сама решает, нужна ли перерисовка).
    tars1Panel.tick(now);
    mindPanel.tick(now);
    taskDraftPanel.tick(now);
    facesPanel.tick(now);
    wing.sync();
    roomDock?.tick(now);
    detectionOverlay.tick(now);
    depthOverlay.tick(now);
    fpsMeter.push(now);
    if (!fpsMeter.shouldUpdate(500, now)) return;
    const v = fpsMeter.value();
    statusHud.setFps(v > 0 ? v : null);
    fpsMeter.markUpdated(now);
  }

  // ---------- Ширина видеопотока по размеру панели в кадре (issue #5788) ----------

  const streamWidths = opts.onStreamWidth
    ? new StreamWidthSelector(opts.onStreamWidth, opts.streamWidthOverride ?? { mode: "auto" })
    : null;
  const headPosition = new THREE.Vector3();
  const drawingBufferSize = new THREE.Vector2();

  /** Фокус проекции в точках буфера кадра: в шлеме — одного глаза, в окне — канваса. */
  function projectionFocalPx(): number {
    if (renderer.xr.isPresenting) {
      const eye = renderer.xr.getCamera().cameras[0];
      if (eye) return (eye.projectionMatrix.elements[0] * eye.viewport.z) / 2;
    }
    renderer.getDrawingBufferSize(drawingBufferSize);
    return (camera.projectionMatrix.elements[0] * drawingBufferSize.x) / 2;
  }

  function* streamPanels(): Generator<StreamPanelView> {
    for (const panel of [mainScreen, ceilingScreen, ...videoPanels.values()]) {
      yield { topic: panel.topic, widthM: panel.widthM, distanceM: panel.distanceFrom(headPosition) };
    }
    // Слой глубины (#5785) — «панель» своего потока: без неё подписка шла бы без max_width и кадр приходил как есть
    // (#5788). Слой полупрозрачный, поэтому ему хватает половины ширины экрана-стены.
    if (depthOverlay.enabled()) {
      yield { topic: DEPTH_OVERLAY_TOPIC, widthM: mainScreen.widthM / 2, distanceM: mainScreen.distanceFrom(headPosition) };
    }
  }

  function updateStreamWidths(now: number): void {
    if (streamWidths === null || !streamWidths.due(now)) return;
    camera.getWorldPosition(headPosition);
    streamWidths.update(now, projectionFocalPx(), streamPanels());
  }

  // ---------- Кадр не заливается, пока на панель не смотрят (issue #5797) ----------

  const panelViewGate = new PanelViewGate();

  function* panelsInView(): Generator<PanelInView> {
    for (const panel of [mainScreen, ceilingScreen, ...videoPanels.values()]) {
      yield { corners: panel.cornersIn(camera.matrixWorldInverse), setInView: (inView) => panel.setInView(inView) };
    }
  }

  /**
   * Поза и проекция — из прошлого кадра: в шлеме three.js кладёт их в `camera` при отрисовке (общее поле зрения
   * двух глаз). Сужение поля зрения — только в шлеме: у края линзы картинка размыта, у края окна — нет.
   */
  function updatePanelsInView(now: number): void {
    if (!panelViewGate.due(now)) return;
    const insetDeg = renderer.xr.isPresenting ? PANEL_VIEW_INSET_XR_DEG : 0;
    panelViewGate.update(now, camera.projectionMatrix.elements, insetDeg, panelsInView());
  }

  /** Период прогрева текстур, кадров: около секунды на 90 Гц. */
  const WARM_PERIOD_FRAMES = 90;
  let frameIndex = 0;

  /**
   * Один кадр — общий для десктопного цикла и цикла XR. Порядок важен
   * (issue #5539): сначала анимация панелей (она помечает текстуры),
   * затем все заливки, и только потом отрисовка — внутри `render()`
   * текстуры уже не заливаются.
   */
  /** Самая долгая работа кадра до `renderer.render()` с прошлого `frameTiming()`, мс. */
  let prepMaxMs = 0;

  function renderFrame(_time?: number, xrFrame?: unknown): void {
    const now = performance.now();
    // В сеансе XR кадр рисует только цикл XR — он зовёт с кадром XR, и только
    // в его вызове буфер шлема действителен. Вызов без кадра (оконный цикл)
    // не рисует ничего; сводка client_report такие вызовы считает — их быть
    // не должно. FPS в HUD поэтому считается по кадрам XR.
    if (isStrayRender(renderer.xr.isPresenting, xrFrame)) {
      opts.onFrame?.(now, 0, true);
      return;
    }
    backdrop?.tick(now);
    tickFps(now);
    updateStreamWidths(now);
    updatePanelsInView(now);
    // Пульты идут за высотой глаз. В шлеме `camera.position` — поза головы
    // из прошлого кадра XR (three.js обновляет её в render()), на десктопе —
    // расчётные 1,6 м, и группа стоит на месте.
    const rigY = updateEyeAnchor(eyeAnchor, camera.position.y, now);
    if (rigY !== consoleRig.position.y) {
      consoleRig.position.y = rigY;
      robotEyes.setEyeHeight(OPERATOR_EYE_HEIGHT_M + rigY);
      updateHoverFrame();
    }
    // Прогрев раз в WARM_PERIOD_FRAMES кадров и в самом первом кадре: меню
    // и панели, созданные на ходу, попадают на GPU до того, как их покажут.
    // Уже залитое three.js пропускает сам.
    if (frameIndex % WARM_PERIOD_FRAMES === 0) warmSceneTextures(renderer, scene);
    frameIndex += 1;
    uploads.flush(renderer);
    lateUploads.beginRender();
    const renderStart = performance.now();
    prepMaxMs = Math.max(prepMaxMs, renderStart - now);
    try {
      renderer.render(scene, camera);
    } finally {
      lateUploads.endRender();
    }
    opts.onFrame?.(now, performance.now() - renderStart, false);
  }

  function loop(): void {
    if (!running) return;
    raf = requestAnimationFrame(loop);
    renderFrame();
  }

  function startDesktopLoop(): void {
    if (running) return;
    running = true;
    loop();
  }

  function stopDesktopLoop(): void {
    if (!running) return;
    running = false;
    cancelAnimationFrame(raf);
  }

  const desktopLoop = { start: startDesktopLoop, stop: stopDesktopLoop };

  function start(): () => void {
    if (running) return () => undefined;
    startDesktopLoop();
    return stopDesktopLoop;
  }

  function resize(): void {
    const w = window.innerWidth;
    const h = window.innerHeight;
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h);
  }
  window.addEventListener("resize", resize);

  // ---------- XR (опционально) ----------

  // Визуализация XR-контроллеров: ray из targetRaySpace + маркер grip.
  // Позиции/ориентацию подставляет three.js из XR-кадров автоматически.
  const controllerGrips: THREE.Mesh[] = [];
  const GRIP_IDLE_COLOR = 0x556677;
  const GRIP_ACTIVE_COLOR = 0x2ec27e;

  function setControllerActive(active: boolean): void {
    for (const grip of controllerGrips) {
      (grip.material as THREE.MeshBasicMaterial).color.set(active ? GRIP_ACTIVE_COLOR : GRIP_IDLE_COLOR);
    }
  }

  async function attachXrSession(session: XRSession): Promise<void> {
    if (opts.enableXr === false) return;
    // Отрисовку отдаём циклу XR ДО начала сеанса (xr_render_loop.ts): цикл
    // рендерера назначается перед setSession, и начало сеанса само
    // останавливает оконный цикл three.js. Раньше цикл назначался после —
    // оконный запускался заново и весь сеанс рисовал в буфер шлема второй
    // раз, вне кадра XR (issue #5539). Свой десктопный цикл останавливается
    // там же: второй render() в буфер XR не нужен ни от кого (#2144).
    stopButton.visible = Boolean(opts.onEmergencyStop);
    setStopAction(stopAction);
    session.addEventListener("end", () => {
      for (const button of stopControls) button.visible = false;
    }, { once: true });
    await handRenderLoopToXr(renderer, session, renderFrame, desktopLoop);

    // Контроллеры: добавляем по одному разу (повторный вход в VR не дублирует).
    for (let i = 0; i < 2; i++) {
      if (controllerGrips[i]) continue;
      const root = renderer.xr.getController(i);
      // Луч НЕ рисуем здесь: раньше на каждый контроллер вешалась Line
      // фиксированной длины 1.5 м, которая не доставала до панелей (они
      // на 2.4–4 м) и была того же цвета, что подсветка кнопок. Теперь
      // луч один, общий, и рисует его pointerBeam — по реальному
      // попаданию активной руки (см. interaction/pointer_beam.ts).
      const grip = new THREE.Mesh(
        new THREE.CylinderGeometry(0.009, 0.009, 0.07, 12),
        new THREE.MeshBasicMaterial({ color: GRIP_IDLE_COLOR, transparent: true, opacity: 0.42, depthWrite: false })
      );
      grip.rotation.x = Math.PI / 2; // цилиндр вдоль -Z (направление ray)
      grip.position.set(0, 0, -0.035);
      root.add(grip);
      scene.add(root);
      controllerGrips[i] = grip;
    }

    // Рост оператора и «сидит или стоит» узнаём из первых секунд сессии:
    // пульты подгоняются под высоту глаз точно, а не в пределах мёртвой зоны.
    recalibrateEyeAnchor(eyeAnchor);
    // Прогрев перед первым кадром сессии: всё, что ещё не на GPU, заливаем
    // сейчас, а не посреди прохода левого глаза при первом взгляде (#5539).
    // Первый кадр XR придёт позже: этот код идёт сразу за началом сеанса.
    warmSceneTextures(renderer, scene);

    // Вышли из VR — десктопный цикл поднимаем обратно, иначе на странице
    // остаётся мёртвая картинка.
    session.addEventListener("end", () => {
      takeRenderLoopFromXr(renderer, desktopLoop);
      recalibrateEyeAnchor(eyeAnchor);
    });
  }

  function uploadStats(): BridgeUploadStats {
    return {
      ...uploads.stats(),
      lateUploads: lateUploads.lateCount(),
      totalUploads: lateUploads.totalCount()
    };
  }

  function uploadSources(): UploadSourceCount[] {
    return uploads.takeSources();
  }

  function frameTiming(): FrameTiming {
    const timing = { ...uploads.takeFlushTiming(), prepMaxMs };
    prepMaxMs = 0;
    return timing;
  }

  function xrSnapshot(): XrSnapshot {
    return readXrSnapshot(renderer.xr.isPresenting ? renderer.xr.getSession() : null, renderer.xr.getBaseLayer());
  }

  function shaderPrograms(): number {
    return countShaderPrograms(renderer.info);
  }

  function dispose(): void {
    window.removeEventListener("resize", resize);
    stopDesktopLoop();
    renderer.setAnimationLoop(null);
    // Планировщик снимаем, только если действует наш (в тестах сцен может
    // быть несколько).
    if (activeTextureUploads() === uploads) activateTextureUploads(null);
    layoutSaver?.cancel();
    mainScreen.dispose();
    wallPlan.dispose();
    ceilingScreen.dispose();
    for (const vp of videoPanels.values()) vp.dispose();
    lidar.dispose();
    floorOverlay.dispose();
    navLayer.dispose();
    ttsPicker.dispose();
    pointerBeam.dispose();
    hoverFrame.dispose();
    environment?.dispose();
    armTexture.dispose();
    for (const button of stopControls) {
      button.geometry.dispose();
      button.material.map?.dispose();
      button.material.dispose();
    }
    shell.dispose();
    backdrop?.dispose();
    statusHud.dispose();
    consoleFolds.dispose();
    voicePipeline.dispose();
    streamsPanel.dispose();
    dockTile.dispose();
    voiceIndicator.dispose();
    tars1Panel.dispose();
    roomDock?.dispose();
    wing.dispose();
    mindPanel.dispose();
    taskDraftPanel.dispose();
    observePanel.dispose();
    codePanel.dispose();
    facesPanel.dispose();
    detectionOverlay.dispose();
    depthOverlay.dispose();
    robotEyes.dispose();
    frontPersonCard.dispose();
    tars2Panel.dispose();
    renderer.dispose();
  }

  // Всё, что скрыто до действия оператора — рамка наведения, план этажа, путь, след и цель на полу, метки точек,
  // меню, — three.js не компилирует: программа шейдера собралась бы в кадре первого показа, посреди сеанса
  // (первое наведение луча на кнопку, робот тронулся). Собираем программы всей сцены сейчас, в фоне: обход идёт
  // и по скрытым объектам. Вариант шейдера у материала к этому моменту обязан быть конечным — то, что зависит
  // от геометрии и карт (цвет с альфой у следа), выставлено при создании (issue #5579, #5805).
  void precompileHidden(renderer, scene, camera, scene);

  return {
    scene,
    renderer,
    camera,
    lidar,
    floor: floorOverlay,
    panels: panelMgr,
    videoPanels,
    mainScreen,
    wallPlan,
    ceilingScreen,
    environment,
    loadEnvironment,
    initLayout,
    resetPanelLayout,
    updatePointer,
    pointer,
    nav: navLayer,
    voicePipeline,
    streamsPanel,
    renderStreams,
    toggleConsole,
    isConsoleVisible: (key: ConsoleKey) => consoleFolds.isVisible(key),
    setVideoPlaceholder,
    tars1Panel,
    wing,
    mind: mindPanel,
    taskDraft: taskDraftPanel,
    observe: observePanel,
    code: codePanel,
    faces: facesPanel,
    detections: detectionOverlay,
    depthOverlay,
    robotEyes,
    frontPerson: frontPersonCard,
    tars2Panel,
    renderTtsPicker,
    openTtsPicker,
    openTtsPickerNearPipeline,
    closeTtsPicker,
    isTtsPickerOpen: () => ttsPicker.isVisible(),
    attachXrSession,
    setControllerActive,
    setArmState,
    setStopAction,
    setDock: (view: DockView) => dockTile.setView(view),
    statusHud,
    videoTopics,
    ingestPanelFrame,
    ingestMapFrame,
    setRobotStatus,
    setVoiceState,
    uploadStats,
    uploadSources,
    frameTiming,
    xrSnapshot,
    shaderPrograms,
    start,
    resize,
    dispose
  };
}
