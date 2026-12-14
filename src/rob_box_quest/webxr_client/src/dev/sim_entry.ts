// Вход в симулятор мостика (#3149): `index.html?sim=1` (или `npm run dev:sim`).
//
// Поднимает мок-робота в этой же вкладке, отдаёт bootstrap'у его WebSocket-
// конструктор (штатный шов Connection) и сам «вводит» PIN — оверлей
// исчезает, как только мок ответит WELCOME. Дальше мостик работает ровно
// тем же кодом, что с живым роботом.

import { bootstrap } from "../main";
import { createMockWebSocketCtor, MockRobot } from "./mock_robot";
import { createCanvasCameraRenderer } from "./sim_camera";

/** PIN, который симулятор вводит сам. Мок принимает любой. */
export const SIM_PIN = "000000";

/** Имя сборки страницы в симуляторе (#5721): у настоящей его ставит vite, в режиме разработки там `dev`. */
export const SIM_PAGE_BUILD = "sim-page";
/** Имя сборки, которую называет мок-«консоль» при `?sim_stale=1` — как после замены консоли. */
export const SIM_NEWER_BUILD = "sim-newer";

type BootstrapOptions = Parameters<typeof bootstrap>[0];

export interface SimHandle {
  robot: MockRobot;
  dispose(): void;
}

/** Бейдж «SIM» в DOM-оверлее: оператор не должен спутать мок с роботом. */
export function mountSimBadge(parent: HTMLElement): HTMLElement {
  const badge = document.createElement("div");
  badge.className = "sim-badge";
  badge.setAttribute("data-sim-badge", "");
  badge.title = "Симулятор мостика: данные идут от мок-робота в браузере, не от настоящего робота";
  badge.textContent = "SIM · мок-робот";
  parent.appendChild(badge);
  return badge;
}

/** `window.__robBoxSim` — отладочный хук симулятора (только ?sim=1). */
export interface SimDebugApi {
  robot: MockRobot;
  /** Повернуть голову оператора: yaw влево от «на экран-стену», pitch вверх, градусы. */
  lookAt(yawDeg: number, pitchDeg?: number): void;
  /** Переставить оператора по мостику (x/z сцены, м). */
  teleport(x: number, z: number): void;
  /** Сцена мостика (осмотр объектов из консоли). */
  scene: ReturnType<typeof bootstrap>["scene"];
  /** Счётчики заливок текстур (issue #5539). */
  uploadStats(): ReturnType<ReturnType<typeof bootstrap>["uploadStats"]>;
}

export function createSimDebugApi(
  robot: MockRobot,
  handle: Pick<ReturnType<typeof bootstrap>, "setWalkPose" | "scene" | "uploadStats">
): SimDebugApi {
  const rad = (deg: number): number => (deg * Math.PI) / 180;
  return {
    robot,
    scene: handle.scene,
    uploadStats: () => handle.uploadStats(),
    lookAt(yawDeg: number, pitchDeg = 0): void {
      handle.setWalkPose({ yaw: rad(yawDeg), pitch: rad(pitchDeg) });
    },
    teleport(x: number, z: number): void {
      handle.setWalkPose({ x, z });
    }
  };
}

export function startSim(
  opts: Omit<BootstrapOptions, "WebSocketCtor" | "url" | "pin" | "pageBuild">,
  simOpts: { latencyMs?: number; stale?: boolean } = {}
): SimHandle {
  const cameraRenderer = createCanvasCameraRenderer();
  if (!cameraRenderer) {
    // Без canvas видеопанели останутся пустыми — говорим об этом в консоли.
    console.warn("[sim] canvas недоступен — камеры симулятора выключены");
  }
  const robot = new MockRobot({
    cameraRenderer,
    latencyMs: simOpts.latencyMs ?? 0,
    clientBuild: simOpts.stale ? SIM_NEWER_BUILD : SIM_PAGE_BUILD
  });
  robot.start();
  const handle = bootstrap({
    ...opts,
    url: "sim://mock-robot/quest",
    pin: "",
    pageBuild: SIM_PAGE_BUILD,
    WebSocketCtor: createMockWebSocketCtor(robot)
  });
  const badge = mountSimBadge(opts.statusEl.parentElement ?? opts.body);
  document.title = `SIM · ${document.title}`;
  // Для отладки из консоли: window.__robBoxSim.robot.state и т.п.
  // lookAt/teleport — осмотреть мостик без pointer lock (скриншоты, ревью).
  (window as unknown as { __robBoxSim?: SimDebugApi }).__robBoxSim = createSimDebugApi(robot, handle);
  // Сабмит через форму — тот же путь, что у человека (валидация PIN,
  // openConnection, попытка авто-входа в VR).
  opts.pinInput.value = SIM_PIN;
  opts.pinForm.requestSubmit();
  return {
    robot,
    dispose(): void {
      handle.dispose();
      robot.stop();
      badge.remove();
    }
  };
}
