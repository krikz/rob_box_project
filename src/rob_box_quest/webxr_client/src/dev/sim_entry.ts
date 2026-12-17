// Вход в симулятор мостика (#3149): `index.html?sim=1` (или `npm run dev:sim`).
//
// Поднимает мок-робота в этой же вкладке, отдаёт bootstrap'у его WebSocket-
// конструктор (штатный шов Connection) и сам «вводит» PIN — оверлей
// исчезает, как только мок ответит WELCOME. Дальше мостик работает ровно
// тем же кодом, что с живым роботом.

import { bootstrap } from "../main";
import { BUILD_META_NAME } from "../diag/page_build";
import type { MockRobot } from "./mock_robot";
import { createSimRooms } from "./sim_rooms";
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

/** Страница, которую «отдаёт» мок-консоль: с именем той сборки, которую она называет в WELCOME (#5735). */
export function simPageHtml(clientBuild: string | null): string {
  const meta = clientBuild === null ? "" : `<meta name="${BUILD_META_NAME}" content="${clientBuild}" />`;
  return `<!DOCTYPE html><html><head>${meta}</head><body></body></html>`;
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
  /** Сколько программ шейдеров собрано у рендерера (issue #5805). */
  shaderPrograms(): number;
  /** Сколько раз страница перезагрузилась бы на новую сборку (issue #5735); симулятор себя не перезагружает. */
  reloadCount(): number;
}

export function createSimDebugApi(
  robot: MockRobot,
  handle: Pick<ReturnType<typeof bootstrap>, "setWalkPose" | "scene" | "uploadStats" | "shaderPrograms">,
  reloadCount: () => number = () => 0
): SimDebugApi {
  const rad = (deg: number): number => (deg * Math.PI) / 180;
  return {
    robot,
    scene: handle.scene,
    uploadStats: () => handle.uploadStats(),
    shaderPrograms: () => handle.shaderPrograms(),
    reloadCount,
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
  simOpts: { latencyMs?: number; stale?: boolean; serviceMissing?: boolean } = {}
): SimHandle {
  const alignDepth = !!opts.desk;
  const cameraRenderer = createCanvasCameraRenderer({ alignDepth });
  if (!cameraRenderer) {
    // Без canvas видеопанели останутся пустыми — говорим об этом в консоли.
    console.warn("[sim] canvas недоступен — камеры симулятора выключены");
  }
  const rooms = createSimRooms({
    cameraRenderer, alignDepth,
    latencyMs: simOpts.latencyMs ?? 0,
    clientBuild: simOpts.stale ? SIM_NEWER_BUILD : SIM_PAGE_BUILD,
    supervisorService: simOpts.serviceMissing ? "missing" : "ok"
  });
  const badge = mountSimBadge(opts.statusEl.parentElement ?? opts.body);
  const showRoom = () => {
    badge.textContent = rooms.index === 0 ? "SIM 01 · Мастерская · 1 / 2" : "SIM 02 · Склад · 1 / 2";
  };
  showRoom();
  badge.title = "Тессеракт · 1 — мастерская, 2 — склад. Оба робота виртуальные.";
  // #5735: мок-«консоль» отдаёт ту сборку, которую называет; саму страницу симулятор не перезагружает — считает,
  // сколько раз она перезагрузилась бы, и пишет это на бейдже.
  let reloads = 0;
  const handle = bootstrap({
    ...opts,
    url: "sim://mock-robot/quest",
    pin: "",
    pageBuild: SIM_PAGE_BUILD,
    pageReload: {
      fetchPage: async () => simPageHtml(rooms.robot.clientBuild),
      reload: () => {
        reloads += 1;
        badge.textContent = `SIM · страница перезагрузилась бы на сборку ${rooms.robot.clientBuild ?? "?"}`;
      }
    },
    WebSocketCtor: rooms.WebSocketCtor,
    simRooms: {
      index: () => rooms.index,
      switchTo(next) {
        rooms.switchTo(next);
        showRoom();
      }
    }
  });
  document.title = `SIM · ${document.title}`;
  // Для отладки из консоли: window.__robBoxSim.robot.state и т.п.
  // lookAt/teleport — осмотреть мостик без pointer lock (скриншоты, ревью).
  const debug = createSimDebugApi(rooms.robot, handle, () => reloads);
  (window as unknown as { __robBoxSim?: SimDebugApi }).__robBoxSim = {
    ...debug, get robot() { return rooms.robot; }
  };
  // Сабмит через форму — тот же путь, что у человека (валидация PIN,
  // openConnection, попытка авто-входа в VR).
  opts.pinInput.value = SIM_PIN;
  opts.pinForm.requestSubmit();
  return {
    get robot() { return rooms.robot; },
    dispose(): void {
      handle.dispose();
      rooms.dispose();
      badge.remove();
    }
  };
}
