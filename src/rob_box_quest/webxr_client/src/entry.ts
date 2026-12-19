// HTML-entry: bootstrap после загрузки DOM.

import "./desk/desk.css";
import { bootstrap } from "./main";
import { isSimRequested, isSimServiceMissingRequested, isSimStaleRequested, simLatencyMs } from "./dev/sim_flag";

function findEl<T extends HTMLElement>(id: string): T {
  const el = document.getElementById(id);
  if (!el) throw new Error(`element #${id} not found`);
  return el as T;
}

window.addEventListener("DOMContentLoaded", async () => {
  const canvas = findEl<HTMLCanvasElement>("scene");
  const pinOverlay = findEl<HTMLDivElement>("pin-overlay");
  const pinForm = findEl<HTMLFormElement>("pin-form");
  const pinInput = findEl<HTMLInputElement>("pin-input");
  const pinError = findEl<HTMLParagraphElement>("pin-error");
  const statusEl = findEl<HTMLDivElement>("status");
  // body используется для монтирования overlay'ов (loading/error/help),
  // чтобы они перекрывали и canvas, и HUD. help-toggle опционален
  // — если кнопку убрали из DOM, мост всё равно работает (H по-прежнему
  // тогглит overlay).
  const body = document.body;
  const helpToggle = document.getElementById("help-toggle");

  const desk = new URLSearchParams(location.search).get("desk") === "1"
    ? (await import("./desk")).createDesk : undefined;
  if (desk) {
    body.classList.add("desk");
    document.documentElement.lang = "ru";
    document.title = "Rob Box · Пульт";
    pinForm.querySelector("h1")!.textContent = "Пульт Rob Box";
    const door = findEl<HTMLAnchorElement>("surface-door");
    door.href = "?";
    door.textContent = "Перейти на мостик VR";
    const sim = findEl<HTMLAnchorElement>("sim-door");
    sim.href = "?desk=1&sim=1";
    sim.textContent = "Попробовать на двух виртуальных роботах";
  }
  const common = { desk, canvas, pinOverlay, pinForm, pinInput, pinError, statusEl, body, helpToggle };

  // `?sim=1` — симулятор мостика без шлема и робота (#3149). Код мока
  // грузится отдельным чанком только по флагу; без флага путь прежний.
  if (isSimRequested(location.search)) {
    void import("./dev/sim_entry").then(({ startSim }) =>
      startSim(common, {
        latencyMs: simLatencyMs(location.search),
        stale: isSimStaleRequested(location.search),
        serviceMissing: isSimServiceMissingRequested(location.search)
      })
    );
    return;
  }

  const handle = bootstrap({ ...common, pin: "" });
  // Отладка со шлема через удалённые DevTools: `__robBoxBridge.uploadStats()`
  // — сколько текстур залито и сколько из них посреди кадра (issue #5539);
  // `__robBoxBridge.shaderPrograms()` — сколько программ шейдеров собрано (issue #5805: посреди сеанса не растёт);
  // `__robBoxBridge.scene` — сцена мостика: где стоит объект и виден ли он (как в симуляторе, `__robBoxSim.scene`).
  (
    window as unknown as { __robBoxBridge?: { uploadStats(): unknown; shaderPrograms(): number; scene: unknown } }
  ).__robBoxBridge = {
    uploadStats: () => handle.uploadStats(),
    shaderPrograms: () => handle.shaderPrograms(),
    scene: handle.scene
  };
});
