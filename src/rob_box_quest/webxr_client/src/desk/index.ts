import { PerspectiveCamera, Scene } from "three";
import type { CaptainBridgeOptions } from "../scene/captain_bridge";
import type { RobotStatus, StatusHud } from "../scene/status_hud";
import { readXrSnapshot } from "../diag/xr_snapshot";
import { modeTitle } from "../state/bridge_words";
import type { DockView } from "../state/dock";
import { bindHold, mayDrive, type DeskInput } from "./controls";
import { get, icon, put, sections, type Section } from "./ui";
import { createVideo, screenMarkup, miniMap } from "./video";
import { createPanels, panelsMarkup } from "./panels";
import { createVoice, talkMarkup, voiceMarkup } from "./voice";

const tabs = Object.keys(sections) as Section[];
const directions = [
  ["Вперёд", 1, 0], ["Влево", 0, 1], ["Назад", -1, 0], ["Вправо", 0, -1]
] as const;
const markup = `
  <div id="d-warnings" role="alert"><span id="d-alert"></span><span id="d-hil"></span><span id="d-stale"></span><span id="d-degraded"></span></div>
  <div class="d-work">
    <article class="d-main">
      ${screenMarkup}
      <div class="d-drive">
        <div class="d-command">
          <h3>${icon("wheel")}Управление</h3>
          <button id="d-floor" disabled>Жду руль</button>
          <small id="d-arm"></small>
        </div>
        <div class="d-pad">${directions.map(([name], i) =>
          '<button disabled id="d-dir-' + i + '" aria-label="' + name + '" title="' + name + '">' + icon("arrow") + '</button>'
        ).join("")}</div>
        <div class="d-speeds">
          <div>${icon("speed")}<span id="d-linear">—</span> м/с</div>
          <div>${icon("turn")}<span id="d-angular">—</span> рад/с</div>
        </div>
        <div class="d-command d-dock">
          <h3>${icon("dock")}Станция</h3>
          <button id="d-dock" disabled>На станцию</button>
          <button id="d-undock" disabled>Со станции</button>
          <button id="d-dock-cancel" hidden>Отмена</button>
          <small id="d-dock-state"></small>
        </div>
        ${miniMap}
      </div>
    </article>
    <aside class="d-aside">
      <nav aria-label="Инструменты">${tabs.map(id =>
        '<button id="d-tab-' + id + '">' + icon(id) + sections[id] + '</button>').join("")}</nav>
      <div class="d-panes">
        <div class="d-content" id="d-content">${panelsMarkup}${voiceMarkup}</div>
        ${talkMarkup}
      </div>
    </aside>
  </div>`;

const themeKey = "robbox.desk.theme";

function mountTheme(anchor: HTMLElement) {
  const toggle = document.createElement("button");
  toggle.id = "d-theme";
  toggle.type = "button";
  toggle.className = "d-theme";
  anchor.after(toggle);
  const login = toggle.cloneNode() as HTMLButtonElement;
  login.id = "d-login-theme";
  document.getElementById("pin-overlay")?.append(login);

  function apply(light: boolean) {
    document.body.dataset.deskTheme = light ? "light" : "dark";
    for (const key of [toggle, login]) {
      key.innerHTML = icon(light ? "moon" : "sun");
      key.title = light ? "Включить тёмную тему" : "Включить светлую тему";
      key.setAttribute("aria-label", key.title);
    }
  }
  let light = false;
  try { light = localStorage.getItem(themeKey) === "light"; } catch { /* Storage may be disabled. */ }
  apply(light);
  toggle.onclick = login.onclick = () => {
    apply(document.body.dataset.deskTheme !== "light");
    try { localStorage.setItem(themeKey, document.body.dataset.deskTheme!); } catch { /* Session only. */ }
  };
  return () => {
    toggle.remove();
    login.remove();
    delete document.body.dataset.deskTheme;
  };
}

function mount(opts: CaptainBridgeOptions) {
  const hud = get("hud");
  const help = document.querySelector(".help-overlay__title");
  if (help) help.textContent = "Пульт · горячие клавиши";
  const sim = opts.rooms?.room() != null;
  const brand = document.createElement("div");
  brand.className = "d-brand";
  brand.innerHTML = icon("logo") + "<b>ROB BOX</b>";
  const room = document.createElement("div");
  room.id = "d-room";
  room.innerHTML = sim ? `<span>SIM</span>
    <select aria-label="Выбор робота" id="d-select">
      <option value="0">01 · Мастерская</option><option value="1">02 · Склад</option>
    </select>${icon("chevron")}` : "<strong>Робот</strong>";
  if (sim) {
    const select = room.querySelector("select")!;
    select.onchange = () => {
      opts.rooms?.switchRoom(select.value === "1" ? 1 : 0);
      select.value = String(opts.rooms?.room());
      select.blur();
    };
  }
  const telemetry = document.createElement("div");
  telemetry.className = "d-telemetry";
  telemetry.innerHTML = `<span>${icon("wifi")}<span id="d-rtt">—</span></span>
    <span>${icon("battery")}<span id="d-battery">—</span></span><span id="d-mode"></span>`;
  hud.prepend(brand, room);
  get("status").after(telemetry);
  const removeTheme = mountTheme(telemetry);
  const root = document.createElement("main");
  root.id = "desk";
  root.innerHTML = markup;
  hud.after(root);
  return () => {
    removeTheme();
    for (const el of [root, brand, room, telemetry]) el.remove();
  };
}

export function createDesk(opts: CaptainBridgeOptions, input: DeskInput) {
  const remove = mount(opts);
  const panels = createPanels();
  const video = createVideo(opts, input);
  const voice = createVoice(opts, input, () => show("voice"));
  let active: Section = "tars";
  /** Раздел, открытый событием (итог «понаблюдай», живой код), а не оператором; как `auto` у крыла (wing_tabs.ts). */
  let auto: Section | null = null;
  function show(id: Section) {
    auto = null;
    if (id !== "faces") panels.faces.close();
    if (id !== "voice" && voice.isTtsPickerOpen()) opts.onTtsPickerAction?.({ kind: "close" });
    active = id;
    for (const tab of tabs) {
      get("d-" + tab).hidden = tab !== id;
      get("d-tab-" + tab).setAttribute("aria-pressed", String(tab === id));
    }
    get("d-content").scrollTop = 0;
    if (id === "faces") panels.faces.open();
  }
  // A mouse click on a tab must not trap Space on that button. Keyboard
  // navigation still leaves focus on it for Enter/Space activation.
  get("desk").addEventListener("click", event => {
    if (event.detail && event.target instanceof Element) event.target.closest("button")?.blur();
  });
  for (const tab of tabs) get("d-tab-" + tab).onclick = () => show(tab);
  show(active);
  const wing = {
    open(id: Section) {
      document.body.classList.remove("d-wide");
      show(id);
    },
    openAuto(id: Section) {
      wing.open(id);
      auto = id;
    },
    /** Как у крыла шлема: раздел, открытый событием, уступает «Голове»; выбранный оператором — нет. */
    release(id: Section | null = auto) {
      if (id !== null && auto === id && active === id) show("mind");
    },
    /** Как у крыла шлема; «ТАРС» — раздел, с которого пульт начинает, его оператор тоже не выбирал. */
    vacant: () => active === "tars" || active === "mind" || active === auto,
    page: () => active,
    toggle() { show(active === "mind" ? "metrics" : "mind"); }
  };
  const floor = get<HTMLButtonElement>("d-floor");
  floor.onclick = () => { input.floor(); floor.blur(); };
  // Плитка «СТАНЦИЯ» (#6302): руль под команду и саму команду решает main.ts (onDockCommand).
  const dockKeys = {
    dock: get<HTMLButtonElement>("d-dock"),
    undock: get<HTMLButtonElement>("d-undock"),
    cancel: get<HTMLButtonElement>("d-dock-cancel")
  };
  for (const [command, key] of Object.entries(dockKeys) as Array<[keyof typeof dockKeys, HTMLButtonElement]>) {
    key.onclick = () => { opts.onDockCommand?.(command); key.blur(); };
  }
  function setDock(view: DockView) {
    dockKeys.dock.hidden = dockKeys.undock.hidden = view.live;
    dockKeys.cancel.hidden = !view.live;
    dockKeys.dock.disabled = dockKeys.undock.disabled = !view.canSend;
    put("d-dock-state", view.line);
    get("d-dock-state").classList.toggle("danger", view.level === "bad");
  }
  const keys = directions.map((_, i) => get<HTMLButtonElement>("d-dir-" + i));
  const bindings = directions.map(([, x, z], i) =>
    bindHold(keys[i], () => input.drive(x, z), input.release));
  let room = opts.rooms?.room();

  function setArmState(arm: string, note = "") {
    const state = input.state();
    const ours = state.floor === "my";
    const ready = mayDrive(state);
    floor.disabled = !state.connected || (!ours && (state.floor !== "free" || state.stop));
    floor.classList.toggle("primary", state.floor === "free" && !floor.disabled);
    floor.classList.toggle("active", ours);
    put("d-floor", ours ? "Отдать руль" : state.floor === "other" ? "Руль занят" :
      state.floor === "free" ? "Взять руль" : "Жду данные");
    put("d-arm", !state.connected ? "Нет связи" : note || (arm === "armed" ? "Ручной режим" :
      ready ? "Держите стрелку" : state.floor === "other" ? "Другой оператор" : "Наблюдение"));
    get("d-arm").classList.toggle("danger", state.stop);
    for (const key of keys) key.disabled = !ready;
  }

  const statusHud: Pick<StatusHud, "setAlert" | "setRtt" | "setSupervisor" | "setPageStale" | "setHil"> = {
    setAlert(alert) {
      put("d-alert", alert?.text || "");
      get("d-alert").classList.toggle("danger", alert?.level === "error");
    },
    setRtt(value) { put("d-rtt", value === null ? "—" : Math.round(value) + " мс"); },
    setSupervisor(state, _client, options) {
      put("d-degraded", options?.degraded ? "Связь с диспетчером нестабильна" : "");
      put("d-mode", state ? modeTitle(state.mode) : "");
    },
    setPageStale(stale) { put("d-stale", stale ? "Доступно обновление страницы" : ""); },
    // ADR-0178 §4: робот на стенде HIL — пояснение строкой в шапке, пока стенд включён.
    setHil(text) { put("d-hil", text ?? ""); }
  };
  function setRobotStatus(status: RobotStatus | null) {
    put("d-battery", status && status.battery_pct >= 0 ? Math.round(status.battery_pct) + "%" :
      status?.battery_v != null ? status.battery_v.toFixed(1) + " В" : "—");
    get("d-battery").title = status?.battery_v != null ? status.battery_v.toFixed(2) + " В" : "";
    get("d-rtt").title = status?.wifi_rssi ? status.wifi_rssi + " дБм" : "Время отклика";
    put("d-linear", status?.vel_linear.toFixed(2) ?? "—");
    put("d-angular", status?.vel_angular.toFixed(2) ?? "—");
  }

  function start() {
    const timer = window.setInterval(() => {
      if (document.hidden) return;
      const next = opts.rooms?.room();
      if (room !== next) {
        room = next;
        get<HTMLSelectElement>("d-select").value = String(room);
        show("tars");
      }
      panels.tick(active);
      voice.sync();
      video.draw();
    }, 100);
    return () => clearInterval(timer);
  }
  return {
    ...panels, ...voice, ...video, wing, setRobotStatus, setArmState, setDock, statusHud, start,
    resetRoom() {
      panels.reset();
      voice.closeTtsPicker();
      voice.voicePipeline.setCurrentVoice(null);
      show("tars");
    },
    toggleConsole(_id: string) { show(active === "streams" ? "tars" : "streams"); return active === "streams"; },
    resetPanelLayout() { document.body.classList.remove("d-wide"); video.wallPlan.setOpen(false); show("tars"); },
    dispose() {
      bindings.forEach(release => release());
      voice.dispose();
      panels.faces.dispose();
      video.dispose();
      remove();
    },
    // The shared lifecycle exposes a scene for diagnostics. DOM mode never
    // creates a WebGL renderer, an XR session, or a texture upload queue.
    scene: new Scene(), camera: new PerspectiveCamera(),
    initLayout() {}, setControllerActive(_on: boolean) {}, setStopAction(_action: unknown) {},
    loadEnvironment: async () => null,
    updatePointer(_ray: unknown) {},
    async attachXrSession(_session: XRSession) { throw Error("Для VR откройте мостик"); },
    shaderPrograms: () => 0, uploadSources: () => [],
    uploadStats: () => ({ uploaded: 0, bytes: 0, framesWithUploads: 0, worstFrameBytes: 0, pending: 0, lateUploads: 0, totalUploads: 0 }),
    frameTiming: () => ({ maxMs: 0, totalMs: 0, slow: 0, prepMaxMs: 0 }),
    xrSnapshot: () => readXrSnapshot(null, null)
  };
}
