import { drawMapItems, itemRadius, ITEM_COLOR } from "./items";
import { createLocalLayer } from "./local";
import { createNavLayer, POSE_MAX_AGE_MS, type NavPlan } from "../nav/nav_layer";
import type { CaptainBridgeOptions } from "../scene/captain_bridge";
import { parseMapFrame, type MapFrame } from "../scene/map_payload";
import { parseLidar2d, scanToFloorPoints, type LidarPoint } from "../scene/lidar_payload";
import { projectGrid, type DeskInput } from "./controls";
import { get, put, button } from "./ui";

export const mapMarkup = `
  <canvas id="d-map" aria-label="План этажа"></canvas>
  <div id="d-plan-tools" hidden>
    <div class="d-row" id="d-places"></div>
    <div class="d-row">
      <button id="d-minus" aria-label="Уменьшить план">−</button>
      <button id="d-plus" aria-label="Увеличить план">+</button>
      <button id="d-laser" class="active">Лидар</button>
      <button id="d-items" class="active" title="Мебель и стены, которые робот запомнил на этой карте">Мебель</button>
      <button id="d-local" title="Ближний путь и стоимость проезда">Препятствия</button>
      <button id="d-tags">Метки</button>
      <span id="d-goal">Выберите точку</span>
      <button id="d-yaw" title="Повернуть курс на 45 градусов">Курс</button>
      <button id="d-go" class="primary">Ехать</button>
    </div>
  </div>`;

type Target = { x: number; y: number; yaw: number };

export function createMap(opts: CaptainBridgeOptions, input: DeskInput, open: () => void) {
  const canvas = get<HTMLCanvasElement>("d-map");
  const ctx = canvas.getContext("2d")!;
  let grid: MapFrame | null = null;
  let plan: NavPlan | null = null;
  let selected: Target | null = null;
  let image: ImageBitmap | null = null;
  let serial = 0;
  let laser: LidarPoint[] = [];
  let scanTime = 0;
  let showLaser = true, showItems = true, showTags = false, showLocal = false;
  let poseAt = -Infinity;
  const local = createLocalLayer();
  const trail: Target[] = [];
  let full = false;
  let zoom = 1;
  let places = "";
  const go = get<HTMLButtonElement>("d-go");
  const yaw = get<HTMLButtonElement>("d-yaw");
  const cancel = get<HTMLButtonElement>("d-cancel");
  const layer = () => createNavLayer({
    send: cmd => opts.onNavCommand?.(cmd) ?? false,
    notify: opts.onNavNotify,
    onPlan(next) {
      plan = next;
      const key = JSON.stringify(next.waypoints);
      if (key !== places) {
        places = key;
        get("d-places").replaceChildren(...next.waypoints.map(w => button(w.name, () => { selected = { ...w }; })));
      }
    }
  });
  let active = layer();
  function clear() {
    grid = null;
    trail.length = 0;
    local.clear();
    plan = selected = null;
    serial++;
    image?.close();
    image = null;
    laser = [];
    places = "";
    get("d-places").replaceChildren();
    ctx.clearRect(0, 0, canvas.width, canvas.height);
  }
  function ingestMapFrame(bytes: Uint8Array) {
    const next = parseMapFrame(bytes);
    if (!next?.width || !next.height) return false;
    if (grid && (grid.width !== next.width || grid.height !== next.height || grid.resolution !== next.resolution ||
        grid.originX !== next.originX || grid.originY !== next.originY)) clear();
    grid = next;
    active.setPose(next.robot);
    if (next.robot) {
      poseAt = performance.now();
      opts.onRobotYaw?.(next.robot.yaw);
      const prev = trail[trail.length - 1];
      if (!prev || Math.hypot(next.robot.x - prev.x, next.robot.y - prev.y) > 0.06) trail.push(next.robot);
      if (trail.length > 150) trail.shift();
    }
    if (next.png) {
      const ticket = ++serial;
      void createImageBitmap(new Blob([next.png as BlobPart], { type: "image/png" })).then(bitmap => {
        if (ticket !== serial) return bitmap.close();
        image?.close();
        image = bitmap;
      }, () => opts.onNavNotify?.("Не удалось прочитать карту", "warn"));
    }
    return true;
  }
  const lidar = {
    ingestPayload(payload: Uint8Array) {
      try {
        laser = scanToFloorPoints(parseLidar2d(payload));
        scanTime = performance.now();
        return true;
      } catch { return false; }
    }
  };
  canvas.onclick = event => {
    if (!full) return open();
    if (!grid || !image) return;
    const rect = canvas.getBoundingClientRect();
    const pt = projectGrid(grid, rect.width, rect.height, zoom).world(event.clientX - rect.left, event.clientY - rect.top);
    selected = pt && { ...pt, yaw: grid.robot?.yaw ?? 0 };
  };
  get("d-plus").onclick = () => { zoom = Math.min(5, zoom * 1.25); };
  get("d-minus").onclick = () => { zoom = Math.max(1, zoom / 1.25); };
  get("d-laser").onclick = () => get("d-laser").classList.toggle("active", showLaser = !showLaser);
  get("d-items").onclick = () => get("d-items").classList.toggle("active", showItems = !showItems);
  get("d-tags").onclick = () => get("d-tags").classList.toggle("active", showTags = !showTags);
  get("d-local").onclick = () => get("d-local").classList.toggle("active", showLocal = !showLocal);
  yaw.onclick = () => { if (selected) selected.yaw += Math.PI / 4; };
  function allowed() {
    const state = input.state();
    return state.connected && state.floor === "my" && !state.stop && !state.blocked &&
      !!grid?.robot && !!image && performance.now() - poseAt <= POSE_MAX_AGE_MS;
  }
  go.onclick = () => {
    if (!selected || !allowed()) return;
    input.release();
    active.sendGoalMap(selected);
    selected = null;
  };
  cancel.onclick = () => { selected = null; active.cancel(); };

  function draw() {
    active.updatePointer(null, false);
    const status = plan?.nav;
    put("d-route", status?.text ?? "");
    cancel.hidden = !status?.live && !full;
    if (input.state().stop || !input.state().connected) selected = null;
    if (full) {
      go.disabled = !selected || !allowed();
      yaw.disabled = !selected;
      put("d-yaw", selected ? Math.round((selected.yaw * 180 / Math.PI % 360 + 360) % 360) + "° ↺" : "Курс");
      put("d-goal", selected ? selected.x.toFixed(1) + ", " + selected.y.toFixed(1) + " м" :
        !grid || !image ? "Жду карту" : !grid.robot || performance.now() - poseAt > POSE_MAX_AGE_MS ? "Нет свежей позы" :
        input.state().floor !== "my" ? "Нужен руль" : "Выберите точку");
    }
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    const ratio = Math.min(2, window.devicePixelRatio || 1);
    if (canvas.width !== Math.round(w * ratio)) canvas.width = Math.round(w * ratio);
    if (canvas.height !== Math.round(h * ratio)) canvas.height = Math.round(h * ratio);
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, w, h);
    ctx.font = "600 12px Segoe UI, sans-serif";
    ctx.fillStyle = "#b1b8cf";
    if (!grid || !image) {
      ctx.fillText("Жду карту", w / 2 - 33, h / 2);
      return;
    }
    const view = projectGrid(grid, w, h, full ? zoom : 1);
    const { left, top, scale, xy } = view;
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(image, left, top, grid.width * scale, grid.height * scale);
    const furniture = showItems ? plan?.mapItems : null;
    if (furniture) drawMapItems(ctx, furniture, view);
    const robot = grid.robot;
    ctx.strokeStyle = "#73ddfd";
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    for (const p of trail) ctx.lineTo(...xy(p.x, p.y));
    ctx.stroke();
    if (full && robot && showLocal) local.draw(ctx, robot, view);
    if (robot && showLaser && performance.now() - scanTime < 1600) {
      const c = Math.cos(robot.yaw), s = Math.sin(robot.yaw);
      ctx.fillStyle = "#00b7af";
      for (const p of laser) {
        ctx.fillRect(...xy(robot.x - p.z * c + p.x * s, robot.y - p.z * s - p.x * c), 2, 2);
      }
    }
    ctx.lineWidth = full ? 3 : 1.6;
    ctx.strokeStyle = "#6646eb";
    ctx.beginPath();
    for (const p of plan?.path ?? []) ctx.lineTo(...xy(p.x, p.y));
    ctx.stroke();
    if (full) {
      const taken: { x: number; y: number; width: number }[] = [];
      for (const marker of [robot, selected, plan?.goal]) {
        if (!marker) continue;
        const [u, v] = xy(marker.x, marker.y);
        taken.push({ x: u - 16, y: v, width: 32 });
      }
      // Reserve all dots before placing any labels, including places
      // whose names have to be skipped on a narrow display.
      const pins = (showTags ? plan?.ceilingTags?.tags : plan?.waypoints) ?? [];
      for (const pin of [...pins, ...furniture?.items ?? []]) {
        const [u, v] = xy(pin.x, pin.y);
        taken.push({ x: u - 3, y: v, width: 6 });
      }
      // reach: how far the mark itself extends from its centre, so that the name stays outside.
      function label(u: number, v: number, name: string, color: string, reach = 3) {
        const width = ctx.measureText(name).width + 10;
        ctx.fillStyle = color;
        ctx.fillRect(u - 3, v - 3, 6, 6);
        const side = reach + 4, above = reach + 21, centred = u - width / 2;
        for (const [x, y] of [[u + side, v], [u - width - side, v], [centred, v - above], [centred, v + above]]) {
          if (x < 0 || y < 10 || x + width > w || y > h - 10) continue;
          if (taken.some(t => Math.abs(t.y - y) < 23 && x < t.x + t.width + 3 && x + width + 3 > t.x)) continue;
          taken.push({ x, y, width });
          ctx.fillStyle = "#1c2034ec";
          ctx.fillRect(x, y - 10, width, 20);
          ctx.fillStyle = color;
          ctx.fillText(name, x + 5, y + 4);
          break;
        }
      }
      if (showTags) {
        for (const tag of plan?.ceilingTags?.tags ?? []) {
          label(...xy(tag.x, tag.y), "#" + tag.id, plan?.ceilingTags?.seen.includes(tag.id) ? "#65e0b0" : "#b9c3d6");
        }
      } else {
        for (const p of plan?.waypoints ?? []) label(...xy(p.x, p.y), p.name, "#dccfff");
      }
      // Подписи мебели — после точек: место точки важнее, на неё робота посылают.
      for (const item of furniture?.items ?? []) {
        label(...xy(item.x, item.y), item.name, ITEM_COLOR, itemRadius(item, view));
      }
    }
    function marker(p: Target, color: string) {
      ctx.save();
      ctx.translate(...xy(p.x, p.y));
      ctx.rotate(-p.yaw);
      if (!full) ctx.scale(0.65, 0.65);
      ctx.fillStyle = color;
      ctx.strokeStyle = "white";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(14, 0);
      ctx.lineTo(-9, 10);
      ctx.lineTo(-5, 0);
      ctx.lineTo(-9, -10);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }
    if (plan?.goal) marker(plan.goal, "#dc6020");
    if (robot) marker(robot, "#6241e9");
    if (selected) marker(selected, "#ff9030");
  }
  return {
    ingestMapFrame, lidar, draw,
    setOpen(value: boolean) {
      full = value;
      if (!full) { selected = null; zoom = 1; }
      get("d-plan-tools").hidden = !full;
    },
    nav: {
      toggleAim() { selected = null; open(); },
      cancel: () => cancel.click(),
      // Состояние цели — автопилоту (#5761): цель ушла в Nav2, руль отдаётся; взять руль — отменить цель.
      state: () => active.state(),
      handleEvent: (ev: unknown) => active.handleEvent(ev),
      ingestPathPayload: (data: Uint8Array) => active.ingestPathPayload(data),
      ingestLocalPath: local.ingestLocalPath,
      ingestLocalCostmap: local.ingestLocalCostmap,
      onDisconnected() {
        active.onDisconnected();
        active.dispose();
        clear();
        active = layer();
      }
    },
    dispose() { clear(); active.dispose(); }
  };
}
