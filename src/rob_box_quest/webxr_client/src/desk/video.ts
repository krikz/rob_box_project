import { MAIN_SCREEN_TOPIC, CEILING_SCREEN_TOPIC, type CaptainBridgeOptions } from "../scene/captain_bridge";
import { detectionLabel, DETECTIONS_STALE_MS, type Detection } from "../state/detections";
import { jpegStampSeconds } from "../state/frame_stamp";
import type { FrontPersonView } from "../state/front_person";
import {
  DEPTH_FRAMES_KEPT, DEPTH_OPACITY_DEFAULT, DEPTH_PAIR_KEEP_GAP_S, DEPTH_PAIR_MAX_GAP_S,
  pickDepthFrame, snapOpacity, type StampedFrame
} from "../state/depth_pairing";
import { DEPTH_COLOR_STALE_MS, DEPTH_OVERLAY_TOPIC as depth } from "../scene/depth_overlay";
import { PROFILE_IDS, PROFILE_LABELS, type SubscriptionsView } from "../state/subscription_manager";
import { streamTitle } from "../state/bridge_words";
import { get, icon, button, put } from "./ui";
import { createMap, mapMarkup } from "./map";
import type { DeskInput } from "./controls";

const cameras = [MAIN_SCREEN_TOPIC, CEILING_SCREEN_TOPIC];
const channels = [
  { topic: MAIN_SCREEN_TOPIC, id: "d-cam-0", title: icon("camera") + "Камера" },
  { topic: CEILING_SCREEN_TOPIC, id: "d-cam-1", title: icon("ceiling") + "Потолок" },
  { topic: "map", id: "d-cam-3", title: icon("map") + "План" }
];
export const screenMarkup = `
  <div class="d-screen">
    <div class="d-cameras d-row">${channels.map(({ id, title }) => '<button id="' + id + '">' + title + '</button>').join("")}
      <button id="d-expand" title="Развернуть изображение" aria-label="Развернуть изображение">${icon("expand")}</button>
    </div>
    <div class="d-viewport" id="d-viewport">
      <canvas id="d-feed" aria-label="Изображение робота"></canvas>
      <span id="d-placeholder"></span>
      <div id="d-front" hidden aria-live="polite">
        <canvas id="d-front-photo" width="144" height="144" aria-hidden="true"></canvas>
        <div><small id="d-front-heading">Перед роботом</small><b id="d-front-name"></b><span id="d-front-epithet"></span>
          <span id="d-front-details"></span><span id="d-front-look"></span></div>
      </div>
    </div>
    <div id="d-plan-slot"></div>
    <div class="d-tools d-row">
      <span id="d-fps"></span>
      <button id="d-boxes">${icon("scan")}Рамки</button>
      <button id="d-overlay">${icon("layers")}Слой глубины</button>
      <div id="d-depth-settings" hidden>
        <input id="d-opacity" type="range" min="20" max="100" step="20" aria-label="Видимость глубины">
        <output for="d-opacity" id="d-depth-value"></output>
        <span id="d-depth-note"></span>
      </div>
      <span id="d-route"></span><button id="d-cancel" hidden>Отменить цель</button>
    </div>
  </div>`;
export const miniMap = `<div id="d-mini" title="Развернуть план">${mapMarkup}</div>`;

interface Feed {
  frame: ImageBitmap | null;
  stamp: number | null;
  message: string;
  generation: number;
  last: number;
}

export function createVideo(opts: CaptainBridgeOptions, input: DeskInput) {
  const view = get<HTMLCanvasElement>("d-feed");
  const ctx = view.getContext("2d")!;
  const feeds = new Map<string, Feed>();
  for (const id of [...cameras, depth]) {
    feeds.set(id, { frame: null, stamp: null, message: "", generation: 0, last: 0 });
  }
  let sequence = 0;
  let current = MAIN_SCREEN_TOPIC;
  let dirty = true;
  let boxes = false;
  let detections: readonly Detection[] = [];
  let until = 0;
  let toggle = (_on: boolean) => {};
  const paired: StampedFrame<ImageBitmap>[] = [];
  let overlay = false;
  let opacity = DEPTH_OPACITY_DEFAULT;
  let lastColorAt = -Infinity;
  let shown: StampedFrame<ImageBitmap> | null = null;
  let previousColor: StampedFrame<ImageBitmap> | null = null;
  let change = (_on: boolean, _opacity: number) => {};
  const range = get<HTMLInputElement>("d-opacity");
  const map = createMap(opts, input, () => choose("map"));
  const grid = get("d-map");
  const tools = get("d-plan-tools");
  let subscriptions: SubscriptionsView | null = null;
  const badge = get("d-fps");
  // Карточка «кто перед роботом» (#5767): кого показать — решает main.ts; на пульте — только на цветной камере.
  let front: FrontPersonView | null = null;
  function showFront(next: FrontPersonView | null) {
    front = next;
    get("d-front").hidden = !front || current !== MAIN_SCREEN_TOPIC;
    if (!front) return;
    put("d-front-heading", front.heading);
    get("d-front-heading").dataset.role = front.role;
    put("d-front-name", front.title);
    put("d-front-epithet", front.epithet ?? "");
    put("d-front-details", front.details);
    // Приметы из базы лиц (#6256): «каким его видели», до двух строк; целиком — во всплывающей подсказке.
    put("d-front-look", front.look ? `приметы: ${front.look}` : "");
    get("d-front-look").title = front.look ?? "";
    const photo = get<HTMLCanvasElement>("d-front-photo");
    const pctx = photo.getContext("2d");
    if (!pctx) return;
    pctx.clearRect(0, 0, photo.width, photo.height);
    if (front.photo) {
      const source = front.photo as { width?: number; height?: number };
      const w = Number(source.width) || photo.width, h = Number(source.height) || photo.height;
      const side = Math.min(w, h);
      pctx.drawImage(front.photo, (w - side) / 2, (h - side) / 2, side, side, 0, 0, photo.width, photo.height);
      return;
    }
    pctx.fillStyle = "#7f97a0";
    pctx.font = "18px sans-serif";
    pctx.textAlign = "center";
    pctx.fillText(front.photoPending ? "снимок…" : "нет снимка", photo.width / 2, photo.height / 2 + 6);
  }
  function sync() {
    const color = current === MAIN_SCREEN_TOPIC;
    get("d-front").hidden = !front || !color;
    get("d-boxes").hidden = get("d-overlay").hidden = !color;
    get("d-boxes").classList.toggle("active", boxes);
    get("d-overlay").classList.toggle("active", overlay);
    get("d-overlay").setAttribute("aria-pressed", String(overlay));
    get("d-depth-settings").hidden = range.hidden = !color || !overlay;
    put("d-depth-value", Math.round(opacity * 100) + "%");
    range.value = String(opacity * 100);
    const stream = subscriptions?.streams.find(s => s.topic === (current === "map" ? "map_2d" : current));
    put("d-fps", !stream?.enabled ? "Поток выключен" : stream.noSource ? "Нет источника" :
      stream.fps > 0 ? stream.fps.toFixed(1) + " кадр/с" : "Жду поток");
    badge.classList.toggle("on", !!stream?.fps);
    dirty = true;
  }
  function choose(id: string) {
    current = id;
    const full = current === "map";
    get("d-viewport").hidden = full;
    get("d-plan-slot").hidden = !full;
    if (full) get("d-plan-slot").append(grid, tools);
    else get("d-mini").append(grid, tools);
    get("d-mini").hidden = full;
    map.setOpen(full);
    channels.forEach(item => get(item.id).setAttribute("aria-pressed", String(item.topic === id)));
    sync();
  }
  channels.forEach(({ topic, id }) => { get(id).onclick = () => choose(topic); });
  get("d-expand").onclick = () => document.body.classList.toggle("d-wide");
  const wallPlan = {
    setOpen(open: boolean) { choose(open ? "map" : MAIN_SCREEN_TOPIC); },
    toggle() { choose(current === "map" ? MAIN_SCREEN_TOPIC : "map"); }
  };
  choose(current);

  get("d-boxes").onclick = () => { toggle(boxes = !boxes); sync(); };
  function setOverlay(on: boolean) {
    overlay = on;
    if (!on) clear(depth, feeds.get(depth)!);
    sync();
  }
  get("d-overlay").onclick = () => { setOverlay(!overlay); change(overlay, opacity); };
  range.oninput = () => { opacity = snapOpacity(+range.value / 100); change(overlay, opacity); sync(); };

  function releaseColor() {
    previousColor?.frame.close();
    previousColor = null;
  }

  function clear(topic: string, feed: Feed) {
    feed.generation++;
    if (topic === depth || topic === MAIN_SCREEN_TOPIC) {
      shown = null;
      releaseColor();
    }
    if (topic === depth) {
      for (const item of paired) if (item.frame !== feed.frame) item.frame.close();
      paired.length = 0;
    }
    feed.frame?.close();
    feed.frame = null;
    if (topic === MAIN_SCREEN_TOPIC) detections = [];
    dirty = true;
  }

  function ingestPanelFrame(topic: string, jpeg: Uint8Array) {
    const feed = feeds.get(topic);
    if (!feed || !jpeg.length) return false;
    // The LAN profile can keep publishing depth while the layer is off.
    if (topic === depth && !overlay) return true;
    const generation = feed.generation, ticket = ++sequence;
    const stamp = jpegStampSeconds(jpeg);
    void createImageBitmap(new Blob([jpeg as BlobPart], { type: "image/jpeg" })).then(bitmap => {
      if (feed.generation !== generation || ticket < feed.last) return bitmap.close();
      if (topic === MAIN_SCREEN_TOPIC) releaseColor();
      if (topic === MAIN_SCREEN_TOPIC && overlay && feed.frame && feed.stamp !== null && stamp !== null &&
          stamp > feed.stamp && stamp - feed.stamp <= DEPTH_PAIR_MAX_GAP_S) {
        previousColor = { stampS: feed.stamp, frame: feed.frame };
      } else if (feed.frame && !paired.some(item => item.frame === feed.frame)) {
        feed.frame.close();
      }
      feed.last = ticket;
      feed.frame = bitmap;
      feed.stamp = stamp;
      if (topic === MAIN_SCREEN_TOPIC) lastColorAt = performance.now();
      if (topic === depth && stamp !== null) {
        paired.push({ stampS: stamp, frame: bitmap });
        if (paired.length > DEPTH_FRAMES_KEPT) paired.shift()?.frame.close();
      }
      dirty = true;
    }, () => {
      if (feed.generation === generation && ticket > feed.last) {
        clear(topic, feed);
        feed.message = "Не удалось открыть кадр";
      }
    });
    return true;
  }

  function draw() {
    map.draw();
    if (detections.length && performance.now() > until) { detections = []; dirty = true; }
    const stale = performance.now() - lastColorAt > DEPTH_COLOR_STALE_MS;
    if (!dirty && !(shown && stale)) return;
    dirty = false;
    const feed = feeds.get(current);
    if (!feed) { shown = null; return; }
    view.hidden = !feed.frame;
    put("d-placeholder", feed.frame ? "" : feed.message || "Ожидаю изображение…");
    let frame = feed.frame;
    // The bridge allows one late depth frame at 5 Hz only after a close pair was found.
    const holding = shown && paired.includes(shown) && feed.stamp !== null &&
      Math.abs(shown.stampS - feed.stamp) <= DEPTH_PAIR_KEEP_GAP_S;
    shown = current === MAIN_SCREEN_TOPIC && frame && overlay && !stale
      ? pickDepthFrame(paired, feed.stamp, holding ? DEPTH_PAIR_KEEP_GAP_S : undefined)
      : null;
    // Do not mix the previous viewpoint with a newer one during a turn. Never wait for a frame,
    // go back once live video has been shown, or fall behind by more than the pairing window.
    if (shown && previousColor && feed.stamp !== null &&
        Math.abs(previousColor.stampS - shown.stampS) < Math.abs(feed.stamp - shown.stampS)) {
      frame = previousColor.frame;
    } else {
      releaseColor();
    }
    if (overlay && current === MAIN_SCREEN_TOPIC) {
      const absent = subscriptions?.streams.find(s => s.topic === depth)?.noSource;
      put("d-depth-note", shown ? "" : absent ? "Нет источника глубины" : "Жду парный кадр");
    }
    if (!frame) return;
    const { width: w, height: h } = frame;
    if (view.width !== w) view.width = w;
    if (view.height !== h) view.height = h;
    ctx.drawImage(frame, 0, 0);
    if (current !== MAIN_SCREEN_TOPIC) return;
    if (shown) {
      ctx.globalAlpha = opacity;
      ctx.drawImage(shown.frame, 0, 0, w, h);
      ctx.globalAlpha = 1;
    }
    if (!boxes) return;
    ctx.lineWidth = Math.max(2, w / 400);
    ctx.strokeStyle = "#48ffbb";
    const size = Math.max(14, w / 48);
    ctx.font = "600 " + size + "px sans-serif";
    for (const d of detections) {
      const x = (d.x - d.w / 2) * w, y = (d.y - d.h / 2) * h;
      ctx.strokeRect(x, y, d.w * w, d.h * h);
      const label = detectionLabel(d);
      ctx.fillStyle = "#111a27dc";
      ctx.fillRect(x, Math.max(0, y - size - 6), ctx.measureText(label).width + 10, size + 6);
      ctx.fillStyle = "#fff";
      ctx.fillText(label, x + 5, Math.max(size, y - 4));
    }
  }

  const profiles = get("d-profiles");
  for (const profile of PROFILE_IDS) {
    const key = button(PROFILE_LABELS[profile], () => opts.onStreamsAction?.({ kind: "profile", profile }));
    key.dataset.profile = profile;
    profiles.append(key);
  }
  function renderStreams(info: SubscriptionsView) {
    subscriptions = info;
    sync();
    put("d-total", Math.round(info.totalKbps) + " кбит/с");
    for (const key of profiles.querySelectorAll("button")) key.classList.toggle("active", key.dataset.profile === info.profile);
    const container = get("d-subscriptions");
    for (const s of info.streams) {
      const topic = s.topic;
      let row = document.getElementById("d-stream-" + topic);
      if (!row) {
        row = document.createElement("div");
        row.id = "d-stream-" + topic;
        row.className = "d-row";
        const key = button(streamTitle(topic), () => opts.onStreamsAction?.({ kind: "toggle", topic }));
        key.title = topic;
        row.append(key, document.createElement("small"), button("", () => opts.onStreamsAction?.({ kind: "rate", topic })));
        container.append(row);
      }
      const required = topic === depth && overlay;
      const key = row.children[0] as HTMLButtonElement;
      key.disabled = required;
      key.title = required ? "Нужен для слоя глубины на камере" : topic;
      key.classList.toggle("active", s.enabled || required);
      row.children[1].textContent = s.noSource ? "Нет данных" : s.enabled || required ? Math.round(s.kbps) + " кбит/с" : "Выкл";
      row.children[2].textContent = s.maxHz === null ? "Макс." : s.maxHz + " Гц";
    }
  }

  return {
    wallPlan, nav: map.nav, ingestMapFrame: map.ingestMapFrame, lidar: map.lidar,
    renderStreams, ingestPanelFrame, videoTopics: () => Array.from(feeds.keys()),
    setVideoPlaceholder(topic: string, lines: readonly string[] | null) {
      const feed = feeds.get(topic);
      if (!feed) return;
      // A required depth stream may be off in the selected bandwidth profile.
      // Its standalone placeholder must not invalidate live frame pairs.
      if (topic === depth && overlay && input.state().connected &&
          subscriptions?.streams.some(s => s.topic === depth && !s.enabled && !s.noSource)) return;
      feed.message = lines?.join(" · ") || "";
      if (lines) clear(topic, feed);
    },
    detections: {
      enabled: () => boxes,
      setEnabled(on: boolean) { boxes = on; sync(); },
      onToggle(fn: typeof toggle) { toggle = fn; },
      update(data: readonly Detection[], now: number) {
        detections = data; until = now + DETECTIONS_STALE_MS; dirty = true;
      }
    },
    frontPerson: { show: showFront },
    depthOverlay: {
      setOpacity(value: number) { opacity = value; sync(); },
      setEnabled: setOverlay,
      onChange(fn: typeof change) { change = fn; }
    },
    draw,
    dispose() {
      for (const [topic, feed] of feeds) clear(topic, feed);
      map.dispose();
    }
  };
}
