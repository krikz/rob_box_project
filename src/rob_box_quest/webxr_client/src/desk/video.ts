import { MAIN_SCREEN_TOPIC, CEILING_SCREEN_TOPIC, type CaptainBridgeOptions } from "../scene/captain_bridge";
import { detectionLabel, DETECTIONS_STALE_MS, type Detection } from "../state/detections";
import { jpegStampSeconds } from "../state/frame_stamp";
import { pickDepthFrame, snapOpacity, type StampedFrame } from "../state/depth_pairing";
import { PROFILE_IDS, PROFILE_LABELS, type SubscriptionsView } from "../state/subscription_manager";
import { streamTitle } from "../state/bridge_words";
import { get, icon, button, put } from "./ui";
import { createMap, mapMarkup } from "./map";
import type { DeskInput } from "./controls";

const depth = "camera_oak_depth";
const channels = [MAIN_SCREEN_TOPIC, CEILING_SCREEN_TOPIC, depth, "map"];
const options = [
  icon("camera") + "Камера", icon("ceiling") + "Потолок", icon("layers") + "Глубина", icon("map") + "План"
];
export const screenMarkup = `
  <div class="d-screen">
    <div class="d-cameras d-row">${options.map((v, i) => '<button id="d-cam-' + i + '">' + v + '</button>').join("")}
      <button id="d-expand" title="Развернуть изображение" aria-label="Развернуть изображение">${icon("expand")}</button>
    </div>
    <div class="d-viewport" id="d-viewport">
      <canvas id="d-feed" aria-label="Изображение робота"></canvas>
      <span id="d-placeholder"></span>
    </div>
    <div id="d-plan-slot"></div>
    <div class="d-tools d-row">
      <span id="d-fps"></span>
      <button id="d-boxes">${icon("scan")}Рамки</button>
      <button id="d-overlay">${icon("layers")}Слой глубины</button>
      <input id="d-opacity" type="range" min="20" max="100" step="20" aria-label="Видимость глубины">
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
  for (const id of channels.slice(0, -1)) {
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
  let opacity = 0.6;
  let change = (_on: boolean, _opacity: number) => {};
  const range = get<HTMLInputElement>("d-opacity");
  const map = createMap(opts, input, () => choose("map"));
  const grid = get("d-map");
  const tools = get("d-plan-tools");
  let subscriptions: SubscriptionsView | null = null;
  const badge = get("d-fps");
  function sync() {
    const color = current === MAIN_SCREEN_TOPIC;
    get("d-boxes").hidden = get("d-overlay").hidden = !color;
    get("d-boxes").classList.toggle("active", boxes);
    get("d-overlay").classList.toggle("active", overlay);
    range.hidden = !color || !overlay;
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
    channels.forEach((topic, i) => get("d-cam-" + i).setAttribute("aria-pressed", String(topic === id)));
    sync();
  }
  channels.forEach((topic, i) => { get("d-cam-" + i).onclick = () => choose(topic); });
  get("d-expand").onclick = () => document.body.classList.toggle("d-wide");
  const wallPlan = {
    setOpen(open: boolean) { choose(open ? "map" : MAIN_SCREEN_TOPIC); },
    toggle() { choose(current === "map" ? MAIN_SCREEN_TOPIC : "map"); }
  };
  choose(current);

  get("d-boxes").onclick = () => { toggle(boxes = !boxes); sync(); };
  get("d-overlay").onclick = () => { change(overlay = !overlay, opacity); sync(); };
  range.oninput = () => { opacity = snapOpacity(+range.value / 100); change(overlay, opacity); sync(); };

  function clear(topic: string, feed: Feed) {
    feed.generation++;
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
    const generation = feed.generation, ticket = ++sequence;
    const stamp = jpegStampSeconds(jpeg);
    void createImageBitmap(new Blob([jpeg as BlobPart], { type: "image/jpeg" })).then(bitmap => {
      if (feed.generation !== generation || ticket < feed.last) return bitmap.close();
      if (feed.frame && !paired.some(item => item.frame === feed.frame)) feed.frame.close();
      feed.last = ticket;
      feed.frame = bitmap;
      feed.stamp = stamp;
      if (topic === depth && stamp !== null) {
        paired.push({ stampS: stamp, frame: bitmap });
        if (paired.length > 4) paired.shift()?.frame.close();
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
    if (!dirty) return;
    dirty = false;
    const feed = feeds.get(current);
    if (!feed) return;
    view.hidden = !feed.frame;
    put("d-placeholder", feed.frame ? "" : feed.message || "Ожидаю изображение…");
    const frame = feed.frame;
    if (!frame) return;
    const { width: w, height: h } = frame;
    if (view.width !== w) view.width = w;
    if (view.height !== h) view.height = h;
    ctx.drawImage(frame, 0, 0);
    if (current !== MAIN_SCREEN_TOPIC) return;
    const match = overlay && pickDepthFrame(paired, feed.stamp);
    if (match) {
      ctx.globalAlpha = opacity;
      ctx.drawImage(match.frame, 0, 0, w, h);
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
      row.children[0].classList.toggle("active", s.enabled);
      row.children[1].textContent = s.noSource ? "Нет данных" : s.enabled ? Math.round(s.kbps) + " кбит/с" : "Выкл";
      row.children[2].textContent = s.maxHz === null ? "Макс." : s.maxHz + " Гц";
    }
  }

  return {
    wallPlan, nav: map.nav, ingestMapFrame: map.ingestMapFrame, lidar: map.lidar,
    renderStreams, ingestPanelFrame, videoTopics: () => Array.from(feeds.keys()),
    setVideoPlaceholder(topic: string, lines: readonly string[] | null) {
      const feed = feeds.get(topic);
      if (!feed) return;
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
    depthOverlay: {
      setOpacity(value: number) { opacity = value; sync(); },
      setEnabled(value: boolean) { overlay = value; sync(); },
      onChange(fn: typeof change) { change = fn; }
    },
    draw,
    dispose() {
      for (const [topic, feed] of feeds) clear(topic, feed);
      map.dispose();
    }
  };
}
