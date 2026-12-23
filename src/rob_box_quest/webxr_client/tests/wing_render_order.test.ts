// Крылья ТАРС поверх слоёв пола (issue #5913): прозрачный проход с порядком выше пола, внутри крыла — по глубине.
//
// jsdom не умеет canvas 2D — заглушка контекста принимает любые вызовы. Мостик создаётся только с WebGL, поэтому
// проводку в сцене тест читает из исходника (приём bridge_mind_wiring.test.ts).

import { beforeAll, describe, expect, it } from "vitest";
import * as THREE from "three";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { createMindPanel } from "../src/scene/mind_panel";
import { createTars1TextPanel } from "../src/scene/tars1_text_panel";
import { createTars2MetricsPanel } from "../src/scene/tars2_metrics_panel";
import {
  WALL_SCREEN_LEVEL_STEP,
  WALL_SCREEN_RENDER_ORDER,
  WING_RENDER_ORDER,
  liftOverFloor,
  liftWallScreenOverFloor
} from "../src/scene/wing_render_order";
import { VideoPanel } from "../src/scene/video_panel";
import { createDetectionOverlay } from "../src/scene/detection_overlay";
import { createDepthOverlay } from "../src/scene/depth_overlay";
import { createFrontPersonCard } from "../src/scene/front_person_card";

beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = function () {
    const store: Record<string | symbol, unknown> = {};
    const noop = (): void => {};
    return new Proxy(store, {
      get(target, prop) {
        if (prop in target) return target[prop];
        if (prop === "measureText") return (text: string) => ({ width: String(text).length * 12 });
        if (prop === "createLinearGradient" || prop === "createRadialGradient") return () => ({ addColorStop: noop });
        if (prop === "getImageData") return () => ({ data: new Uint8ClampedArray(4) });
        return noop;
      },
      set(target, prop, value) {
        target[prop] = value;
        return true;
      }
    }) as unknown as CanvasRenderingContext2D;
  } as unknown as typeof HTMLCanvasElement.prototype.getContext;
});

/** Слои пола мостика: самый высокий порядок у них — 14 (кнопка отмены цели — 12, статус над картой — 14). */
const FLOOR_RENDER_ORDER_MAX = 14;

function meshesOf(root: THREE.Object3D): THREE.Mesh[] {
  const out: THREE.Mesh[] = [];
  root.traverse((object) => {
    if (object instanceof THREE.Mesh) out.push(object);
  });
  return out;
}

function materialsOf(mesh: THREE.Mesh): THREE.Material[] {
  return Array.isArray(mesh.material) ? mesh.material : [mesh.material];
}

describe("liftOverFloor", () => {
  it("порядок — по удалению от плоскости крыла: основа, слой, то, что над слоем", () => {
    const base = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ side: THREE.DoubleSide }));
    base.scale.set(4.8, 2.7, 1);
    base.rotation.y = -0.87;
    base.position.set(3, 1.5, -1);
    const layer = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial());
    layer.position.z = 0.002;
    const mark = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial());
    mark.position.z = 0.002;
    layer.add(mark);
    base.add(layer);
    expect(liftOverFloor(base)).toBe(3);
    expect([base.renderOrder, layer.renderOrder, mark.renderOrder]).toEqual([
      WING_RENDER_ORDER,
      WING_RENDER_ORDER + 1,
      WING_RENDER_ORDER + 2
    ]);
    for (const mesh of [base, layer, mark]) expect(materialsOf(mesh)[0].transparent).toBe(true);
    // Плоский двусторонний экран — одним проходом: без второй программы шейдера и второго вызова (#5805).
    expect(materialsOf(base)[0].forceSinglePass).toBe(true);
    expect(materialsOf(layer)[0].forceSinglePass).toBe(false);
  });

  it("экран «ГОЛОВА»: выше пола; основа, подсветка, слои блоков, вкладка — по порядку", () => {
    const panel = createMindPanel({ size: { width: 4.8, height: 2.7 }, tabSide: "left" });
    panel.object.rotation.y = -0.87;
    liftOverFloor(panel.object);
    for (const mesh of meshesOf(panel.object)) {
      expect(mesh.renderOrder, mesh.name).toBeGreaterThan(FLOOR_RENDER_ORDER_MAX);
      for (const material of materialsOf(mesh)) expect(material.transparent, mesh.name).toBe(true);
    }
    const layers = meshesOf(panel.mesh).filter(
      (mesh) => mesh !== panel.mesh && mesh.material instanceof THREE.MeshBasicMaterial && mesh.material.map !== null
    );
    expect(layers.length).toBeGreaterThan(0);
    for (const layer of layers) {
      expect(layer.renderOrder).toBeGreaterThan(panel.mesh.renderOrder);
      expect(layer.renderOrder).toBeLessThan(panel.tab.renderOrder);
    }
    panel.dispose();
  });

  it("крылья ТАРС 1 и ТАРС 2: все меши выше пола и в прозрачном проходе", () => {
    for (const wing of [createTars1TextPanel({ typewriterCps: 90 }).mesh, createTars2MetricsPanel().mesh]) {
      wing.scale.set(4.8, 2.7, 1);
      liftOverFloor(wing);
      expect(wing.renderOrder).toBe(WING_RENDER_ORDER);
      for (const mesh of meshesOf(wing)) {
        expect(mesh.renderOrder, mesh.name).toBeGreaterThanOrEqual(WING_RENDER_ORDER);
        for (const material of materialsOf(mesh)) expect(material.transparent, mesh.name).toBe(true);
      }
    }
  });
});

describe("liftWallScreenOverFloor: экран-стена над слоями пола (запись шлема 18.12.2026, #5767)", () => {
  /** План этажа на той же стене — 13…13,12 (map_panel.ts); вкладка «ПЛАН ЭТАЖА» — 13,5 (wall_plan.ts). */
  const PLAN_TOP = 13.12;
  const PLAN_TAB = 13.5;

  function mainScreen() {
    const size = { width: 4.8, height: 2.7 };
    const video = new VideoPanel(
      { id: "main_screen", topic: "camera_rear", position: { x: 0, y: 1.5, z: -3.9 }, facing: { x: 0, z: 1 }, size, selected: false },
      { showLabel: false, canvasWidth: 1280, canvasHeight: 720 }
    );
    const detections = createDetectionOverlay({ size });
    const depth = createDepthOverlay({ size });
    const card = createFrontPersonCard({ size });
    video.mesh.add(detections.object, depth.object, card.object);
    return { video, detections, depth, card };
  }

  it("видео, глубина, рамки, подписи, галочки, карточка — по порядку, выше пола и плана, ниже вкладки и пультов", () => {
    const { video, detections, card } = mainScreen();
    const levels = liftWallScreenOverFloor(video.mesh);
    expect(levels).toBeGreaterThanOrEqual(5);
    expect(video.mesh.renderOrder).toBe(WALL_SCREEN_RENDER_ORDER);
    for (const mesh of meshesOf(video.mesh)) {
      expect(mesh.renderOrder, mesh.name).toBeGreaterThan(FLOOR_RENDER_ORDER_MAX - 2); // пол — до 12
      expect(mesh.renderOrder, mesh.name).toBeGreaterThan(PLAN_TOP);
      expect(mesh.renderOrder, mesh.name).toBeLessThan(PLAN_TAB);
      for (const material of materialsOf(mesh)) expect(material.transparent, mesh.name).toBe(true);
    }
    const order = (name: string): number => meshesOf(video.mesh).find((mesh) => mesh.name === name)!.renderOrder;
    expect(order("depth_overlay_layer")).toBeGreaterThan(video.mesh.renderOrder);
    expect(order("detection_boxes")).toBeGreaterThan(order("depth_overlay_layer"));
    expect(order("detection_label")).toBeGreaterThan(order("detection_boxes"));
    expect(detections.toggle.renderOrder).toBeGreaterThan(order("detection_label"));
    expect(card.object.renderOrder).toBeGreaterThan(detections.toggle.renderOrder);
    expect(card.object.renderOrder).toBeCloseTo(WALL_SCREEN_RENDER_ORDER + (levels - 1) * WALL_SCREEN_LEVEL_STEP, 9);
  });

  it("непрозрачное (видео, рамки) — без смешивания и пишет глубину: на вид как было, сменилась только очередь", () => {
    const { video } = mainScreen();
    liftWallScreenOverFloor(video.mesh);
    const material = video.mesh.material as THREE.MeshBasicMaterial;
    expect(material.blending).toBe(THREE.NoBlending);
    expect(material.depthWrite).toBe(true);
    expect(material.forceSinglePass).toBe(true);
    const boxes = meshesOf(video.mesh).find((mesh) => mesh.name === "detection_boxes")!;
    expect((boxes.material as THREE.Material).blending).toBe(THREE.NoBlending);
    const card = meshesOf(video.mesh).find((mesh) => mesh.name === "front_person_card")!;
    expect((card.material as THREE.Material).blending).toBe(THREE.NormalBlending);
  });

  it("туман экран не трогает: «глазами робота» он стоит в 13 м; крыльям он как был", () => {
    const { video } = mainScreen();
    liftWallScreenOverFloor(video.mesh);
    for (const mesh of meshesOf(video.mesh)) {
      for (const material of materialsOf(mesh)) {
        if ("fog" in material) expect(material.fog, mesh.name).toBe(false);
      }
    }
    const wing = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial());
    liftOverFloor(wing);
    expect((wing.material as THREE.MeshBasicMaterial).fog).toBe(true);
  });
});

describe("проводка в сцене мостика", () => {
  const here = dirname(fileURLToPath(import.meta.url));
  const bridge = readFileSync(join(here, "..", "src", "scene", "captain_bridge.ts"), "utf-8")
    .replace(/\/\*[\s\S]*?\*\//g, "")
    .split("\n")
    .map((line) => line.replace(/\/\/.*$/, ""))
    .join("\n");

  it("все крылья (и экран задания личности на правом) подняты над полом, когда собраны и поставлены", () => {
    expect(bridge).toMatch(
      /for \(const wing of \[tars1Panel\.mesh, tars2Panel\.mesh, mindPanel\.object, taskDraftPanel\.object\]\) liftOverFloor\(wing\);/
    );
    const lift = bridge.indexOf("liftOverFloor(wing)");
    expect(lift).toBeGreaterThan(bridge.indexOf("scene.add(mindPanel.object);"));
    expect(lift).toBeGreaterThan(bridge.indexOf("scene.add(taskDraftPanel.object);"));
    expect(lift).toBeGreaterThan(bridge.indexOf("scene.add(tars1Panel.mesh);"));
    expect(lift).toBeGreaterThan(bridge.indexOf("scene.add(tars2Panel.mesh);"));
  });

  it("экран-стена поднят над полом, когда к нему добавлены рамки, глубина и карточка", () => {
    const lift = bridge.indexOf("liftWallScreenOverFloor(mainScreen.mesh);");
    expect(lift).toBeGreaterThan(0);
    expect(lift).toBeGreaterThan(bridge.indexOf("mainScreen.mesh.add(detectionOverlay.object);"));
    expect(lift).toBeGreaterThan(bridge.indexOf("mainScreen.mesh.add(depthOverlay.object);"));
    expect(lift).toBeGreaterThan(bridge.indexOf("mainScreen.mesh.add(frontPersonCard.object);"));
  });

  it("слои пола — ниже экрана-стены: ни один renderOrder пола не доходит до его порядка", () => {
    const floorModules = ["floor_overlay.ts", "lidar_overlay.ts", "nav_overlay.ts", "costmap_overlay.ts", "ceiling_tag_marks.ts", "waypoint_marks.ts"];
    for (const file of floorModules) {
      const source = readFileSync(join(here, "..", "src", "scene", file), "utf-8");
      for (const match of source.matchAll(/renderOrder = (\d+(?:\.\d+)?)/g)) {
        expect(Number(match[1]), `${file}: renderOrder = ${match[1]}`).toBeLessThan(WALL_SCREEN_RENDER_ORDER);
      }
    }
  });

  it("слои пола — ниже крыльев: ни один renderOrder пола не доходит до порядка крыла", () => {
    const floorModules = [
      "floor_overlay.ts",
      "lidar_overlay.ts",
      "nav_overlay.ts",
      "costmap_overlay.ts",
      "ceiling_tag_marks.ts",
      "waypoint_marks.ts"
    ];
    for (const file of floorModules) {
      const source = readFileSync(join(here, "..", "src", "scene", file), "utf-8");
      for (const match of source.matchAll(/renderOrder = (\d+(?:\.\d+)?)/g)) {
        expect(Number(match[1]), `${file}: renderOrder = ${match[1]}`).toBeLessThan(WING_RENDER_ORDER);
      }
    }
  });
});
