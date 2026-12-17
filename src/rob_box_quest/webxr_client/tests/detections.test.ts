// Рамки детекций на главном экране (#6037): кадр потока, подписи, словарь классов, наложение и проводка.

import { beforeAll, describe, expect, it } from "vitest";
import * as THREE from "three";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { encodeMsgpackMap } from "../src/wire/msgpack";
import { COCO_RU, DETECTIONS_STALE_MS, detectionLabel, parseDetections } from "../src/state/detections";
import { DETECTIONS_TOGGLE_TARGET_ID, createDetectionOverlay } from "../src/scene/detection_overlay";

beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = function () {
    const store: Record<string | symbol, unknown> = {};
    const noop = (): void => {};
    return new Proxy(store, {
      get(target, prop) {
        if (prop in target) return target[prop];
        if (prop === "measureText") return (text: string) => ({ width: String(text).length * 12 });
        return noop;
      },
      set(target, prop, value) {
        target[prop] = value;
        return true;
      }
    }) as unknown as CanvasRenderingContext2D;
  } as unknown as typeof HTMLCanvasElement.prototype.getContext;
});

const here = dirname(fileURLToPath(import.meta.url));

function frame(detections: Array<Record<string, unknown>>): Uint8Array {
  return encodeMsgpackMap({ ts_ms: 1, detections } as never);
}

const person = { id: 0, cls: "person", x: 0.5, y: 0.5, z: 2.4, w: 0.2, h: 0.6, conf: 0.9 };

describe("кадр person_detections", () => {
  it("рамки в долях кадра, расстояние, имя лица; без размера — мимо", () => {
    const list = parseDetections(
      frame([person, { id: 1, cls: "face", x: 0.4, y: 0.3, z: -1, w: 0.05, h: 0.08, conf: 0.8, name: "Вася" }, { cls: "cup", w: 0 }])
    );
    expect(list).toHaveLength(2);
    expect(list?.[0]).toMatchObject({ cls: "person", x: 0.5, w: 0.2, distanceM: 2.4, name: null });
    expect(list?.[1]).toMatchObject({ cls: "face", distanceM: null, name: "Вася" });
    expect(parseDetections(new Uint8Array([1, 2, 3]))).toBeNull();
  });

  it("подпись по-русски; лицо — имя; неизвестный класс — как есть", () => {
    const [p] = parseDetections(frame([person]))!;
    expect(detectionLabel(p)).toBe("человек");
    expect(detectionLabel({ ...p, cls: "chair" })).toBe("стул");
    expect(detectionLabel({ ...p, cls: "face", name: "Вася" })).toBe("Вася");
    expect(detectionLabel({ ...p, cls: "face" })).toBe("лицо");
    expect(detectionLabel({ ...p, cls: "robot vacuum" })).toBe("robot vacuum");
  });

  it("словарь классов совпадает с COCO_RU личности", () => {
    const python = readFileSync(join(here, "../../../rob_box_mcp_tools/rob_box_mcp_tools/perception_projection.py"), "utf8");
    const block = python.slice(python.indexOf("COCO_RU: Dict[str, str] = {"));
    const pairs = Object.fromEntries([...block.slice(0, block.indexOf("}")).matchAll(/'([^']+)':\s*'([^']+)'/g)].map((m) => [m[1], m[2]]));
    expect(COCO_RU).toEqual(pairs);
  });
});

describe("createDetectionOverlay", () => {
  it("галочка включает и выключает; выключенные рамки кадры не рисуют", () => {
    const toggled: boolean[] = [];
    const overlay = createDetectionOverlay({ size: { width: 4.8, height: 2.7 } });
    overlay.onToggle((on) => toggled.push(on));
    overlay.update(parseDetections(frame([person]))!, 0);
    expect(overlay.view().boxes).toBe(0);
    expect(overlay.select(DETECTIONS_TOGGLE_TARGET_ID)).toBe(true);
    expect(overlay.enabled()).toBe(true);
    overlay.update(parseDetections(frame([person, { ...person, cls: "cup" }]))!, 1000);
    expect(overlay.view()).toEqual({ enabled: true, boxes: 2, labels: ["человек", "чашка"] });
    overlay.tick(1000 + DETECTIONS_STALE_MS + 1);
    expect(overlay.view().boxes).toBe(0);
    expect(overlay.select(DETECTIONS_TOGGLE_TARGET_ID)).toBe(true);
    expect(toggled).toEqual([true, false]);
    expect(overlay.select("faces:toggle")).toBe(false);
    overlay.dispose();
  });

  it("у плашки подписи карта с самого начала — программа шейдера собирается заранее, не в кадре первой рамки (#5805)", () => {
    const overlay = createDetectionOverlay({ size: { width: 4.8, height: 2.7 } });
    const materials = overlay.object.children
      .filter((o) => o.name === "detection_label")
      .map((o) => (o as THREE.Mesh).material as THREE.MeshBasicMaterial);
    expect(materials.length).toBeGreaterThan(0);
    expect(materials.every((m) => m.map?.name === "detection-label-placeholder")).toBe(true);
    const versions = materials.map((m) => m.version);
    overlay.setEnabled(true);
    overlay.update(parseDetections(frame([person, { ...person, cls: "cup" }]))!, 0);
    expect(materials.slice(0, 2).map((m) => m.map?.name)).toEqual(["detection-label", "detection-label"]);
    // Меняется только картинка: вариант шейдера тот же, пересборку материала подпись не просит.
    expect(materials.map((m) => m.version)).toEqual(versions);
    overlay.dispose();
  });

  it("галочка — в левом верхнем углу экрана; смена размера (вставка на плане) переносит её и гасит рамки", () => {
    const overlay = createDetectionOverlay({ size: { width: 4.8, height: 2.7 } });
    expect(overlay.toggle.position.x).toBeLessThan(0);
    expect(overlay.toggle.position.y).toBeGreaterThan(0);
    overlay.setEnabled(true);
    overlay.update(parseDetections(frame([person]))!, 0);
    overlay.setSize(1.6, 0.9);
    expect(overlay.view().boxes).toBe(0);
    expect(overlay.toggle.position.x).toBeGreaterThan(-0.8);
    overlay.dispose();
  });
});

describe("проводка", () => {
  const main = readFileSync(join(here, "../src/main.ts"), "utf8");
  const bridge = readFileSync(join(here, "../src/scene/captain_bridge.ts"), "utf8");

  it("мостик: рамки — дочерние к главному экрану, размер — вместе с камерой, луч и тик", () => {
    expect(bridge).toContain("mainScreen.mesh.add(detectionOverlay.object)");
    expect(bridge).toContain("detectionOverlay.setSize(rect.width, rect.height)");
    expect(bridge).toContain("detectionOverlay.tick(now)");
  });

  it("main: подписка по галочке и после входа, кадры в наложение, выбор в localStorage", () => {
    expect(main).toContain('conn?.subscribe("person_detections", "low")');
    expect(main).toContain('conn?.unsubscribe("person_detections")');
    expect(main).toContain("if (bridge.detections.enabled() && !subs.isStandby()) subscribeDetections();");
    // Шлем снят дольше 15 с (ожидание, #5718) — рамки не тянем; вернулся оператор — подписка снова.
    expect(main).toMatch(
      /subs\.setStandby\(standby\);[\s\S]{0,200}if \(bridge\.detections\.enabled\(\)\) \{\s*if \(standby\) conn\?\.unsubscribe\("person_detections"\);\s*else subscribeDetections\(\);/
    );
    expect(main).toContain("bridge.detections.update(detections, performance.now())");
    expect(main).toContain('"robbox.detections"');
  });
});
