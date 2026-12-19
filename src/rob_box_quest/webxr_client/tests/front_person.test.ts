// Карточка «кто перед роботом» (#5767): кого показать по кадрам рамок, тексты, когда спросить снимок и сводку, меш на
// видео главного экрана, карточка пульта ?desk=1 и проводка main.ts.

import { beforeAll, describe, expect, it, vi } from "vitest";
import * as THREE from "three";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { encodeMsgpackMap } from "../src/wire/msgpack";
import { parseDetections, type Detection } from "../src/state/detections";
import type { FaceList, FaceRow } from "../src/state/faces";
import {
  FRONT_ADDRESSEE_HOLD_MS,
  FRONT_KEEP_RATIO,
  FRONT_LINGER_MS,
  FRONT_LIST_GAP_MS,
  FRONT_LIST_TRIES,
  FRONT_PHOTOS_KEPT,
  FrontPersonModel,
  FrontPersonTracker,
  frontCardText,
  frontHeading,
  pickFrontFace,
  recognizedFaces,
  rowForPerson,
  sameName,
  type FrontPersonView
} from "../src/state/front_person";
import {
  FRONT_CARD_ASPECT,
  FRONT_CARD_BOTTOM_FRACTION,
  FRONT_CARD_MIN_SCREEN_W_M,
  FRONT_CARD_WIDTH_FRACTION,
  createFrontPersonCard
} from "../src/scene/front_person_card";
import { createDetectionOverlay } from "../src/scene/detection_overlay";
import { SIM_VASYA_PERSON_ID, simFaceList, simFacePhoto } from "../src/dev/sim_faces";
import { createDesk } from "../src/desk";

beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = function () {
    const store: Record<string | symbol, unknown> = {};
    const noop = (): void => {};
    return new Proxy(store, {
      get(target, prop) {
        if (prop in target) return target[prop];
        if (prop === "measureText") return (value: string) => ({ width: String(value).length * 12 });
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
const VASYA = "5a1f0000-7c2d-4e1a-9b3f-0d5e6a7b8c9d";
const MASHA = "5a1f0007-1111-4222-8333-444455556666";

function face(personId: string | null, size: number, name: string | null = null): Detection {
  return { cls: "face", x: 0.5, y: 0.3, w: size, h: size, conf: 0.8, distanceM: 1.4, name, personId };
}

function row(id: string, patch: Partial<FaceRow> = {}): FaceRow {
  return {
    id,
    name: null,
    epithet: null,
    encounters: 0,
    lastSeenMs: null,
    hasSnapshot: true,
    group: null,
    similarity: null,
    sameName: false,
    look: null,
    ...patch
  };
}

function list(people: FaceRow[], patch: Partial<FaceList> = {}): FaceList {
  return { ok: true, reason: null, filter: "today", people, total: people.length, query: null, offset: 0, groups: null, ...patch };
}

describe("кадр рамок: id человека у лица", () => {
  it("`pid` лица — id из базы (uuid владельца); мусор и чужие классы — без id", () => {
    const frame = encodeMsgpackMap({
      ts_ms: 1,
      detections: [
        { id: 0, cls: "face", x: 0.4, y: 0.3, z: 1.2, w: 0.05, h: 0.08, conf: 0.8, name: "Вася", pid: VASYA },
        { id: 1, cls: "face", x: 0.6, y: 0.3, z: 1.2, w: 0.05, h: 0.08, conf: 0.8, pid: "../etc/passwd" },
        { id: 2, cls: "person", x: 0.5, y: 0.5, z: 2.4, w: 0.2, h: 0.6, conf: 0.9 }
      ]
    } as never);
    const detections = parseDetections(frame)!;
    expect(detections.map((d) => d.personId)).toEqual([VASYA, null, null]);
  });
});

describe("кто перед роботом", () => {
  it("только узнанные лица; самый крупный; прежний держится, пока не меньше 0,6 самого крупного", () => {
    const person: Detection = { ...face(null, 0.2), cls: "person" };
    expect(recognizedFaces([person, face(null, 0.1), face(VASYA, 0.05, "Вася")])).toEqual([
      { personId: VASYA, name: "Вася", area: 0.05 * 0.05 }
    ]);
    const faces = recognizedFaces([face(VASYA, 0.08), face(MASHA, 0.1)]);
    expect(pickFrontFace(faces, null)?.personId).toBe(MASHA);
    expect(FRONT_KEEP_RATIO).toBe(0.6);
    expect(pickFrontFace(faces, VASYA)?.personId).toBe(VASYA); // 0,64 от самого крупного — карточка не прыгает
    expect(pickFrontFace(recognizedFaces([face(VASYA, 0.07), face(MASHA, 0.1)]), VASYA)?.personId).toBe(MASHA);
    expect(pickFrontFace([], VASYA)).toBeNull();
  });

  it("детектор моргнул — карточка остаётся; узнанного лица нет дольше 3 с — уходит", () => {
    const tracker = new FrontPersonTracker();
    expect(tracker.update([face(VASYA, 0.05)], 0)?.personId).toBe(VASYA);
    expect(tracker.update([], 200)?.personId).toBe(VASYA);
    expect(tracker.tick(FRONT_LINGER_MS)?.personId).toBe(VASYA);
    expect(tracker.tick(FRONT_LINGER_MS + 1)).toBeNull();
    tracker.update([face(VASYA, 0.05)], 10_000);
    tracker.reset();
    expect(tracker.tick(10_001)).toBeNull();
  });

  it("тексты: имя, кличка, встречи; без имени — кличка или «незнакомец <id>»; без сводки — «узнал по лицу»", () => {
    const vasya = { personId: VASYA, name: "Вася", area: 0.01 };
    expect(frontCardText(vasya, row("5a1f0000", { name: "Вася", epithet: "в очках", encounters: 3 }))).toEqual({
      title: "Вася",
      epithet: "«в очках»",
      details: "3 встречи",
      look: null
    });
    expect(frontCardText(vasya, null)).toEqual({ title: "Вася", epithet: null, details: "узнал по лицу", look: null });
    const stranger = { personId: MASHA, name: null, area: 0.01 };
    expect(frontCardText(stranger, row("5a1f0007", { epithet: "в красной куртке", encounters: 21 }))).toEqual({
      title: "«в красной куртке»",
      epithet: null,
      details: "21 встреча",
      look: null
    });
    expect(frontCardText(stranger, row("5a1f0007", { encounters: 11 })).details).toBe("11 встреч");
    expect(frontCardText(stranger, null).title).toBe("незнакомец 5a1f0007");
  });

  it("строка сводки — по началу id (у владельца — 8 знаков)", () => {
    const rows = [row("5a1f0007"), row("5a1f0000", { name: "Вася" })];
    expect(rowForPerson(rows, VASYA.toUpperCase())?.name).toBe("Вася");
    expect(rowForPerson(rows, "6b2e0000-aaaa")).toBeNull();
  });
});

function model() {
  const shown: Array<FrontPersonView | null> = [];
  const photos: string[] = [];
  let rowsAsks = 0;
  let rowsAllowed = true;
  const card = new FrontPersonModel({
    askPhoto: (id) => photos.push(id) > 0,
    askRows: () => {
      if (!rowsAllowed) return false;
      rowsAsks += 1;
      return true;
    },
    show: (view) => shown.push(view)
  });
  return {
    card,
    shown,
    photos,
    rowsAsks: () => rowsAsks,
    allowRows: (on: boolean) => {
      rowsAllowed = on;
    }
  };
}

describe("FrontPersonModel: снимок, сводка, перерисовка", () => {
  it("новый человек — карточка сразу, снимок и список «сегодня» спрошены один раз; кадры того же — без перерисовки", () => {
    const { card, shown, photos, rowsAsks } = model();
    card.update([face(VASYA, 0.05, "Вася")], 0);
    card.update([face(VASYA, 0.05, "Вася")], 200);
    card.update([face(VASYA, 0.051, "Вася")], 400);
    expect(shown).toHaveLength(1);
    expect(shown[0]).toMatchObject({ personId: VASYA, title: "Вася", details: "узнал по лицу", photo: null, photoPending: true });
    expect(photos).toEqual([VASYA]);
    expect(rowsAsks()).toBe(1);
    expect(card.ownsPhoto(VASYA.toUpperCase())).toBe(true);
    expect(card.ownsPhoto("5a1f0000")).toBe(false);
  });

  it("свой ответ списка — карточке, не экрану; чужой (экрана «ЛИЦА») — экрану, но строки берутся", () => {
    const { card, shown } = model();
    card.update([face(VASYA, 0.05, "Вася")], 0);
    expect(card.takeList(list([row("5a1f0000", { name: "Вася", encounters: 3 })], { filter: "all" }), 100)).toBe(false);
    expect(shown.at(-1)).toMatchObject({ details: "3 встречи" });
    expect(card.takeList(list([row("5a1f0000", { name: "Вася", encounters: 4 })]), 200)).toBe(true);
    expect(shown.at(-1)).toMatchObject({ details: "4 встречи" });
    expect(card.takeList(list([row("5a1f0000", { name: "Вася", encounters: 5 })]), 300)).toBe(false); // просьбы нет
    expect(shown.at(-1)).toMatchObject({ details: "5 встреч" });
  });

  it("отказ консоли на просьбу карточки — тоже её: экран «ЛИЦА» его не спрашивал", () => {
    const { card } = model();
    card.update([face(VASYA, 0.05)], 0);
    expect(card.takeList(list([], { ok: false, reason: "timeout" }), 100)).toBe(true);
  });

  it("снимок пришёл — перерисовка со снимком; у владельца снимка нет — «нет снимка» без повторов", () => {
    const { card, shown, photos } = model();
    const image = { width: 256, height: 256, close: vi.fn() } as unknown as ImageBitmap;
    card.update([face(VASYA, 0.05)], 0);
    card.setPhoto(VASYA, image, 100);
    expect(shown.at(-1)).toMatchObject({ photo: image, photoPending: false });
    expect(card.ownsPhoto(VASYA)).toBe(false);
    card.update([face(MASHA, 0.05)], 200);
    card.setPhoto(MASHA, null, 300);
    card.update([face(MASHA, 0.05)], 400);
    expect(shown.at(-1)).toMatchObject({ personId: MASHA, photo: null, photoPending: false });
    expect(photos).toEqual([VASYA, MASHA]);
  });

  it("сбой связи на снимке — спросить снова; новый сеанс — тоже", () => {
    const { card, photos } = model();
    card.update([face(VASYA, 0.05)], 0);
    card.photoFailed(VASYA);
    card.update([face(VASYA, 0.05)], 200);
    expect(photos).toEqual([VASYA, VASYA]);
    card.connectionReset();
    card.update([face(VASYA, 0.05)], 400);
    expect(photos).toEqual([VASYA, VASYA, VASYA]);
  });

  it("человека нет в списке — список не чаще раза в 15 с и не больше трёх раз; экран «ЛИЦА» открыт — не спрашиваем", () => {
    const { card, rowsAsks, allowRows } = model();
    allowRows(false);
    card.update([face(VASYA, 0.05)], 0);
    expect(rowsAsks()).toBe(0);
    allowRows(true);
    card.update([face(VASYA, 0.05)], 100);
    expect(rowsAsks()).toBe(1);
    card.takeList(list([row("6b2e0000")]), 500);
    card.update([face(VASYA, 0.05)], 1000);
    expect(rowsAsks()).toBe(1);
    for (let t = 1000; t <= 10 * FRONT_LIST_GAP_MS; t += 1000) {
      card.update([face(VASYA, 0.05)], t);
      card.takeList(list([row("6b2e0000")]), t + 1);
    }
    expect(rowsAsks()).toBe(FRONT_LIST_TRIES);
  });

  it("лицо пропало — карточка уходит через 3 с; «РАМКИ» выключили — сразу; другая комната — снимки закрыты", () => {
    const { card, shown } = model();
    const image = { width: 1, height: 1, close: vi.fn() } as unknown as ImageBitmap;
    card.update([face(VASYA, 0.05)], 0);
    card.setPhoto(VASYA, image, 10);
    card.tick(FRONT_LINGER_MS);
    expect(shown.at(-1)).not.toBeNull();
    card.tick(FRONT_LINGER_MS + 1);
    expect(shown.at(-1)).toBeNull();
    card.update([face(VASYA, 0.05)], 10_000);
    expect(shown.at(-1)).toMatchObject({ photo: image });
    card.hide();
    expect(shown.at(-1)).toBeNull();
    expect(card.view()).toBeNull();
    card.reset();
    expect((image as unknown as { close: ReturnType<typeof vi.fn> }).close).toHaveBeenCalledOnce();
  });

  it("снимков в памяти не больше восьми; снимок человека на карточке не вытесняется", () => {
    const { card } = model();
    const images = Array.from({ length: FRONT_PHOTOS_KEPT + 2 }, (_, i) => ({ width: 1, height: 1, close: vi.fn(), i }));
    card.update([face("aaaa0000-0000", 0.05)], 0);
    card.setPhoto("aaaa0000-0000", images[0] as unknown as ImageBitmap, 1);
    for (let i = 1; i < images.length; i += 1) card.setPhoto(`bbbb000${i}-0000`, images[i] as unknown as ImageBitmap, 1 + i);
    expect(images[0].close).not.toHaveBeenCalled(); // человек на карточке — самый старый снимок, но остаётся
    expect(images[1].close).toHaveBeenCalledOnce();
    expect(images[2].close).toHaveBeenCalledOnce();
    expect(images[3].close).not.toHaveBeenCalled();
    expect(card.view()?.photo).toBe(images[0]);
  });
});

describe("createFrontPersonCard", () => {
  const view: FrontPersonView = {
    personId: VASYA,
    role: "front",
    heading: "ПЕРЕД РОБОТОМ",
    title: "Вася",
    epithet: "«в очках»",
    details: "3 встречи",
    look: null,
    photo: null,
    photoPending: true
  };

  it("левый край видео, низ — на трети высоты (не в углу), 0,3 ширины, поверх рамок; на миниатюре плана — нет", () => {
    const card = createFrontPersonCard({ size: { width: 4.8, height: 2.7 } });
    expect(card.object.visible).toBe(false);
    card.show(view);
    expect(card.view()).toEqual({
      visible: true,
      personId: VASYA,
      heading: "ПЕРЕД РОБОТОМ",
      title: "Вася",
      epithet: "«в очках»",
      details: "3 встречи",
      look: null,
      photo: "ждём"
    });
    const cardW = 4.8 * FRONT_CARD_WIDTH_FRACTION;
    const box = new THREE.Box3().setFromObject(card.object);
    expect(box.min.x).toBeCloseTo(-2.4 + 0.05, 6);
    expect(FRONT_CARD_BOTTOM_FRACTION).toBe(0.3);
    expect(box.min.y).toBeCloseTo(-1.35 + 2.7 * FRONT_CARD_BOTTOM_FRACTION, 6);
    expect(box.max.x - box.min.x).toBeCloseTo(cardW, 6);
    expect(box.max.y - box.min.y).toBeCloseTo(cardW / FRONT_CARD_ASPECT, 6);
    expect(card.object.position.z).toBeGreaterThan(0.014);
    card.setSize(1.44, 0.81);
    expect(FRONT_CARD_MIN_SCREEN_W_M).toBeGreaterThan(1.44);
    expect(card.object.visible).toBe(false);
    card.setSize(4.8, 2.7);
    expect(card.object.visible).toBe(true);
    card.show(null);
    expect(card.view()).toMatchObject({ visible: false, personId: null, photo: null });
    card.dispose();
  });

  it("тот же человек вернулся после потери лица — холст не перерисовывается и не заливается заново (#5539)", () => {
    const card = createFrontPersonCard({ size: { width: 4.8, height: 2.7 } });
    const texture = (card.object.material as THREE.MeshBasicMaterial).map as THREE.Texture;
    const photo = { width: 256, height: 256 } as unknown as ImageBitmap;
    card.show({ ...view, photo, photoPending: false });
    const drawnOnce = texture.version;
    card.show(null);
    card.show({ ...view, photo, photoPending: false });
    expect(texture.version).toBe(drawnOnce);
    expect(card.object.visible).toBe(true);
    card.show({ ...view, photo, photoPending: false, details: "4 встречи" });
    expect(texture.version).toBeGreaterThan(drawnOnce);
    const other = { width: 256, height: 256 } as unknown as ImageBitmap;
    const before = texture.version;
    card.show({ ...view, photo: other, photoPending: false, details: "4 встречи" });
    expect(texture.version).toBeGreaterThan(before);
    card.dispose();
  });

  it("материал — как у галочки «РАМКИ»: программа шейдера та же, карта с самого начала (#5805)", () => {
    const card = createFrontPersonCard({ size: { width: 4.8, height: 2.7 } });
    const overlay = createDetectionOverlay({ size: { width: 4.8, height: 2.7 } });
    const mine = card.object.material as THREE.MeshBasicMaterial;
    const toggle = overlay.toggle.material as THREE.MeshBasicMaterial;
    expect(mine.map).not.toBeNull();
    for (const key of ["transparent", "depthWrite", "toneMapped", "side", "vertexColors"] as const) {
      expect(mine[key]).toBe(toggle[key]);
    }
    expect(mine.map?.colorSpace).toBe(toggle.map?.colorSpace);
    card.dispose();
    overlay.dispose();
  });
});

describe("симулятор: лицо «Васи» с полным id", () => {
  it("снимок по полному id находит строку «Васи»; строка «сегодня» — по началу id", () => {
    expect(SIM_VASYA_PERSON_ID.startsWith("5a1f0000-")).toBe(true);
    expect(simFacePhoto(SIM_VASYA_PERSON_ID, 0)).toMatchObject({ ok: true, person_id: SIM_VASYA_PERSON_ID, name: "Вася" });
    expect(simFacePhoto("5a1f0000", 0)).toMatchObject({ ok: true });
    expect(simFacePhoto("5a1f00000", 0)).toMatchObject({ ok: false, reason: "person_not_found" });
    const people = (simFaceList("today", Date.now()).people as Array<{ id: string; name: string | null }>).map((p) => row(p.id, { name: p.name }));
    expect(rowForPerson(people, SIM_VASYA_PERSON_ID)?.name).toBe("Вася");
  });
});

describe("пульт ?desk=1: карточка на цветной камере", () => {
  it("показывает имя, кличку и встречи; на «Потолке» карточки нет", () => {
    const context = new Proxy({ measureText: () => ({ width: 10 }), drawImage: vi.fn() }, {
      get: (target, key) => Reflect.get(target, key) ?? (() => {})
    });
    vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockImplementation(
      (() => context) as unknown as typeof HTMLCanvasElement.prototype.getContext
    );
    document.body.innerHTML = '<div id="hud"><span id="status"></span></div>';
    const state = { connected: true, floor: "my", stop: false, blocked: false, mic: false, wake: false };
    const desk = createDesk({ canvas: document.createElement("canvas") }, {
      state: () => state, drive: vi.fn(() => true), release: vi.fn(), floor: vi.fn(), microphone: async () => {},
      wake: vi.fn(), talk: () => true
    });
    const card = document.getElementById("d-front")!;
    expect(card.hidden).toBe(true);
    const photo = { width: 256, height: 256 } as unknown as ImageBitmap;
    desk.frontPerson.show({
      personId: VASYA,
      role: "other",
      heading: "В КАДРЕ · НЕ АДРЕСАТ",
      title: "Вася",
      epithet: "«в очках»",
      details: "адресат — Пётр Сергеевич",
      look: "круглые очки, синий свитер",
      photo,
      photoPending: false
    });
    expect(card.hidden).toBe(false);
    expect(document.getElementById("d-front-heading")!.textContent).toBe("В КАДРЕ · НЕ АДРЕСАТ");
    expect(document.getElementById("d-front-heading")!.dataset.role).toBe("other");
    expect(document.getElementById("d-front-name")!.textContent).toBe("Вася");
    expect(document.getElementById("d-front-epithet")!.textContent).toBe("«в очках»");
    expect(document.getElementById("d-front-details")!.textContent).toBe("адресат — Пётр Сергеевич");
    // Приметы (#6256) — строкой под нижней, целиком — в подсказке.
    expect(document.getElementById("d-front-look")!.textContent).toBe("приметы: круглые очки, синий свитер");
    expect(document.getElementById("d-front-look")!.title).toBe("круглые очки, синий свитер");
    expect(context.drawImage).toHaveBeenCalledWith(photo, 0, 0, 256, 256, 0, 0, 144, 144);
    (document.getElementById("d-cam-1") as HTMLButtonElement).click();
    expect(card.hidden).toBe(true);
    (document.getElementById("d-cam-0") as HTMLButtonElement).click();
    expect(card.hidden).toBe(false);
    desk.frontPerson.show(null);
    expect(card.hidden).toBe(true);
    desk.dispose();
    vi.restoreAllMocks();
  });
});

describe("проводка карточки в main.ts и сцене", () => {
  const main = readFileSync(join(here, "..", "src", "main.ts"), "utf-8");
  const bridge = readFileSync(join(here, "..", "src", "scene", "captain_bridge.ts"), "utf-8");

  it("кадр рамок — карточке, только пока «РАМКИ» включены; выключили — карточка уходит; такт — раз в секунду", () => {
    expect(main).toMatch(
      /bridge\.detections\.update\(detections, performance\.now\(\)\);\s*(\/\/[^\n]*\n\s*)*if \(bridge\.detections\.enabled\(\)\) frontPerson\.update\(detections, Date\.now\(\)\);/
    );
    expect(main).toMatch(/conn\?\.unsubscribe\("person_detections"\);\s*frontPerson\.hide\(\);/);
    expect(main).toMatch(/const subsTicker = setInterval\(\(\) => \{[^}]*\n\s*frontPerson\.tick\(Date\.now\(\)\);\n\s*\}, 1000\);/);
  });

  it("снимок и список — командами экрана «ЛИЦА»; свой ответ экрану не отдаётся; новый сеанс и комната — заново", () => {
    expect(main).toContain("facePhotos.requestFirst(personId);");
    expect(main).toContain(
      'askRows: () => !bridge.faces.isOpen() && sendCmd({ cmd: "face_list", ts_ms: Date.now(), filter: "today", offset: 0 }),'
    );
    expect(main).toContain("if (!frontPerson.takeList(faceList, Date.now())) bridge.faces.setList(faceList);");
    expect(main).toContain("const forCard = frontPerson.ownsPhoto(photo.personId);");
    expect(main).toContain("} else if (forCard) frontPerson.setPhoto(photo.personId, image, Date.now());");
    expect(main).toContain("(id) => (frontPerson.ownsPhoto(id) ? frontPerson.photoFailed(id) : bridge.faces.setPhoto(id, null))");
    expect(main).toMatch(/facePhotos\.reset\(\);\s*bridge\.faces\.retryPhotos\(\);\s*frontPerson\.connectionReset\(\);/);
    expect(main).toMatch(/frontPerson\.reset\(\);\s*resetObserve\(\);\s*applyHil\(null\);\s*linkStatus\.reset\(\);/);
    expect(main).toContain("frontPerson.noteRows(tarsFaces.people, Date.now());");
  });

  it("адресат задания — карточке раз в секунду, тем же тактом", () => {
    expect(main).toMatch(
      /frontPerson\.setAddressee\(bridge\.mind\.addressee\(\), Date\.now\(\)\);\s*frontPerson\.tick\(Date\.now\(\)\);\n\s*\}, 1000\);/
    );
  });

  it("сцена: карточка — дочерняя к видео и едет с ним в угол плана", () => {
    expect(bridge).toContain("mainScreen.mesh.add(frontPersonCard.object);");
    expect(bridge).toMatch(/depthOverlay\.setSize\(rect\.width, rect\.height\);\s*frontPersonCard\.setSize\(rect\.width, rect\.height\);/);
    expect(bridge).toContain("frontPerson: frontPersonCard,");
  });
});

const PETR = "7c3e0000-1111-4222-8333-444455556666";

describe("адресат и «в кадре» (запись шлема 18.12.2026: доклад Петру Сергеевичу, мимо прошёл Максим)", () => {
  it("одно имя: без регистра и «ё»; короткое — частью длинного", () => {
    expect(sameName("Пётр Сергеевич", "петр сергеевич")).toBe(true);
    expect(sameName("Пётр", "Пётр Сергеевич")).toBe(true);
    expect(sameName("Пётр Сергеевич", "Максим")).toBe(false);
    expect(sameName(null, "Максим")).toBe(false);
    expect(sameName("  ", "Максим")).toBe(false);
  });

  it("шапка по роли", () => {
    expect(frontHeading("front")).toBe("ПЕРЕД РОБОТОМ");
    expect(frontHeading("addressee")).toBe("АДРЕСАТ · ПЕРЕД РОБОТОМ");
    expect(frontHeading("other")).toBe("В КАДРЕ · НЕ АДРЕСАТ");
  });

  it("адресат в кадре — карточка его, даже если рядом лицо крупнее", () => {
    const tracker = new FrontPersonTracker();
    tracker.setAddressee("Пётр Сергеевич");
    const picked = tracker.update([face(MASHA, 0.2, "Максим"), face(PETR, 0.05, "Пётр Сергеевич")], 0);
    expect(picked?.personId).toBe(PETR);
    expect(tracker.role()).toBe("addressee");
  });

  it("адресат моргнул — держится до 1,5 с; дольше — карточка другого, шапка называет адресата", () => {
    const tracker = new FrontPersonTracker();
    tracker.setAddressee("Пётр Сергеевич");
    tracker.update([face(PETR, 0.05, "Пётр Сергеевич")], 0);
    expect(tracker.update([face(MASHA, 0.2, "Максим")], FRONT_ADDRESSEE_HOLD_MS)?.personId).toBe(PETR);
    expect(tracker.update([face(MASHA, 0.2, "Максим")], FRONT_ADDRESSEE_HOLD_MS + 1)?.personId).toBe(MASHA);
    expect(tracker.role()).toBe("other");
    expect(tracker.addresseeName()).toBe("Пётр Сергеевич");
  });

  it("адресата нет — как раньше: самый крупный, шапка «ПЕРЕД РОБОТОМ»", () => {
    const tracker = new FrontPersonTracker();
    expect(tracker.setAddressee("  ")).toBe(false);
    expect(tracker.update([face(MASHA, 0.2, "Максим"), face(PETR, 0.05, "Пётр Сергеевич")], 0)?.personId).toBe(MASHA);
    expect(tracker.role()).toBe("front");
  });

  it("модель: адресат сменился — шапка и нижняя строка перерисовываются сразу; тот же — без перерисовки", () => {
    const { card, shown } = model();
    card.update([face(MASHA, 0.2, "Максим")], 0);
    expect(shown.at(-1)).toMatchObject({ role: "front", heading: "ПЕРЕД РОБОТОМ", details: "узнал по лицу" });
    card.setAddressee("Пётр Сергеевич", 100);
    expect(shown.at(-1)).toMatchObject({
      personId: MASHA,
      role: "other",
      heading: "В КАДРЕ · НЕ АДРЕСАТ",
      details: "адресат — Пётр Сергеевич"
    });
    const redraws = shown.length;
    card.setAddressee("Пётр Сергеевич", 200);
    expect(shown).toHaveLength(redraws);
    card.update([face(MASHA, 0.2, "Максим"), face(PETR, 0.05, "Пётр Сергеевич")], 300);
    expect(shown.at(-1)).toMatchObject({
      personId: PETR,
      role: "addressee",
      heading: "АДРЕСАТ · ПЕРЕД РОБОТОМ",
      details: "узнал по лицу"
    });
    card.setAddressee(null, 400);
    expect(shown.at(-1)).toMatchObject({ personId: PETR, role: "front", heading: "ПЕРЕД РОБОТОМ" });
  });
});
