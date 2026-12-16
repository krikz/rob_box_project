// Экран «ЛИЦА» на крыле ТАРС 2 (ADR-0135, #6033): разбор событий консоли, подписи, страницы и экран.

import { beforeAll, describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { createMindPanel } from "../src/scene/mind_panel";
import { createTaskDraftPanel } from "../src/scene/task_draft_panel";
import {
  FACES_FILTER_TARGET_ID,
  FACES_NEXT_TARGET_ID,
  FACES_TOGGLE_TARGET_ID,
  createFacesPanel
} from "../src/scene/faces_panel";
import {
  FACES_PER_PAGE,
  faceCaption,
  facePageCount,
  faceReasonWords,
  facesOnPage,
  parseFaceList,
  parseFacePhoto,
  parseTarsFaceList,
  seenWords
} from "../src/state/faces";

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

const SIZE = { width: 4.8, height: 2.7 };
const NOW = new Date(2026, 11, 16, 20, 30).getTime();

function row(index: number, extra: Record<string, unknown> = {}): Record<string, unknown> {
  return {
    id: `a1b2c3${String(index).padStart(2, "0")}`,
    name: null,
    epithet: null,
    last_encounter_ts: new Date(2026, 11, 16, 18, index).getTime() / 1000,
    encounters: 1,
    has_snapshot: true,
    ...extra
  };
}

function listEvent(rows: Record<string, unknown>[], extra: Record<string, unknown> = {}): Record<string, unknown> {
  return { type: "face_list", ok: true, filter: "today", people: rows, total: rows.length, shown: rows.length, ...extra };
}

describe("разбор событий консоли", () => {
  it("face_list: строки владельца, мусор отброшен, отказ с причиной", () => {
    const junk = 7 as unknown as Record<string, unknown>;
    const list = parseFaceList(listEvent([row(1, { name: "Вася", encounters: 3 }), { name: "без id" }, junk]));
    expect(list?.ok).toBe(true);
    expect(list?.people).toHaveLength(1);
    expect(list?.people[0]).toMatchObject({ id: "a1b2c301", name: "Вася", encounters: 3, hasSnapshot: true });
    expect(list?.people[0].lastSeenMs).toBe(new Date(2026, 11, 16, 18, 1).getTime());
    const refused = parseFaceList({ type: "face_list", ok: false, reason: "timeout", filter: "today", people: [] });
    expect(refused).toMatchObject({ ok: false, reason: "timeout", people: [] });
    expect(parseFaceList({ type: "voice_list" })).toBeNull();
  });

  it("face_photo: снимок или отказ; без id — не наше", () => {
    expect(parseFacePhoto({ type: "face_photo", ok: true, person_id: "a1b2c301", jpeg_b64: "/9j/" })).toEqual({
      personId: "a1b2c301",
      ok: true,
      reason: null,
      jpegB64: "/9j/"
    });
    expect(parseFacePhoto({ type: "face_photo", ok: true, person_id: "a1b2c301" })?.ok).toBe(false);
    expect(parseFacePhoto({ type: "face_photo", ok: false, reason: "no_snapshot" })).toBeNull();
  });
});

describe("лица из хода ТАРС (people_list, ядро #6038)", () => {
  it("итог хода с people_list done — список для экрана; отказ и чужие тулы — нет", () => {
    const done = {
      type: "avatar_command_result",
      ok: true,
      tool_calls: [
        { name: "get_robot_status", status: "done" },
        { name: "people_list", status: "done", filter: "all", people: [row(1, { name: "Кирилл", encounters: 9 })], total: 12, shown: 1 }
      ]
    };
    expect(parseTarsFaceList(done)).toMatchObject({ ok: true, filter: "all", total: 12, people: [{ id: "a1b2c301", name: "Кирилл" }] });
    const refused = { ...done, tool_calls: [{ name: "people_list", status: "rejected", reason: "owner_unavailable" }] };
    expect(parseTarsFaceList(refused)).toBeNull();
    expect(parseTarsFaceList({ type: "avatar_command_result", tool_calls: [{ name: "personality_task" }] })).toBeNull();
    expect(parseTarsFaceList({ type: "face_list" })).toBeNull();
  });

  it("поиск ТАРС по имени (ядро #6041): «ПОИСК «Вася»» и найденные", () => {
    const search = {
      type: "avatar_command_result",
      tool_calls: [{ name: "people_list", status: "done", filter: "name", query: "Вася", people: [row(1, { name: "Вася" })], total: 1 }]
    };
    const list = parseTarsFaceList(search)!;
    expect(list).toMatchObject({ filter: "name", query: "Вася" });
    const panel = createFacesPanel({ size: SIZE });
    panel.present(list);
    expect(panel.view()).toMatchObject({ status: "ПОИСК «Вася»: 1 лиц", titles: ["Вася"] });
    panel.present({ ...list, people: [], total: 0 });
    expect(panel.view().status).toBe("ПОИСК «Вася»: никого");
    panel.dispose();
  });

  it("экран открывается со списком ТАРС, без запроса консоли; снимки страницы — да", () => {
    const requested: string[] = [];
    const asked: string[][] = [];
    const panel = createFacesPanel({ size: SIZE, onRequest: (f) => requested.push(f), onPage: (ids) => asked.push(ids) });
    panel.present(parseFaceList(listEvent([row(1), row(2)], { filter: "all" }))!);
    expect(panel.isOpen()).toBe(true);
    expect(requested).toEqual([]);
    expect(asked).toEqual([["a1b2c301", "a1b2c302"]]);
    expect(panel.view().status).toBe("ВСЯ БАЗА: 2 лиц");
    panel.dispose();
  });
});

describe("подписи и страницы", () => {
  it("имя, прозвище или «незнакомец»; встреча / встречи / встреч; когда — по часам шлема", () => {
    const [named, nick, stranger] = parseFaceList(
      listEvent([row(1, { name: "Вася", encounters: 1 }), row(2, { epithet: "в очках", encounters: 3 }), row(3, { encounters: 11 })])
    )!.people;
    expect(faceCaption(named, NOW)).toEqual({ title: "Вася", detail: "1 встреча · сегодня 18:01" });
    expect(faceCaption(nick, NOW)).toEqual({ title: "«в очках»", detail: "3 встречи · сегодня 18:02" });
    expect(faceCaption(stranger, NOW)).toEqual({ title: "незнакомец a1b2c303", detail: "11 встреч · сегодня 18:03" });
    expect(seenWords(new Date(2026, 11, 15, 9, 5).getTime(), NOW)).toBe("вчера 09:05");
    expect(seenWords(new Date(2026, 11, 14, 18, 41).getTime(), NOW)).toBe("14.12 18:41");
    expect(seenWords(null, NOW)).toBe("когда — неизвестно");
  });

  it("по шесть лиц на страницу; пустой список — одна страница", () => {
    const people = parseFaceList(listEvent(Array.from({ length: 8 }, (_, i) => row(i))))!.people;
    expect(FACES_PER_PAGE).toBe(6);
    expect(facePageCount(people.length)).toBe(2);
    expect(facePageCount(0)).toBe(1);
    expect(facesOnPage(people, 1).map((p) => p.id)).toEqual(["a1b2c306", "a1b2c307"]);
  });

  it("причины словами оператора", () => {
    expect(faceReasonWords("timeout")).toBe("служба лиц не ответила за 8 с");
    expect(faceReasonWords("exhibition_mode")).toMatch(/режим выставки/);
    expect(faceReasonWords("что-то новое")).toBe("что-то новое");
  });
});

describe("createFacesPanel", () => {
  it("вкладка открывает экран и просит список; снимки — только для страницы и без уже пришедших", () => {
    const asked: string[][] = [];
    const requested: string[] = [];
    const panel = createFacesPanel({ size: SIZE });
    panel.bind({ onRequest: (filter) => requested.push(filter), onPage: (ids) => asked.push(ids) });
    expect(panel.mesh.visible).toBe(false);
    expect(panel.filterButton.visible).toBe(false);
    expect(panel.select(FACES_TOGGLE_TARGET_ID)).toBe(true);
    expect(panel.isOpen()).toBe(true);
    expect(panel.filterButton.visible).toBe(true);
    expect(requested).toEqual(["today"]);
    panel.showLoading();
    expect(panel.view().status).toBe("спрашиваю у робота…");
    panel.setPhoto("a1b2c301", null);
    panel.setList(parseFaceList(listEvent(Array.from({ length: 8 }, (_, i) => row(i, { has_snapshot: i !== 2 }))))!);
    expect(panel.view()).toMatchObject({ status: "СЕГОДНЯ: 8 лиц", page: 0, pageCount: 2 });
    expect(asked[0]).toEqual(["a1b2c300", "a1b2c303", "a1b2c304", "a1b2c305"]);
    expect(panel.next.visible).toBe(true);
    expect(panel.select(FACES_NEXT_TARGET_ID)).toBe(true);
    expect(panel.view().page).toBe(1);
    expect(asked[1]).toEqual(["a1b2c306", "a1b2c307"]);
    // «ВСЯ БАЗА ▸»: список заново, с первой страницы; ещё раз — снова сегодня.
    expect(panel.select(FACES_FILTER_TARGET_ID)).toBe(true);
    expect(requested).toEqual(["today", "all"]);
    expect(panel.view()).toMatchObject({ status: "спрашиваю у робота…", page: 0 });
    panel.setList(parseFaceList(listEvent([row(1)], { filter: "all", total: 40 }))!);
    expect(panel.view().status).toBe("ВСЯ БАЗА: 1 лиц (всего 40)");
    expect(panel.select(FACES_FILTER_TARGET_ID)).toBe(true);
    expect(requested).toEqual(["today", "all", "today"]);
    expect(panel.select(FACES_TOGGLE_TARGET_ID)).toBe(true);
    expect(panel.isOpen()).toBe(false);
    expect(panel.mesh.visible).toBe(false);
    expect(panel.filterButton.visible).toBe(false);
    expect(panel.select("mind:toggle")).toBe(false);
    panel.dispose();
  });

  it("отказ консоли — словами на экране, без снимков", () => {
    const asked: string[][] = [];
    const panel = createFacesPanel({ size: SIZE, onPage: (ids) => asked.push(ids) });
    panel.open();
    panel.setList(parseFaceList({ type: "face_list", ok: false, reason: "unavailable", filter: "today", people: [] })!);
    expect(panel.view().status).toBe("НЕТ СПИСКА: консоль не дошла до службы лиц");
    expect(asked).toEqual([]);
    panel.dispose();
  });

  it("ближе экрана задания и «ГОЛОВЫ»; вкладка справа вверху, не на вкладке «ГОЛОВЫ»", () => {
    const panel = createFacesPanel({ size: SIZE });
    const draft = createTaskDraftPanel({ size: SIZE });
    const mind = createMindPanel({ size: SIZE, tabSide: "left" });
    expect(panel.mesh.position.z).toBeGreaterThan(draft.tab.position.z);
    expect(panel.tab.position.z).toBeGreaterThan(panel.mesh.position.z);
    expect(panel.tab.position.x).toBeGreaterThan(0);
    expect(mind.tab.position.x).toBeLessThan(0);
    // «ВСЯ БАЗА ▸» лежит ровно поверх вкладки «ГОЛОВЫ» и ближе: луч не попадёт в неё сквозь открытый экран.
    expect(panel.filterButton.position.x).toBeCloseTo(mind.tab.position.x, 6);
    expect(panel.filterButton.position.y).toBeCloseTo(mind.tab.position.y, 6);
    expect(panel.filterButton.position.z).toBeGreaterThan(draft.tab.position.z);
    panel.dispose();
    draft.dispose();
  });
});

describe("проводка", () => {
  const here = dirname(fileURLToPath(import.meta.url));
  const main = readFileSync(join(here, "../src/main.ts"), "utf8");
  const bridge = readFileSync(join(here, "../src/scene/captain_bridge.ts"), "utf8");

  it("мостик создаёт экран, луч сначала спрашивает его, кадр тикает", () => {
    expect(bridge).toContain("createFacesPanel({ size: TARS_PANEL_SIZE })");
    expect(bridge.indexOf("facesPanel.select(id)")).toBeLessThan(bridge.indexOf("taskDraftPanel.select(id)"));
    expect(bridge).toContain("facesPanel.tick(now)");
    expect(bridge).toContain("liftOverFloor(facesPanel.object);");
  });

  it("main: команды face_list / face_photo, события в экран, черновик ТАРС закрывает лица", () => {
    expect(main).toContain('cmd: "face_list"');
    expect(main).toContain('cmd: "face_photo"');
    expect(main).toContain("bridge.faces.bind({ onRequest: requestFaces, onPage: requestFacePhotos })");
    expect(main).toContain("bridge.faces.setList(faceList)");
    expect(main).toContain("if (tarsFaces !== null) bridge.faces.present(tarsFaces);");
    expect(main).toMatch(/bridge\.taskDraft\.show\(taskDraft\);\s*\/\/[^\n]*\n\s*bridge\.faces\.close\(\);/);
  });
});
