// Экран «ЛИЦА» на крыле ТАРС 2 (ADR-0135, #6033, #6051, #6103): разбор событий консоли, подписи, страницы всей базы,
// вкладка «КАНДИДАТЫ», склейка «ОБЪЕДИНИТЬ» и экран.

import { beforeAll, describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { createMindPanel } from "../src/scene/mind_panel";
import { createTaskDraftPanel } from "../src/scene/task_draft_panel";
import {
  FACES_CELL_TARGET_PREFIX,
  FACES_CLEAR_TARGET_ID,
  FACES_FILTER_TARGET_ID,
  FACES_MERGE_TARGET_ID,
  FACES_NAME_TARGET_ID,
  FACES_NEXT_TARGET_ID,
  FACES_NO_TARGET_ID,
  FACES_PREV_TARGET_ID,
  FACES_TOGGLE_TARGET_ID,
  FACES_YES_TARGET_ID,
  createFacesPanel,
  facesFilterButtonWords,
  nextFacesFilter
} from "../src/scene/faces_panel";
import {
  FACES_PER_PAGE,
  MERGE_MAX_SELECTED,
  appendFacePage,
  applyFaceMerge,
  faceCaption,
  facePageCount,
  facePages,
  faceReasonWords,
  facesOnPage,
  facesOnPages,
  mergePlan,
  parseFaceList,
  parseFaceMerge,
  parseFacePhoto,
  parseTarsFaceList,
  seenWords
} from "../src/state/faces";
import { resetSimFaces, simFaceList, simFaceMerge } from "../src/dev/sim_faces";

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
    expect(panel.view()).toMatchObject({ status: "ПОИСК «Вася»: 1 лицо", titles: ["Вася"] });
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
    expect(panel.view().status).toBe("ВСЯ БАЗА: 2 лица");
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
    expect(faceReasonWords("timeout")).toBe("служба лиц не ответила вовремя");
    expect(faceReasonWords("merge_failed")).toBe("объединение на роботе не удалось");
    expect(faceReasonWords("exhibition_mode")).toMatch(/режим выставки/);
    expect(faceReasonWords("что-то новое")).toBe("что-то новое");
  });
});

describe("createFacesPanel", () => {
  it("вкладка открывает экран и просит список; снимки — только для страницы и без уже пришедших", () => {
    const asked: string[][] = [];
    const requested: string[] = [];
    const panel = createFacesPanel({ size: SIZE });
    panel.bind({
      onRequest: (filter, offset) => requested.push(offset > 0 ? `${filter}@${offset}` : filter),
      onPage: (ids) => asked.push(ids)
    });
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
    expect(panel.view()).toMatchObject({ status: "СЕГОДНЯ: 8 лиц · стр. 1/2", page: 0, pageCount: 2 });
    expect(asked[0]).toEqual(["a1b2c300", "a1b2c303", "a1b2c304", "a1b2c305"]);
    expect(panel.next.visible).toBe(true);
    expect(panel.select(FACES_NEXT_TARGET_ID)).toBe(true);
    expect(panel.view().page).toBe(1);
    expect(asked[1]).toEqual(["a1b2c306", "a1b2c307"]);
    // «ВСЯ БАЗА ▸»: список заново, с первой страницы; дальше «КАНДИДАТЫ ▸», потом снова сегодня (#6103).
    expect(panel.select(FACES_FILTER_TARGET_ID)).toBe(true);
    expect(requested).toEqual(["today", "all"]);
    expect(panel.view()).toMatchObject({ status: "спрашиваю у робота…", page: 0 });
    panel.setList(parseFaceList(listEvent([row(1)], { filter: "all", total: 40 }))!);
    // Вся база — 40 лиц, а пришла одна строка: экран листает все 40 и сразу просит следующие.
    expect(panel.view().status).toBe("ВСЯ БАЗА: 40 лиц · стр. 1/7");
    expect(requested).toEqual(["today", "all", "all@1"]);
    expect(panel.select(FACES_FILTER_TARGET_ID)).toBe(true);
    expect(requested).toEqual(["today", "all", "all@1", "candidates"]);
    expect(panel.view()).toMatchObject({ filter: "candidates", status: "спрашиваю у робота…" });
    expect(panel.select(FACES_FILTER_TARGET_ID)).toBe(true);
    expect(requested).toEqual(["today", "all", "all@1", "candidates", "today"]);
    expect(panel.select(FACES_TOGGLE_TARGET_ID)).toBe(true);
    expect(panel.isOpen()).toBe(false);
    expect(panel.mesh.visible).toBe(false);
    expect(panel.filterButton.visible).toBe(false);
    expect(panel.select("mind:toggle")).toBe(false);
    panel.dispose();
  });

  it("новый сеанс консоли: недостающие снимки страницы на экране — снова; закрытый экран не спрашивает (#6119)", () => {
    const asked: string[][] = [];
    const panel = createFacesPanel({ size: SIZE, onPage: (ids) => asked.push(ids) });
    panel.retryPhotos();
    expect(asked).toEqual([]);
    panel.open();
    panel.setList(parseFaceList(listEvent([row(1), row(2), row(3)]))!);
    expect(asked).toEqual([["a1b2c301", "a1b2c302", "a1b2c303"]]);
    panel.setPhoto("a1b2c301", null);
    panel.retryPhotos();
    expect(asked[1]).toEqual(["a1b2c302", "a1b2c303"]);
    panel.close();
    panel.retryPhotos();
    expect(asked).toHaveLength(2);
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

  it("main: команды face_list / face_photo / face_merge, события в экран, черновик ТАРС закрывает лица", () => {
    expect(main).toContain('cmd: "face_list", ts_ms: Date.now(), filter, offset');
    expect(main).toContain('cmd: "face_photo"');
    expect(main).toContain('cmd: "face_merge", ts_ms: Date.now(), target_id: targetId, source_ids: sourceIds');
    expect(main).toContain(
      "bridge.faces.bind({ onRequest: requestFaces, onPage: requestFacePhotos, onMerge: requestFaceMerge })"
    );
    expect(main).toContain("bridge.faces.setList(faceList)");
    expect(main).toContain("bridge.faces.setMergeResult(faceMerge)");
    expect(main).toContain('bridge.wing.open("faces")');
    expect(main).toContain('bridge.wing.open("task")');
  });

  it("main: снимки через очередь страницы на экране (#6119), новый сеанс — счёт заново и снимки снова", () => {
    expect(main).toContain("const facePhotos = new FacePhotoQueue();");
    expect(main).toContain("facePhotos.request(ids);");
    expect(main).toContain("facePhotos.done(photo.personId);");
    // Сбой связи — не «нет снимка»; снимок карточки «кто перед роботом» (#5767) она спросит снова сама.
    expect(main).toMatch(
      /if \(!photo\.ok && transientPhotoFailure\(photo\.reason\)\) \{\s*if \(forCard\) frontPerson\.photoFailed\(photo\.personId\);\s*return;\s*\}/
    );
    expect(main).toMatch(/facePhotos\.reset\(\);\s*\n\s*bridge\.faces\.retryPhotos\(\);/);
  });
});

// --- #6051: вся база страницами и склейка «ОБЪЕДИНИТЬ» (до #6103 — «ОДИН ЧЕЛОВЕК») ----------------------------------

function rows(count: number, from = 0, extra: (i: number) => Record<string, unknown> = () => ({})): Record<string, unknown>[] {
  return Array.from({ length: count }, (_, i) => row(from + i, extra(from + i)));
}

function ownerPage(all: Record<string, unknown>[], offset: number, filter = "all"): Record<string, unknown> {
  const people = all.slice(offset, offset + 30);
  return listEvent(people, { filter, total: all.length, offset });
}

describe("страницы всей базы (#6051)", () => {
  it("face_list несёт offset; следующая страница дописывается без повторов", () => {
    const first = parseFaceList(ownerPage(rows(42), 0))!;
    const second = parseFaceList(ownerPage(rows(42), 30))!;
    expect([first.offset, second.offset, second.people.length]).toEqual([0, 30, 12]);
    // Запись сместилась между запросами (её встретили снова): во второй странице она повторилась бы.
    const shifted = parseFaceList(listEvent([row(29), ...rows(12, 30)], { filter: "all", total: 42, offset: 30 }))!;
    const joined = appendFacePage(first, shifted);
    expect(joined.people.map((p) => p.id)).toEqual(rows(42).map((r) => r.id));
    expect(joined.total).toBe(42);
  });

  it("экран листает все 42 и просит следующие 30 за страницу до конца загруженного", () => {
    const requested: string[] = [];
    const all = rows(42);
    const panel = createFacesPanel({ size: SIZE, onRequest: (f, o) => requested.push(`${f}@${o}`) });
    panel.open();
    panel.select(FACES_FILTER_TARGET_ID);
    expect(requested).toEqual(["today@0", "all@0"]);
    panel.setList(parseFaceList(ownerPage(all, 0))!);
    expect(panel.view()).toMatchObject({ pageCount: 7, status: "ВСЯ БАЗА: 42 лица · стр. 1/7" });
    expect(panel.prev.visible && panel.next.visible).toBe(true);
    for (let i = 0; i < 3; i += 1) panel.select(FACES_NEXT_TARGET_ID);
    expect(requested).toEqual(["today@0", "all@0"]);
    panel.select(FACES_NEXT_TARGET_ID); // стр. 5: строки 24–29, следующей странице нужны 30–35
    expect(requested).toEqual(["today@0", "all@0", "all@30"]);
    panel.select(FACES_NEXT_TARGET_ID);
    expect(requested).toHaveLength(3); // уже ждём — второй раз не просим
    expect(panel.view().titles).toEqual([]); // стр. 6 ещё не пришла
    panel.setList(parseFaceList(ownerPage(all, 30))!);
    expect(panel.view()).toMatchObject({ page: 5, titles: rows(6, 30).map((r) => `незнакомец ${r.id}`) });
    panel.select(FACES_NEXT_TARGET_ID);
    panel.select(FACES_NEXT_TARGET_ID);
    expect(panel.view().page).toBe(0); // после последней — в начало
    panel.select(FACES_PREV_TARGET_ID);
    expect(panel.view().page).toBe(6); // назад с первой — на последнюю
    expect(requested).toHaveLength(3);
    panel.dispose();
  });

  it("чужая страница (сменили фильтр) — мимо; старая служба без страниц — честно и без потери показанных", () => {
    const requested: string[] = [];
    const all = rows(42);
    const panel = createFacesPanel({ size: SIZE, onRequest: (f, o) => requested.push(`${f}@${o}`) });
    panel.present(parseFaceList(ownerPage(all, 0))!);
    for (let i = 0; i < 4; i += 1) panel.select(FACES_NEXT_TARGET_ID);
    expect(requested).toEqual(["all@30"]);
    panel.setList(parseFaceList(listEvent(rows(5, 100), { filter: "all", total: 42, offset: 60 }))!);
    expect(panel.view().pageCount).toBe(7);
    // Служба лиц до #6051 отвечает на «all@30» отказом bad_filter.
    panel.setList(parseFaceList({ type: "face_list", ok: false, reason: "bad_filter", filter: "all", people: [], offset: 30 })!);
    expect(panel.view()).toMatchObject({ pageCount: 5, page: 4 });
    expect(panel.view().hint).toBe("дальше не листается: служба лиц на роботе ещё без страниц");
    expect(panel.view().titles).toHaveLength(6);
    panel.select(FACES_NEXT_TARGET_ID);
    expect(panel.view().page).toBe(0);
    expect(requested).toEqual(["all@30"]);
    panel.dispose();
  });

  it("страница не пришла из-за связи — следующее листание спрашивает снова, пустую страницу не пропускает", () => {
    const requested: string[] = [];
    const all = rows(42);
    const panel = createFacesPanel({ size: SIZE, onRequest: (f, o) => requested.push(`${f}@${o}`) });
    panel.present(parseFaceList(ownerPage(all, 0))!);
    for (let i = 0; i < 5; i += 1) panel.select(FACES_NEXT_TARGET_ID);
    expect(requested).toEqual(["all@30"]);
    panel.setList(parseFaceList({ type: "face_list", ok: false, reason: "timeout", filter: "all", people: [], offset: 30 })!);
    expect(panel.view()).toMatchObject({ page: 5, pageCount: 7 });
    expect(panel.view().hint).toBe("дальше не листается: служба лиц не ответила вовремя — листни ещё раз");
    panel.select(FACES_NEXT_TARGET_ID);
    expect(panel.view().page).toBe(5);
    expect(requested).toEqual(["all@30", "all@30"]);
    panel.setList(parseFaceList(ownerPage(all, 30))!);
    expect(panel.view().titles).toHaveLength(6);
    panel.dispose();
  });
});

describe("склейка «ОБЪЕДИНИТЬ» (#6051, #6103)", () => {
  const people = parseFaceList(
    listEvent([
      row(1, { name: "Литвин", encounters: 1 }),
      row(2, { epithet: "Тёмный капюшон", encounters: 7 }),
      row(3, { name: "Тёмный силуэт", encounters: 4 }),
      row(4, { encounters: 9 }),
      row(5, { name: "литвин", encounters: 3 })
    ])
  )!.people;
  const [litvin, hood, silhouette, stranger, litvinLower] = people;

  it("цель — запись с именем (чаще встречали); имён нет — запись с наибольшим числом встреч", () => {
    expect(mergePlan([litvin])).toBeNull();
    expect(mergePlan([hood, litvin])).toEqual({
      targetId: litvin.id,
      sourceIds: [hood.id],
      name: "Литвин",
      names: ["Литвин"]
    });
    expect(mergePlan([hood, stranger])).toMatchObject({ targetId: stranger.id, sourceIds: [hood.id], name: null, names: [] });
    // «Литвин» и «литвин» — одно имя; цель — тот, кого встречали чаще.
    expect(mergePlan([litvin, litvinLower, hood])).toMatchObject({ targetId: litvinLower.id, names: ["литвин"] });
    const both = mergePlan([litvin, silhouette, hood])!;
    expect(both).toMatchObject({ targetId: silhouette.id, name: "Тёмный силуэт", names: ["Тёмный силуэт", "Литвин"] });
    expect(mergePlan([litvin, silhouette, hood], "Литвин")).toMatchObject({
      targetId: litvin.id,
      sourceIds: [silhouette.id, hood.id],
      name: "Литвин"
    });
  });

  it("face_merge разбирается; список после склейки — без влитых, встречи сложены, имя от владельца", () => {
    const result = parseFaceMerge({
      type: "face_merge",
      ok: true,
      target_id: litvin.id,
      merged: 1,
      name: "Литвин",
      merged_ids: [hood.id]
    })!;
    expect(result).toEqual({ ok: true, reason: null, targetId: litvin.id, merged: 1, name: "Литвин", mergedIds: [hood.id] });
    expect(parseFaceMerge({ type: "face_merge", ok: false, reason: "merge_failed" })).toBeNull();
    const list = parseFaceList(listEvent(people.map((p) => row(Number(p.id.slice(-2)), {
      name: p.name, epithet: p.epithet, encounters: p.encounters
    }))))!;
    const after = applyFaceMerge(list, result, mergePlan([hood, litvin]));
    expect(after.people.map((p) => p.id)).toEqual([litvin.id, silhouette.id, stranger.id, litvinLower.id]);
    expect(after.people[0]).toMatchObject({ name: "Литвин", encounters: 8 });
    expect(after.total).toBe(4);
  });

  it("отметка лучом, «ОБЪЕДИНИТЬ», вопрос: «НЕТ» на месте кнопки, «ДА» — слева; ответ владельца — на экране", () => {
    const merges: Array<[string, string[]]> = [];
    const panel = createFacesPanel({ size: SIZE, onMerge: (target, sources) => merges.push([target, sources]) });
    panel.open();
    panel.setList(parseFaceList(listEvent([
      row(1, { name: "Литвин", encounters: 1 }),
      row(2, { epithet: "Тёмный капюшон", encounters: 7 }),
      row(3, { name: "Тёмный силуэт", encounters: 4 })
    ]))!);
    expect(panel.cells.map((c) => c.visible)).toEqual([true, true, true, false, false, false]);
    expect(panel.view().hint).toMatch(/луч на лицо/);
    expect(panel.mergeButton.visible).toBe(false);
    panel.select(`${FACES_CELL_TARGET_PREFIX}0`);
    expect(panel.clearButton.visible).toBe(true);
    expect(panel.mergeButton.visible).toBe(false);
    panel.select(`${FACES_CELL_TARGET_PREFIX}1`);
    expect(panel.view()).toMatchObject({ selected: ["a1b2c301", "a1b2c302"], status: "СЕГОДНЯ: 3 лица · ОТМЕЧЕНО 2" });
    expect(panel.mergeButton.visible).toBe(true);
    // Двойное нажатие «ОБЪЕДИНИТЬ» попадает в «НЕТ», а не в «ДА».
    expect(panel.noButton.position.toArray()).toEqual(panel.mergeButton.position.toArray());
    expect(panel.yesButton.position.toArray()).toEqual(panel.prev.position.toArray());
    expect(panel.yesButton.position.x).toBeLessThan(0);
    panel.select(FACES_MERGE_TARGET_ID);
    expect(panel.view()).toMatchObject({ confirming: true, status: "ОБЪЕДИНИТЬ?" });
    expect(panel.view().plan).toMatchObject({ targetId: "a1b2c301", sourceIds: ["a1b2c302"], name: "Литвин" });
    expect([panel.yesButton.visible, panel.noButton.visible, panel.nameButton.visible]).toEqual([true, true, false]);
    expect(panel.cells.every((c) => !c.visible) && !panel.mergeButton.visible && !panel.filterButton.visible).toBe(true);
    panel.select(FACES_NO_TARGET_ID);
    expect(panel.view()).toMatchObject({ confirming: false, selected: ["a1b2c301", "a1b2c302"] });
    panel.select(FACES_MERGE_TARGET_ID);
    panel.select(FACES_YES_TARGET_ID);
    expect(merges).toEqual([["a1b2c301", ["a1b2c302"]]]);
    expect(panel.view().status).toBe("ОБЪЕДИНЯЮ…");
    expect([panel.yesButton.visible, panel.noButton.visible]).toEqual([false, false]);
    panel.select(FACES_YES_TARGET_ID);
    expect(merges).toHaveLength(1); // второй раз не отправить
    panel.setMergeResult(parseFaceMerge({
      type: "face_merge", ok: true, target_id: "a1b2c301", merged: 1, name: "Литвин", merged_ids: ["a1b2c302"]
    })!);
    expect(panel.view()).toMatchObject({ confirming: false, selected: [], status: "ОБЪЕДИНЕНО: 2 → Литвин" });
    expect(panel.view().titles).toEqual(["Литвин", "Тёмный силуэт"]);
    panel.dispose();
  });

  it("разные имена — «ИМЯ ▸» выбирает, какое оставить; отказ владельца — словами, отметки остаются", () => {
    const merges: Array<[string, string[]]> = [];
    const panel = createFacesPanel({ size: SIZE, onMerge: (target, sources) => merges.push([target, sources]) });
    panel.open();
    panel.setList(parseFaceList(listEvent([
      row(1, { name: "Литвин", encounters: 1 }),
      row(3, { name: "Тёмный силуэт", encounters: 4 })
    ]))!);
    panel.select(`${FACES_CELL_TARGET_PREFIX}0`);
    panel.select(`${FACES_CELL_TARGET_PREFIX}1`);
    panel.select(FACES_MERGE_TARGET_ID);
    expect(panel.nameButton.visible).toBe(true);
    expect(panel.view().plan).toMatchObject({ targetId: "a1b2c303", name: "Тёмный силуэт" });
    panel.select(FACES_NAME_TARGET_ID);
    expect(panel.view().plan).toMatchObject({ targetId: "a1b2c301", sourceIds: ["a1b2c303"], name: "Литвин" });
    panel.select(FACES_YES_TARGET_ID);
    panel.setMergeResult(parseFaceMerge({ type: "face_merge", ok: false, reason: "merge_failed", target_id: "a1b2c301" })!);
    expect(panel.view()).toMatchObject({
      confirming: false,
      selected: ["a1b2c301", "a1b2c303"],
      status: "НЕ ОБЪЕДИНИЛ: объединение на роботе не удалось"
    });
    panel.dispose();
  });

  it("нет ответа вовремя — список заново, отметки сняты; больше 13 не отметить; закрыли экран — отметки сняты", () => {
    const requested: string[] = [];
    const panel = createFacesPanel({ size: SIZE, onRequest: (f, o) => requested.push(`${f}@${o}`) });
    panel.open();
    panel.setList(parseFaceList(listEvent(rows(6)))!);
    panel.select(`${FACES_CELL_TARGET_PREFIX}0`);
    panel.select(`${FACES_CELL_TARGET_PREFIX}1`);
    panel.select(FACES_MERGE_TARGET_ID);
    panel.select(FACES_YES_TARGET_ID);
    panel.setMergeResult(parseFaceMerge({ type: "face_merge", ok: false, reason: "timeout", target_id: panel.view().plan!.targetId })!);
    expect(requested).toEqual(["today@0", "today@0"]);
    expect(panel.view()).toMatchObject({ selected: [], status: "служба лиц не ответила вовремя — список обновлён, проверь" });
    const many = parseFaceList(listEvent(rows(30), { filter: "all" }))!;
    panel.setList(many);
    for (let page = 0; page < 3; page += 1) {
      for (let cell = 0; cell < FACES_PER_PAGE; cell += 1) panel.select(`${FACES_CELL_TARGET_PREFIX}${cell}`);
      panel.select(FACES_NEXT_TARGET_ID);
    }
    expect(panel.view().selected).toHaveLength(MERGE_MAX_SELECTED);
    expect(panel.view().status).toBe(`за раз — не больше ${MERGE_MAX_SELECTED}`);
    panel.select(FACES_CLEAR_TARGET_ID);
    expect(panel.view().selected).toEqual([]);
    panel.select(`${FACES_CELL_TARGET_PREFIX}0`);
    panel.close();
    panel.open();
    expect(panel.view().selected).toEqual([]);
    panel.dispose();
  });
});

describe("симулятор лиц (#6051)", () => {
  it("вся база — 42 лица страницами по 30; склейка убирает влитых и складывает встречи", () => {
    resetSimFaces();
    const first = simFaceList("all", NOW, 0);
    const second = simFaceList("all", NOW, 30);
    expect([first.total, (first.people as unknown[]).length, (second.people as unknown[]).length, second.offset]).toEqual([
      42, 30, 12, 30
    ]);
    expect((simFaceList("today", NOW).people as unknown[]).length).toBe(8);
    const merged = simFaceMerge("5a1f0000", ["6b2e0003"], NOW);
    expect(merged).toMatchObject({ ok: true, merged: 1, name: "Вася", merged_ids: ["6b2e0003"] });
    expect(simFaceList("all", NOW).total).toBe(41);
    expect(simFaceMerge("5a1f0000", ["6b2e0003"], NOW)).toMatchObject({ ok: false, reason: "bad_ids" });
    resetSimFaces();
  });
});

// --- #6103: вкладка «КАНДИДАТЫ» — группы похожих лиц по всей базе -------------------------------------------------

describe("вкладка «КАНДИДАТЫ» (#6103)", () => {
  function candidate(index: number, group: number, similarity: number, extra: Record<string, unknown> = {}) {
    return row(index, { group, similarity, ...extra });
  }

  it("face_list кандидатов: группа, сходство, тёзка; мусор в полях — как у обычной строки", () => {
    const list = parseFaceList(
      listEvent(
        [
          candidate(1, 1, 0.871, { name: "Вася", encounters: 3, same_name: true }),
          candidate(2, 1, 0.871, { name: "Вася", same_name: true }),
          row(3, { group: 0, similarity: 1.7 }),
          row(4, { group: 2.5, similarity: Number.NaN })
        ],
        { filter: "candidates", groups: 1 }
      )
    )!;
    expect(list).toMatchObject({ filter: "candidates", groups: 1 });
    expect(list.people[0]).toMatchObject({ group: 1, similarity: 0.871, sameName: true });
    expect(list.people[2]).toMatchObject({ group: null, similarity: 1, sameName: false });
    expect(list.people[3]).toMatchObject({ group: null, similarity: null });
    expect(parseFaceList(listEvent([row(1)]))).toMatchObject({
      groups: null,
      people: [{ group: null, similarity: null, sameName: false }]
    });
    expect(faceCaption(list.people[0], NOW)).toEqual({ title: "Вася", detail: "87 % · 3 встречи · тёзка" });
    expect(faceCaption({ ...list.people[1], similarity: null, sameName: false }, NOW).detail).toBe("1 встреча");
  });

  it("вкладки по кругу одной кнопкой: сегодня → вся база → кандидаты → сегодня", () => {
    expect(nextFacesFilter("today")).toBe("all");
    expect(nextFacesFilter("all")).toBe("candidates");
    expect(nextFacesFilter("candidates")).toBe("today");
    expect(nextFacesFilter("unnamed")).toBe("today");
    expect((["today", "all", "candidates", "unnamed"] as const).map((f) => facesFilterButtonWords(f))).toEqual([
      "ВСЯ БАЗА ▸",
      "КАНДИДАТЫ ▸",
      "◂ СЕГОДНЯ",
      "◂ СЕГОДНЯ"
    ]);
  });

  it("экран: группы и лица в строке состояния, сходство и тёзка в подписи; пусто — честно", () => {
    const requested: string[] = [];
    const panel = createFacesPanel({ size: SIZE, onRequest: (f, o) => requested.push(`${f}@${o}`) });
    panel.present(
      parseFaceList(
        listEvent(
          [
            candidate(1, 1, 0.71, { name: "Вася", encounters: 4, same_name: true }),
            candidate(2, 1, 0.71, { name: "Вася", same_name: true }),
            candidate(3, 2, 0.64, { epithet: "в очках", encounters: 4 }),
            candidate(4, 2, 0.64),
            candidate(5, 2, 0.5)
          ],
          { filter: "candidates", groups: 2 }
        )
      )!
    );
    expect(panel.view()).toMatchObject({ filter: "candidates", status: "КАНДИДАТЫ: 2 группы, 5 лиц" });
    expect(panel.view().details[0]).toBe("71 % · 4 встречи · тёзка");
    expect(panel.view().details[4]).toBe("50 % · 1 встреча");
    expect(panel.view().hint).toBe(
      "номер на снимке — группа похожих, % — сходство; отметь записи одного человека и «ОБЪЕДИНИТЬ»"
    );
    expect(requested).toEqual([]);
    panel.setList(parseFaceList(listEvent([], { filter: "candidates", groups: 0 }))!);
    expect(panel.view().status).toBe("КАНДИДАТЫ: похожих лиц не нашёл");
    panel.dispose();
  });

  it("объединил кандидатов — группы спрашиваются заново, итог — в строке состояния", () => {
    const requested: string[] = [];
    const merges: Array<[string, string[]]> = [];
    const panel = createFacesPanel({
      size: SIZE,
      onRequest: (f, o) => requested.push(`${f}@${o}`),
      onMerge: (target, sources) => merges.push([target, sources])
    });
    panel.present(
      parseFaceList(
        listEvent(
          [
            candidate(1, 1, 0.71, { name: "Вася", encounters: 4, same_name: true }),
            candidate(2, 1, 0.71, { name: "Вася", same_name: true }),
            candidate(3, 2, 0.6),
            candidate(4, 2, 0.6)
          ],
          { filter: "candidates", groups: 2 }
        )
      )!
    );
    panel.select(`${FACES_CELL_TARGET_PREFIX}0`);
    panel.select(`${FACES_CELL_TARGET_PREFIX}1`);
    panel.select(FACES_MERGE_TARGET_ID);
    panel.select(FACES_YES_TARGET_ID);
    expect(merges).toEqual([["a1b2c301", ["a1b2c302"]]]);
    panel.setMergeResult(
      parseFaceMerge({ type: "face_merge", ok: true, target_id: "a1b2c301", merged: 1, name: "Вася", merged_ids: ["a1b2c302"] })!
    );
    expect(requested).toEqual(["candidates@0"]);
    expect(panel.view()).toMatchObject({ filter: "candidates", selected: [], status: "ОБЪЕДИНЕНО: 2 → Вася" });
    panel.dispose();
  });

  it("страницы кандидатов: группа не рвётся, не влезла — с новой страницы; больше страницы — подряд", () => {
    const sizes = [4, 4, 3, 3, 2, 2, 2, 8, 1];
    const rowsOf = (groupSizes: number[]) =>
      parseFaceList(
        listEvent(
          groupSizes.flatMap((size, g) => Array.from({ length: size }, (_, i) => candidate(g * 10 + i, g + 1, 0.5))),
          { filter: "candidates", groups: groupSizes.length }
        )
      )!.people;
    const people = rowsOf(sizes);
    const pages = facePages(people, people.length, true);
    expect(pages.starts).toEqual([0, 4, 8, 14, 20, 26]);
    expect(pages.count).toBe(6);
    expect(facesOnPages(people, pages, 2).map((p) => p.group)).toEqual([3, 3, 3, 4, 4, 4]);
    expect(facesOnPages(people, pages, 3).map((p) => p.group)).toEqual([5, 5, 6, 6, 7, 7]);
    // Группа из восьми: шесть на одной странице, остаток — со следующей группой.
    expect(facesOnPages(people, pages, 5).map((p) => p.group)).toEqual([8, 8, 9]);
    // Незагруженный хвост — по шесть; обычный список — как раньше, по шесть подряд.
    expect(facePages(people, people.length + 7, true).count).toBe(8);
    const plain = facePages(people, 42, false);
    expect(plain.starts).toEqual([0, 6, 12, 18, 24]);
    expect(plain.count).toBe(7);
    expect(facesOnPages(people, plain, 1)).toEqual(facesOnPage(people, 1));
    expect(facesOnPages(people, plain, 6)).toEqual([]);
  });

  it("экран кандидатов листает группами: на странице — все записи группы, «стр. 1/2»", () => {
    const panel = createFacesPanel({ size: SIZE });
    panel.present(
      parseFaceList(
        listEvent(
          [
            ...Array.from({ length: 4 }, (_, i) => candidate(10 + i, 1, 0.7)),
            ...Array.from({ length: 4 }, (_, i) => candidate(20 + i, 2, 0.6)),
            ...Array.from({ length: 2 }, (_, i) => candidate(30 + i, 3, 0.5))
          ],
          { filter: "candidates", groups: 3 }
        )
      )!
    );
    expect(panel.view()).toMatchObject({ pageCount: 2, status: "КАНДИДАТЫ: 3 группы, 10 лиц · стр. 1/2" });
    expect(panel.view().details).toHaveLength(4);
    expect(panel.cells.map((c) => c.visible)).toEqual([true, true, true, true, false, false]);
    panel.select(FACES_NEXT_TARGET_ID);
    expect(panel.view().details).toEqual([...Array(4).fill("60 % · 1 встреча"), ...Array(2).fill("50 % · 1 встреча")]);
    panel.dispose();
  });

  it("кандидатов подгружает сразу целиком (до 180 строк) — «стр. N/M» не уточняется на ходу", () => {
    const requested: string[] = [];
    const panel = createFacesPanel({ size: SIZE, onRequest: (f, o) => requested.push(`${f}@${o}`) });
    // Пары подряд: строки from…from+count-1, группа — по две строки.
    const pairs = (from: number, count: number) =>
      Array.from({ length: count }, (_, i) => candidate(from + i, Math.floor((from + i) / 2) + 1, 0.5));
    const chunk = (from: number, count: number, total: number) =>
      parseFaceList(listEvent(pairs(from, count), { filter: "candidates", groups: total / 2, total, offset: from }))!;
    panel.present(chunk(0, 30, 68));
    expect(requested).toEqual(["candidates@30"]);
    panel.setList(chunk(30, 30, 68));
    expect(requested).toEqual(["candidates@30", "candidates@60"]);
    panel.setList(chunk(60, 8, 68));
    expect(requested).toHaveLength(2);
    expect(panel.view()).toMatchObject({ page: 0, pageCount: 12, status: "КАНДИДАТЫ: 34 группы, 68 лиц · стр. 1/12" });
    // Больше 180 строк — сразу не тянет: дальше, как у остальных вкладок, по мере листания.
    requested.length = 0;
    panel.present(chunk(0, 30, 400));
    for (const from of [30, 60, 90, 120, 150]) panel.setList(chunk(from, 30, 400));
    expect(requested).toEqual(["candidates@30", "candidates@60", "candidates@90", "candidates@120", "candidates@150"]);
    panel.dispose();
  });

  it("симулятор: три группы, в группе первым — кого встречали чаще; объединённая группа пропадает", () => {
    resetSimFaces();
    const list = parseFaceList(simFaceList("candidates", NOW))!;
    expect(list).toMatchObject({ ok: true, filter: "candidates", groups: 3, total: 7 });
    expect(list.people.map((p) => p.group)).toEqual([1, 1, 2, 2, 3, 3, 3]);
    expect(list.people.slice(0, 2).map((p) => [p.id, p.sameName])).toEqual([
      ["6b2e0003", true],
      ["5a1f0000", true]
    ]);
    expect(simFaceMerge("6b2e0003", ["5a1f0000"], NOW)).toMatchObject({ ok: true, name: "Вася" });
    const after = parseFaceList(simFaceList("candidates", NOW))!;
    expect(after).toMatchObject({ groups: 2, total: 5 });
    expect(after.people[0]).toMatchObject({ id: "6b2e0007", epithet: "в очках", group: 1 });
    resetSimFaces();
  });
});
