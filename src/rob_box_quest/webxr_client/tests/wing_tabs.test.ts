import { describe, expect, it, vi } from "vitest";
import { wingSelection } from "../src/scene/wing_tabs";

function setup() {
  let thinking = true;
  let task = false;
  let observed = false;
  const mind = { object: { visible: true }, setOpen: (on: boolean) => { thinking = on; }, isOpen: () => thinking };
  const metrics = { visible: false };
  const faces = { object: { visible: false }, open: vi.fn(), close: vi.fn() };
  const draft = { object: { visible: false }, view: () => task ? {} : null };
  const observe = { object: { visible: false }, available: () => observed };
  const painted: Array<[string, { task: boolean; observe: boolean }]> = [];
  const wing = wingSelection(mind, metrics, faces, draft, observe, (page, available) => painted.push([page, available]));
  const visible = () => [mind.object, metrics, faces.object, draft.object, observe.object].map(x => x.visible);
  return {
    wing, mind, faces, visible, painted,
    task: (v: boolean) => { task = v; },
    observed: (v: boolean) => { observed = v; }
  };
}

describe("одно окно правого крыла", () => {
  it("закрывает неактивные экраны целиком, не теряет черновик при листании", () => {
    const { wing, visible, faces, task } = setup();
    wing.open("task");
    expect(visible()).toEqual([true, false, false, false, false]);
    wing.open("faces");
    expect(visible()).toEqual([false, false, true, false, false]);
    expect(faces.open).toHaveBeenCalledOnce();
    task(true);
    wing.open("task");
    expect(faces.close).toHaveBeenCalledOnce();
    expect(visible()).toEqual([false, false, false, true, false]);
    wing.open("metrics");
    expect(visible()).toEqual([false, true, false, false, false]);
    wing.open("task");
    expect(visible()).toEqual([false, false, false, true, false]);
    task(false);
    wing.sync();
    expect(visible()).toEqual([true, false, false, false, false]);
  });
  it("возвращает ГОЛОВУ по таймеру графиков, не сбивает выбор ЛИЦА", () => {
    const { wing, visible, mind } = setup();
    wing.open("metrics");
    mind.setOpen(true);
    wing.sync();
    expect(visible()).toEqual([true, false, false, false, false]);
    wing.open("faces");
    wing.sync();
    expect(visible()).toEqual([false, false, true, false, false]);
  });
  it("«НАБЛЮДЕНИЕ» (#6158): до первого итога вкладка недоступна, с итогом — открывается и красится", () => {
    const { wing, visible, painted, observed } = setup();
    wing.open("observe");
    expect(wing.page()).toBe("mind");
    expect(painted.at(-1)).toEqual(["mind", { task: false, observe: false }]);
    observed(true);
    wing.sync();
    expect(painted.at(-1)).toEqual(["mind", { task: false, observe: true }]);
    wing.open("observe");
    expect(wing.page()).toBe("observe");
    expect(visible()).toEqual([false, false, false, false, true]);
    const count = painted.length;
    wing.sync();
    expect(painted).toHaveLength(count); // ничего не поменялось — вкладки не перекрашиваются
    observed(false);
    wing.sync();
    expect(visible()).toEqual([true, false, false, false, false]);
  });
  it("открытое итогом «НАБЛЮДЕНИЕ» уступает «ГОЛОВЕ» по release; выбранное оператором — нет (стенд 18.12.2026)", () => {
    const { wing, observed } = setup();
    observed(true);
    wing.openAuto("observe");
    expect(wing.page()).toBe("observe");
    wing.release("observe");
    expect(wing.page()).toBe("mind");
    // Оператор сам открыл вкладку (или открыл её заново поверх открытой итогом) — остаётся.
    wing.openAuto("observe");
    wing.open("observe");
    wing.release("observe");
    expect(wing.page()).toBe("observe");
    // Открыта итогом, оператор ушёл на «ЛИЦА» — release не трогает его выбор.
    wing.open("mind");
    wing.openAuto("observe");
    wing.open("faces");
    wing.release("observe");
    expect(wing.page()).toBe("faces");
    // Вкладка недоступна — openAuto ничего не открывает и release ничего не возвращает.
    observed(false);
    wing.open("mind");
    wing.openAuto("observe");
    expect(wing.page()).toBe("mind");
  });
});
