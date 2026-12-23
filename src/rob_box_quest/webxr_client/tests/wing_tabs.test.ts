import { describe, expect, it, vi } from "vitest";
import { wingSelection, type WingAvailability } from "../src/scene/wing_tabs";

function setup() {
  let thinking = true;
  let task = false;
  let observed = false;
  let playing = false;
  const mind = { object: { visible: true }, setOpen: (on: boolean) => { thinking = on; }, isOpen: () => thinking };
  const metrics = { visible: false };
  const faces = { object: { visible: false }, open: vi.fn(), close: vi.fn() };
  const draft = { object: { visible: false }, view: () => task ? {} : null };
  const observe = { object: { visible: false }, available: () => observed };
  const code = { object: { visible: false }, available: () => playing };
  const painted: Array<[string, WingAvailability]> = [];
  const wing = wingSelection(mind, metrics, faces, draft, observe, code, (page, available) => {
    painted.push([page, available]);
  });
  const screens = {
    mind: mind.object, metrics, faces: faces.object, task: draft.object, observe: observe.object, code: code.object
  };
  /** Имена видимых экранов крыла: всегда ровно один. */
  const visible = () => Object.entries(screens).filter(([, screen]) => screen.visible).map(([name]) => name);
  return {
    wing, mind, faces, visible, painted,
    task: (v: boolean) => { task = v; },
    observed: (v: boolean) => { observed = v; },
    playing: (v: boolean) => { playing = v; }
  };
}

describe("одно окно правого крыла", () => {
  it("закрывает неактивные экраны целиком, не теряет черновик при листании", () => {
    const { wing, visible, faces, task } = setup();
    wing.open("task");
    expect(visible()).toEqual(["mind"]);
    wing.open("faces");
    expect(visible()).toEqual(["faces"]);
    expect(faces.open).toHaveBeenCalledOnce();
    task(true);
    wing.open("task");
    expect(faces.close).toHaveBeenCalledOnce();
    expect(visible()).toEqual(["task"]);
    wing.open("metrics");
    expect(visible()).toEqual(["metrics"]);
    wing.open("task");
    expect(visible()).toEqual(["task"]);
    task(false);
    wing.sync();
    expect(visible()).toEqual(["mind"]);
  });
  it("возвращает ГОЛОВУ по таймеру графиков, не сбивает выбор ЛИЦА", () => {
    const { wing, visible, mind } = setup();
    wing.open("metrics");
    mind.setOpen(true);
    wing.sync();
    expect(visible()).toEqual(["mind"]);
    wing.open("faces");
    wing.sync();
    expect(visible()).toEqual(["faces"]);
  });
  it("«НАБЛЮДЕНИЕ» (#6158): до первого итога вкладка недоступна, с итогом — открывается и красится", () => {
    const { wing, visible, painted, observed } = setup();
    wing.open("observe");
    expect(wing.page()).toBe("mind");
    expect(painted.at(-1)).toEqual(["mind", { task: false, observe: false, code: false }]);
    observed(true);
    wing.sync();
    expect(painted.at(-1)).toEqual(["mind", { task: false, observe: true, code: false }]);
    wing.open("observe");
    expect(wing.page()).toBe("observe");
    expect(visible()).toEqual(["observe"]);
    const count = painted.length;
    wing.sync();
    expect(painted).toHaveLength(count); // ничего не поменялось — вкладки не перекрашиваются
    observed(false);
    wing.sync();
    expect(visible()).toEqual(["mind"]);
  });
  it("«КОД» (#6949): вкладка доступна, пока код звучит; смолк — крыло снова у «ГОЛОВЫ»", () => {
    const { wing, visible, painted, playing } = setup();
    wing.open("code");
    expect(visible()).toEqual(["mind"]);
    playing(true);
    wing.sync();
    expect(painted.at(-1)).toEqual(["mind", { task: false, observe: false, code: true }]);
    wing.open("code");
    expect(visible()).toEqual(["code"]);
    playing(false);
    wing.sync();
    expect(visible()).toEqual(["mind"]);
    expect(painted.at(-1)).toEqual(["mind", { task: false, observe: false, code: false }]);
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
  it("release без имени (робот поехал): уступает любая вкладка, открытая событием; чужая — только своей", () => {
    const { wing, observed, playing } = setup();
    observed(true);
    playing(true);
    for (const page of ["observe", "code"] as const) {
      wing.openAuto(page);
      expect(wing.page()).toBe(page);
      wing.release();
      expect(wing.page()).toBe("mind");
    }
    // Код доиграл, а на крыле — итог наблюдения: он остаётся.
    wing.openAuto("observe");
    wing.release("code");
    expect(wing.page()).toBe("observe");
    // Выбранную оператором вкладку поездка не уводит.
    wing.open("code");
    wing.release();
    expect(wing.page()).toBe("code");
  });
  it("vacant (сет заиграл): свободно на «ГОЛОВЕ» и на открытом событием, занято — тем, что выбрал оператор", () => {
    const { wing, task } = setup();
    expect(wing.vacant()).toBe(true);
    wing.open("metrics");
    expect(wing.vacant()).toBe(false);
    task(true);
    wing.open("task"); // вопрос «Отправляю?» ждёт глаз оператора
    expect(wing.vacant()).toBe(false);
    wing.openAuto("task"); // «Отправил»: читать дальше нечего
    expect(wing.vacant()).toBe(true);
    wing.release();
    expect(wing.page()).toBe("mind");
  });
});
