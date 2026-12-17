import { describe, expect, it, vi } from "vitest";
import { wingSelection } from "../src/scene/wing_tabs";

function setup() {
  let thinking = true;
  let task = false;
  const mind = { object: { visible: true }, setOpen: (on: boolean) => { thinking = on; }, isOpen: () => thinking };
  const metrics = { visible: false };
  const faces = { object: { visible: false }, open: vi.fn(), close: vi.fn() };
  const draft = { object: { visible: false }, view: () => task ? {} : null };
  const wing = wingSelection(mind, metrics, faces, draft);
  const visible = () => [mind.object, metrics, faces.object, draft.object].map(x => x.visible);
  return { wing, mind, faces, visible, task: (v: boolean) => { task = v; } };
}

describe("одно окно правого крыла", () => {
  it("закрывает неактивные экраны целиком, не теряет черновик при листании", () => {
    const { wing, visible, faces, task } = setup();
    wing.open("task");
    expect(visible()).toEqual([true, false, false, false]);
    wing.open("faces");
    expect(visible()).toEqual([false, false, true, false]);
    expect(faces.open).toHaveBeenCalledOnce();
    task(true);
    wing.open("task");
    expect(faces.close).toHaveBeenCalledOnce();
    expect(visible()).toEqual([false, false, false, true]);
    wing.open("metrics");
    expect(visible()).toEqual([false, true, false, false]);
    wing.open("task");
    expect(visible()).toEqual([false, false, false, true]);
    task(false);
    wing.sync();
    expect(visible()).toEqual([true, false, false, false]);
  });
  it("возвращает ГОЛОВУ по таймеру графиков, не сбивает выбор ЛИЦА", () => {
    const { wing, visible, mind } = setup();
    wing.open("metrics");
    mind.setOpen(true);
    wing.sync();
    expect(visible()).toEqual([true, false, false, false]);
    wing.open("faces");
    wing.sync();
    expect(visible()).toEqual([false, false, true, false]);
  });
});
