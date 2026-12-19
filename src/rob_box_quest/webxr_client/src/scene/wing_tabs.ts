import { createWingStrip } from "./wing_strip";
import type { MindPanelHandle } from "./mind_panel";
import type { FacesPanelHandle } from "./faces_panel";
import type { TaskDraftPanelHandle } from "./task_draft_panel";
import type { ObservePanelHandle } from "./observe_panel";

const tabs = [
  ["mind", "ГОЛОВА"], ["metrics", "ГРАФИКИ"], ["faces", "ЛИЦА"], ["task", "ЗАДАНИЕ"], ["observe", "НАБЛЮДЕНИЕ"]
] as const;
type Page = (typeof tabs)[number][0];
type Layer = { visible: boolean };
/** Вкладки, которые доступны не всегда: задание — пока жив черновик, наблюдение — с первого итога (#6158). */
export interface WingAvailability {
  task: boolean;
  observe: boolean;
}

export function wingSelection(
  mind: { object: Layer; setOpen(on: boolean): void; isOpen(): boolean },
  metrics: Layer,
  faces: { object: Layer; open(): void; close(): void },
  draft: { object: Layer; view(): unknown },
  observe: { object: Layer; available(): boolean },
  change?: (page: Page, available: WingAvailability) => void
) {
  let page: Page = "mind";
  let painted: string | null = null;
  /** Вкладка, которую открыло событие, а не оператор (итог «понаблюдай»); оператор выбрал сам — null. */
  let auto: Page | null = null;

  const availability = (): WingAvailability => ({ task: !!draft.view(), observe: observe.available() });

  function open(next: Page) {
    if (next === "task" && !draft.view()) return;
    if (next === "observe" && !observe.available()) return;
    if (page === "faces" && next !== "faces") faces.close();
    auto = null;
    page = next;
    mind.setOpen(page === "mind");
    if (page === "faces") faces.open();
    sync();
  }
  function sync() {
    const now = availability();
    if ((page === "task" && !now.task) || (page === "observe" && !now.observe) || (page === "metrics" && mind.isOpen())) {
      open("mind");
      return;
    }
    // Прячем и родителя целей луча. tick() дочерней панели может сам поменять visible.
    mind.object.visible = page === "mind";
    metrics.visible = page === "metrics";
    faces.object.visible = page === "faces";
    draft.object.visible = page === "task";
    observe.object.visible = page === "observe";
    const key = `${page}|${now.task}|${now.observe}`;
    if (key !== painted) {
      change?.(page, now);
      painted = key;
    }
  }
  /** Открыть по событию: такая вкладка уступит «ГОЛОВЕ» по `release` (оператор её не выбирал). */
  function openAuto(next: Page) {
    open(next);
    if (page === next) auto = next;
  }
  /**
   * Робот снова поехал: открытая событием вкладка `next` уступает крыло «ГОЛОВЕ», где видно, что он делает. Открытая
   * оператором (или он уже ушёл на другую) — не трогаем.
   */
  function release(next: Page) {
    if (auto === next && page === next) open("mind");
  }
  open("mind");
  return { open, openAuto, release, sync, page: () => page, toggle: () => open(page === "mind" ? "metrics" : "mind") };
}

export function createWingTabs(
  mind: MindPanelHandle,
  metrics: Layer,
  faces: FacesPanelHandle,
  draft: TaskDraftPanelHandle,
  observe: ObservePanelHandle
) {
  for (const screen of [mind, faces, draft]) screen.tab.visible = false;
  const items = tabs.map(([name, label]) => ({ id: "wing:" + name, label }));
  const strip = createWingStrip(mind.object, "right", items);
  const selection = wingSelection(mind, metrics, faces, draft, observe, (page, available) => {
    strip.buttons.forEach((button, i) => {
      const [name] = tabs[i];
      const disabled = (name === "task" && !available.task) || (name === "observe" && !available.observe);
      button.paint({ ...items[i], active: page === name, disabled });
    });
  });
  return {
    ...strip, ...selection,
    select(id: string) {
      const index = items.findIndex(item => item.id === id);
      if (index < 0) return false;
      selection.open(tabs[index][0]);
      return true;
    }
  };
}
