import { createWingStrip } from "./wing_strip";
import type { MindPanelHandle } from "./mind_panel";
import type { FacesPanelHandle } from "./faces_panel";
import type { TaskDraftPanelHandle } from "./task_draft_panel";
import type { ObservePanelHandle } from "./observe_panel";
import type { CodePanelHandle } from "./code_panel";

const tabs = [
  ["mind", "ГОЛОВА"], ["metrics", "ГРАФИКИ"], ["faces", "ЛИЦА"], ["task", "ЗАДАНИЕ"], ["observe", "НАБЛЮДЕНИЕ"],
  ["code", "КОД"]
] as const;
type Page = (typeof tabs)[number][0];
type Layer = { visible: boolean };
/**
 * Вкладки, которые доступны не всегда: задание — пока жив черновик, наблюдение — с первого итога (#6158), код — пока он
 * звучит (#6949).
 */
export interface WingAvailability {
  task: boolean;
  observe: boolean;
  code: boolean;
}

/** Показывать на вкладке сейчас нечего. */
function isEmpty(tab: Page, available: WingAvailability): boolean {
  const flags: Partial<Record<Page, boolean>> = available;
  return flags[tab] === false;
}

export function wingSelection(
  mind: { object: Layer; setOpen(on: boolean): void; isOpen(): boolean },
  metrics: Layer,
  faces: { object: Layer; open(): void; close(): void },
  draft: { object: Layer; view(): unknown },
  observe: { object: Layer; available(): boolean },
  code: { object: Layer; available(): boolean },
  change?: (page: Page, available: WingAvailability) => void
) {
  let page: Page = "mind";
  let painted: string | null = null;
  /** Вкладка, которую открыло событие, а не оператор (итог «понаблюдай», живой код); оператор выбрал сам — null. */
  let auto: Page | null = null;

  const availability = (): WingAvailability => ({
    task: !!draft.view(),
    observe: observe.available(),
    code: code.available()
  });

  function open(next: Page) {
    if (isEmpty(next, availability())) return;
    if (page === "faces" && next !== "faces") faces.close();
    auto = null;
    page = next;
    mind.setOpen(page === "mind");
    if (page === "faces") faces.open();
    sync();
  }
  function sync() {
    const now = availability();
    if (isEmpty(page, now) || (page === "metrics" && mind.isOpen())) {
      open("mind");
      return;
    }
    // Прячем и родителя целей луча. tick() дочерней панели может сам поменять visible.
    mind.object.visible = page === "mind";
    metrics.visible = page === "metrics";
    faces.object.visible = page === "faces";
    draft.object.visible = page === "task";
    observe.object.visible = page === "observe";
    code.object.visible = page === "code";
    const key = `${page}|${now.task}|${now.observe}|${now.code}`;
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
   * Открытая событием вкладка уступает крыло «ГОЛОВЕ»: `next` — её повод кончился (код доиграл), без аргумента — любая
   * (робот снова поехал, и видно должно быть, что он делает). Открытую оператором — не трогаем.
   */
  function release(next: Page | null = auto) {
    if (next !== null && auto === next && page === next) open("mind");
  }
  /** Крыло свободно: на нём «ГОЛОВА» или то, что открыло событие, — сам оператор здесь ничего не выбирал. */
  const vacant = () => page === "mind" || page === auto;
  open("mind");
  return {
    open, openAuto, release, vacant, sync, page: () => page,
    toggle: () => open(page === "mind" ? "metrics" : "mind")
  };
}

export function createWingTabs(
  mind: MindPanelHandle,
  metrics: Layer,
  faces: FacesPanelHandle,
  draft: TaskDraftPanelHandle,
  observe: ObservePanelHandle,
  code: CodePanelHandle
) {
  for (const screen of [mind, faces, draft]) screen.tab.visible = false;
  const items = tabs.map(([name, label]) => ({ id: "wing:" + name, label }));
  const strip = createWingStrip(mind.object, "right", items);
  const selection = wingSelection(mind, metrics, faces, draft, observe, code, (page, available) => {
    strip.buttons.forEach((button, i) => {
      const [name] = tabs[i];
      button.paint({ ...items[i], active: page === name, disabled: isEmpty(name, available) });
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
