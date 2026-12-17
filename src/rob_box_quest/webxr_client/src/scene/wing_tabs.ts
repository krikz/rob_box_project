import { createWingStrip } from "./wing_strip";
import type { MindPanelHandle } from "./mind_panel";
import type { FacesPanelHandle } from "./faces_panel";
import type { TaskDraftPanelHandle } from "./task_draft_panel";

const tabs = [
  ["mind", "ГОЛОВА"], ["metrics", "ГРАФИКИ"], ["faces", "ЛИЦА"], ["task", "ЗАДАНИЕ"]
] as const;
type Page = (typeof tabs)[number][0];
type Layer = { visible: boolean };

export function wingSelection(
  mind: { object: Layer; setOpen(on: boolean): void; isOpen(): boolean },
  metrics: Layer,
  faces: { object: Layer; open(): void; close(): void },
  draft: { object: Layer; view(): unknown },
  change?: (page: Page, available: boolean) => void
) {
  let page: Page = "mind";
  let painted: Page | null = null;
  let available = false;

  function open(next: Page) {
    if (next === "task" && !draft.view()) return;
    if (page === "faces" && next !== "faces") faces.close();
    page = next;
    mind.setOpen(page === "mind");
    if (page === "faces") faces.open();
    sync();
  }
  function sync() {
    const hasDraft = !!draft.view();
    if ((page === "task" && !hasDraft) || (page === "metrics" && mind.isOpen())) {
      open("mind");
      return;
    }
    // Прячем и родителя целей луча. tick() дочерней панели может сам поменять visible.
    mind.object.visible = page === "mind";
    metrics.visible = page === "metrics";
    faces.object.visible = page === "faces";
    draft.object.visible = page === "task";
    if (page !== painted || available !== hasDraft) {
      change?.(page, hasDraft);
      available = hasDraft;
      painted = page;
    }
  }
  open("mind");
  return { open, sync, toggle: () => open(page === "mind" ? "metrics" : "mind") };
}

export function createWingTabs(
  mind: MindPanelHandle, metrics: Layer, faces: FacesPanelHandle, draft: TaskDraftPanelHandle
) {
  for (const screen of [mind, faces, draft]) screen.tab.visible = false;
  const items = tabs.map(([name, label]) => ({ id: "wing:" + name, label }));
  const strip = createWingStrip(mind.object, "right", items);
  const selection = wingSelection(mind, metrics, faces, draft, (page, available) => {
    strip.buttons.forEach((button, i) => {
      const [name] = tabs[i];
      button.paint({ ...items[i], active: page === name, disabled: name === "task" && !available });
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
