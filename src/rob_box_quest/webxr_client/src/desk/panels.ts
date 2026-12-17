import { createFacesPanel, facesFilterButtonWords } from "../scene/faces_panel";
import { MindFeed, MIND_BLOCKS, MIND_BLOCK_TITLES, type MindEvent, type MindSnapshot, type MindTasks } from "../state/mind_feed";
import { TaskDraftState, type TaskDraft } from "../state/task_draft";
import { taskDraftView } from "../scene/task_draft_panel";
import type { Tars2PanelData, Tars2PanelState } from "../scene/tars2_metrics_panel";
import type { ConsoleLineKind } from "../state/tars_console_lines";
import { buildInfoRows, type Tars1Info } from "../state/tars1_layout";
import { TARS_ACTIVITY_WORDS, type TarsActivity } from "../state/tars_activity";
import { button, get, icon, line, put, type Section } from "./ui";

export const panelsMarkup = `
  <section id="d-tars">
    <div class="d-orbit"><div class="d-star"></div>
      <svg viewBox="0 0 120 148" aria-hidden="true">
        <defs>
          <linearGradient id="t-metal" x2="0.3" y2="1"><stop stop-color="#dfdeff"/><stop offset=".36" stop-color="#605d87"/><stop offset="1" stop-color="#151526"/></linearGradient>
          <g id="t-bar"><path fill="url(#t-metal)" stroke="#d3d4ff" stroke-width=".5" d="M0 0h19v113H0z"/>
          <path fill="#343250" d="M19 0l6-4v112l-6 5z"/><path fill="#ece6ff" d="M0 0l6-4h19l-6 4z"/>
          <path stroke="#181932" d="M0 27h19M0 82h19"/></g>
        </defs>
        <g transform="translate(15 21) skewY(-6)"><use href="#t-bar"/><use href="#t-bar" x="21" y="-2"/>
          <use href="#t-bar" x="42" y="-2"/><use href="#t-bar" x="63"/>
          <path fill="#0b1123" d="M22 18h39v18H22z"/><path stroke="#8beaff" stroke-width="2" d="M25 22h12m4 0h3m-19 4h27m-27 4h17"/></g>
      </svg>
    </div>
    <div class="d-title"><h2>ТАРС</h2><span id="d-activity"></span></div>
    <div class="d-line" id="d-nearby"></div>
    <details><summary>Состояние робота</summary><div id="d-info"></div></details>
    <h3>${icon("messages")}Журнал <span id="d-streaming"></span></h3>
    <div id="d-log" role="log"></div>
  </section>
  <section id="d-task" hidden><h2>Задание</h2><h3 id="d-outcome"></h3><div id="d-draft"></div>
    <p id="d-foot"></p><button id="d-dismiss">Скрыть черновик</button></section>
  <section id="d-mind" hidden><h2>Голова</h2><div id="d-steps"></div></section>
  <section id="d-faces" hidden><h2>Лица</h2>
    <div id="d-people"></div></section>
  <section id="d-metrics" hidden><h2>Графики</h2><div id="d-charts"></div></section>
  <section id="d-streams" hidden><div class="d-title"><h2>Потоки</h2><span id="d-total"></span></div>
    <div class="d-row" id="d-profiles"></div><div id="d-subscriptions"></div></section>`;

function createPeople() {
  const panel = createFacesPanel({ size: { width: 4.8, height: 2.7 } });
  const root = get("d-people");
  let previous = "";
  let images: (CanvasImageSource | null)[] = [];
  function render() {
    panel.tick(performance.now());
    const view = panel.view();
    const photos = panel.pagePhotos();
    const key = JSON.stringify(view);
    if (previous === key && photos.every((p, i) => p.image === images[i])) return;
    previous = key;
    images = photos.map(p => p.image);
    function control(action: string, label: string, selected = false) {
      return button(label, () => { panel.select("faces:" + action); render(); }, selected);
    }
    const grid = document.createElement("div");
    grid.className = "d-people-grid";
    root.replaceChildren(line(view.status, view.confirming || !view.titles.length || view.selected.length
      ? view.hint : "Выберите фотографии одного человека для объединения."));
    function preview(image: CanvasImageSource | null) {
      const photo = document.createElement("canvas");
      photo.width = photo.height = 140;
      if (image) {
        const { width, height } = image as ImageBitmap;
        const size = Math.min(width, height);
        photo.getContext("2d")?.drawImage(image, (width - size) / 2, (height - size) / 2, size, size, 0, 0, 140, 140);
      }
      return photo;
    }
    if (view.confirming) {
      const plan = view.plan;
      root.append(line("Подтверждение", "Объединить выбранные записи в одну? Встречи, снимки и голос перейдут в оставшуюся запись."), grid);
      for (const photo of photos) {
        const tile = line(photo.id === plan?.targetId ? "Останется" : "Объединится", photo.title);
        tile.prepend(preview(photo.image));
        grid.append(tile);
      }
      if (panel.nameButton.visible) root.append(control("name", "Имя · " + plan?.name));
      if (panel.noButton.visible) root.append(control("no", "Отмена"));
      if (panel.yesButton.visible) root.append(control("yes", "Да, объединить"));
      return;
    }
    root.append(control("filter", facesFilterButtonWords(view.filter)), grid);
    photos.forEach(({ id, image }, i) => {
      const tile = control("cell:" + i, view.titles[i], view.selected.includes(id));
      const photo = preview(image);
      const detail = document.createElement("small");
      detail.textContent = (image ? "" : "Без снимка · ") + view.details[i];
      tile.prepend(photo);
      tile.append(detail);
      grid.append(tile);
    });
    if (view.pageCount > 1) {
      const pager = document.createElement("div");
      pager.className = "d-row";
      pager.append(control("prev", "←"), " " + (view.page + 1) + " / " + view.pageCount + " ", control("next", "→"));
      root.append(pager);
    }
    if (view.selected.length) root.append(control("clear", "Очистить"));
    if (view.selected.length > 1) root.append(control("merge", "Объединить · " + view.selected.length));
  }
  function reset() {
    panel.resetRoom();
    images = [];
    previous = "";
    root.replaceChildren();
  }
  return { panel, render, reset };
}

function createMetrics() {
  const root = get("d-charts");
  function clear() { root.replaceChildren(line("Нет графиков", "Попросите ТАРС показать метрику или журнал.")); }
  clear();
  return {
    clear,
    setPanelUrl(url: string) { root.replaceChildren(line("Панель ТАРС", url)); },
    setState(state: Tars2PanelState) { if (state === "error") root.replaceChildren(line("Ошибка", "Нет данных для графика")); },
    setPanelData(data: Tars2PanelData) {
      root.replaceChildren(line(data.datasource || "ТАРС", data.summary || data.error || data.note || data.status));
      if (data.query) root.append(line("Запрос", data.query));
      for (const series of data.series ?? []) {
        const values = series.points.filter(([x, y]) => Number.isFinite(x) && Number.isFinite(y));
        if (!values.length) continue;
        const graph = document.createElement("canvas");
        graph.width = 600;
        graph.height = 160;
        const ctx = graph.getContext("2d")!;
        const ys = values.map(v => v[1]);
        const lo = Math.min(...ys), hi = Math.max(...ys);
        const first = values[0][0], span = values[values.length - 1][0] - first || 1;
        ctx.lineWidth = 3;
        ctx.strokeStyle = "#b5a4ff";
        for (const [t, y] of values) ctx.lineTo((t - first) / span * 600, hi === lo ? 80 : 155 - (y - lo) / (hi - lo) * 150);
        ctx.stroke();
        root.append(line(series.name, "Мин. " + lo + " · Макс. " + hi + " · Сейчас " + ys[ys.length - 1]), graph);
      }
      for (const log of data.lines ?? []) root.append(line(new Date(log.ts).toLocaleTimeString(), log.line));
      if (data.available?.length) root.append(line("Доступно", data.available.join(", ")));
    }
  };
}

export function createPanels() {
  const people = createPeople();
  const tars2Panel = createMetrics();
  let feed = new MindFeed();
  const draft = new TaskDraftState();
  const log = get("d-log");
  let reply: HTMLElement | null = null;
  let previous = "";
  let lastInfo = "";
  const roles = { tars: "ТАРС", reply: "Ответ", operator: "Оператор", event: "Событие" };
  function add(kind: ConsoleLineKind, text: string) {
    const row = line(roles[kind] + " · " + new Date().toLocaleTimeString("ru-RU"), text);
    row.classList.add("role-" + kind);
    log.append(row);
    if (log.childElementCount > 100) log.firstElementChild?.remove();
    return row;
  }
  function showDraft() {
    const view = draft.current && taskDraftView(draft.current);
    put("d-outcome", view?.status || "Черновика пока нет");
    put("d-draft", view?.body || "Попросите ТАРС составить задание для личности. Здесь появится текст для проверки.");
    put("d-foot", view?.footer || "");
    get("d-dismiss").hidden = !view;
  }
  function dismiss() { draft.dismiss(); showDraft(); }
  get("d-dismiss").onclick = dismiss;
  showDraft();
  const tars1Panel = {
    appendLine(kind: ConsoleLineKind, text: string) { reply = null; add(kind, text); },
    append(text: string) {
      if (!reply) reply = add("tars", "");
      reply.append(text);
    },
    endReply() { reply = null; },
    setStreaming(value: boolean) { put("d-streaming", value ? "Печатает…" : ""); },
    setActivity(activity: TarsActivity) { put("d-activity", TARS_ACTIVITY_WORDS[activity]); },
    setInfo(info: Tars1Info) {
      const key = JSON.stringify(info);
      if (key === lastInfo) return;
      lastInfo = key;
      const { service, context } = buildInfoRows(info);
      get("d-info").replaceChildren(...service.concat(context).map(r => line(r.label, r.value)));
      put("d-nearby", [info.topic, info.nearby].filter(Boolean).join(" · "));
    }
  };
  return {
    faces: people.panel, tars1Panel, tars2Panel,
    taskDraft: { show(d: TaskDraft) { draft.apply(d, Date.now()); showDraft(); }, dismiss },
    mind: {
      push(event: MindEvent) { feed.apply(event, Date.now()); },
      pushSnapshot(event: MindSnapshot) { feed.applySnapshot(event, Date.now()); },
      pushTasks(event: MindTasks) { feed.applyTasks(event, Date.now()); },
      yieldFor(_ms: number) { /* Separate tabs keep metrics visible. */ }
    },
    reset() {
      feed = new MindFeed();
      reply = null;
      previous = "";
      get("d-steps").replaceChildren();
      log.replaceChildren();
      tars1Panel.setInfo({});
      tars1Panel.setStreaming(false);
      tars1Panel.setActivity("idle");
      people.reset();
      dismiss();
      tars2Panel.clear();
    },
    tick(active: Section) {
      if (draft.tick(Date.now())) showDraft();
      if (active === "faces") people.render();
      if (active !== "mind") return;
      const view = feed.view(Date.now());
      const key = JSON.stringify(view);
      if (key === previous) return;
      previous = key;
      get("d-steps").replaceChildren(line("Сейчас", view.summary), ...MIND_BLOCKS.map(id => {
        const block = view.blocks[id];
        const node = line(MIND_BLOCK_TITLES[id], [block.text, block.note].filter(Boolean).join(" · "));
        node.classList.toggle("current", view.current === id);
        return node;
      }), ...view.running.map(s => line("В работе", s)), ...view.tasks.map(s => line("Задание", s)));
    }
  };
}
