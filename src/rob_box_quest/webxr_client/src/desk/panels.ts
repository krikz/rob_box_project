import { createFacesPanel, facesFilterButtonWords } from "../scene/faces_panel";
import {
  MindFeed,
  MIND_BLOCKS,
  MIND_BLOCK_TITLES,
  MIND_RUNNING_TITLE,
  MIND_TASKS_TITLE,
  type MindEvent,
  type MindSnapshot,
  type MindTasks
} from "../state/mind_feed";
import type { NavActivity } from "../state/nav_activity";
import { TaskDraftState, type TaskDraft } from "../state/task_draft";
import { taskDraftView } from "../scene/task_draft_panel";
import type { Tars2PanelData, Tars2PanelState } from "../scene/tars2_metrics_panel";
import type { ConsoleLineKind } from "../state/tars_console_lines";
import { buildInfoRows, type Tars1Info } from "../state/tars1_layout";
import { tarsActivityView, type TarsActivity } from "../state/tars_activity";
import { TARS_SEGMENTS, tarsFigurePose } from "../state/tars_figure";
import { button, get, icon, line, put, type Section } from "./ui";
import { observeAnswerWords, observeDetails, type ObserveResult } from "../state/observe";
import { observeHistoryLine, type ObserveView } from "../scene/observe_panel";
import { codeTokens, sectionWords, type MusicCode } from "../state/music_code";

export const panelsMarkup = `
  <section id="d-tars">
    <div class="d-terminal">
      <h2>TARS</h2>
      <div class="d-avatar">
        <svg id="d-figure" viewBox="0 0 120 86" aria-hidden="true">
          ${'<rect width="16"/>'.repeat(TARS_SEGMENTS)}
        </svg>
        <div class="d-badge"><span id="d-activity" role="status"></span><span id="d-thinking" aria-hidden="true">···</span></div>
      </div>
      <div id="d-service"></div>
    </div>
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
  <section id="d-observe" hidden><h2>Наблюдение</h2><div id="d-observation"></div></section>
  <section id="d-code" hidden><h2>Код</h2><div id="d-live-code"></div></section>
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

/** «Наблюдение» (#6158): последний итог «понаблюдай» — ответ, вопрос, объяснение, мозаика кадров и история. */
function createObservation() {
  const root = get("d-observation");
  let results: readonly ObserveResult[] = [];
  function show(view: ObserveView) {
    results = view.results;
    const latest = results[0];
    if (!latest) {
      root.replaceChildren(line("Наблюдений ещё не было", "Скажите роботу «понаблюдай…» — здесь появится его итог."));
      return;
    }
    const answer = observeAnswerWords(latest);
    const head = document.createElement("div");
    head.className = "d-observe-answer tone-" + answer.tone;
    head.textContent = answer.word;
    root.replaceChildren(line(latest.question || "Вопрос не передан", observeDetails(latest)), head);
    if (latest.ok && latest.evidence) root.append(line("Почему", latest.evidence));
    if (latest.id !== null && view.mosaic?.id === latest.id) {
      const image = view.mosaic.image as ImageBitmap;
      const mosaic = document.createElement("canvas");
      mosaic.className = "d-mosaic";
      mosaic.width = Number(image.width) || 640;
      mosaic.height = Number(image.height) || 360;
      mosaic.getContext("2d")?.drawImage(view.mosaic.image, 0, 0);
      root.append(mosaic, line("Мозаика", "Кадры, на которых решила модель; в углу плитки — секунда наблюдения."));
    } else if (latest.ok && latest.id !== null) {
      root.append(line("Мозаика", "Загружается…"));
    }
    for (const item of results.slice(1, 4)) root.append(line("Раньше", observeHistoryLine(item)));
  }
  show({ results: [], mosaic: null });
  return { show, available: () => results.length > 0 };
}

/** «Код» (#6949, Ж4): живой код трека построчно; полосой отмечены строки, которые робот только что переписал. */
function createCode() {
  const root = get("d-live-code");
  let current: MusicCode | null = null;
  function show(card: MusicCode | null) {
    current = card;
    if (!card) {
      root.replaceChildren(line("Живой код не играет", "Скажите роботу «включи диджей-сет» — здесь появится код трека."));
      return;
    }
    const listing = document.createElement("ol");
    listing.className = "d-listing";
    card.lines.forEach((text, n) => {
      const row = document.createElement("li");
      row.classList.toggle("changed", card.changed.includes(n));
      for (const token of codeTokens(text)) {
        const part = document.createElement("span");
        part.className = "tone-" + token.tone;
        part.textContent = token.text;
        row.append(part);
      }
      listing.append(row);
    });
    root.replaceChildren(line(card.title || "Трек", sectionWords(card.section)), listing);
  }
  show(null);
  return { show, available: () => current !== null };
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
      root.replaceChildren(line(data.title || data.datasource || "ТАРС", data.summary || data.error || data.note || data.status));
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
      for (const log of data.lines ?? []) root.append(line(new Date(log.ts * 1000).toLocaleTimeString(), log.line));
      if (data.available?.length) root.append(line("Доступно", data.available.join(", ")));
    }
  };
}

// Same four bars, timing, spacing and activity cues as the TARS 1 panel.
function createFigure() {
  const figure = get("d-figure");
  const segments = figure.querySelectorAll("rect");
  const badge = get("d-activity");
  const thinking = get("d-thinking");
  const reduced = window.matchMedia?.("(prefers-reduced-motion: reduce)");
  let activity: TarsActivity = "idle";
  function paint() {
    const now = reduced?.matches ? 0 : performance.now();
    const view = tarsActivityView(activity, now);
    const pose = tarsFigurePose(activity, now);
    const width = 16, height = width * 4, step = width * 1.55;
    const left = (120 - width - (TARS_SEGMENTS - 1) * step) / 2;
    segments.forEach((rect, i) => {
      const { dx, dy, h, glow } = pose[i];
      rect.setAttribute("x", String(left + step * i + dx * width));
      rect.setAttribute("y", String(43 + height * (dy - h / 2)));
      rect.setAttribute("height", String(height * h));
      rect.setAttribute("opacity", String(0.5 + 0.5 * glow));
    });
    badge.style.opacity = String(0.75 + 0.25 * view.pulse);
    if (!thinking.hidden) thinking.textContent = ["·  ", "·· ", "···"][Math.floor(now / 150) % 3];
  }
  function setActivity(next: TarsActivity) {
    activity = next;
    const view = tarsActivityView(activity, 0);
    figure.dataset.activity = activity;
    figure.style.setProperty("--signal", view.color);
    put("d-activity", view.label);
    thinking.hidden = !view.glyph;
    paint();
  }
  setActivity("idle");
  return { setActivity, paint };
}

export function createPanels() {
  const figure = createFigure();
  const people = createPeople();
  const tars2Panel = createMetrics();
  const observe = createObservation();
  const code = createCode();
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
    setActivity: figure.setActivity,
    setInfo(info: Tars1Info) {
      const key = JSON.stringify(info);
      if (key === lastInfo) return;
      lastInfo = key;
      const { service, context } = buildInfoRows(info);
      get("d-service").replaceChildren(line("Связь", info.link || "—"), line("Режим", info.mode || "—"),
        line("Микрофон", info.ptt || "—"));
      get("d-info").replaceChildren(...service.concat(context).map(r => line(r.label, r.value)));
      put("d-nearby", [info.topic, info.nearby].filter(Boolean).join(" · "));
    }
  };
  return {
    faces: people.panel, tars1Panel, tars2Panel, observe, code,
    taskDraft: { show(d: TaskDraft) { draft.apply(d, Date.now()); showDraft(); }, dismiss },
    mind: {
      push(event: MindEvent) { feed.apply(event, Date.now()); },
      pushSnapshot(event: MindSnapshot) { feed.applySnapshot(event, Date.now()); },
      pushTasks(event: MindTasks) { feed.applyTasks(event, Date.now()); },
      pushNavActivity(activity: NavActivity) { feed.applyNavActivity(activity, Date.now()); },
      addressee: () => feed.addressee(),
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
      observe.show({ results: [], mosaic: null });
      code.show(null);
    },
    tick(active: Section) {
      // Законченные тулы, вереницы и адресат после доклада уходят по сроку, как в шлеме (`mind_panel.redraw`), и при
      // любой вкладке: адресат нужен карточке «кто перед роботом». Без этого пульт держал «✓ approach_person» в
      // «В работе» пять минут и «адресат — …» после доклада (стенд 18.12.2026).
      feed.expire(Date.now());
      if (draft.tick(Date.now())) showDraft();
      if (active === "tars" && !document.body.classList.contains("d-wide")) figure.paint();
      if (active === "faces") people.render();
      if (active !== "mind") return;
      const view = feed.view(Date.now());
      const key = JSON.stringify(view);
      if (key === previous) return;
      previous = key;
      // «ИСПОЛНЯЕТСЯ» и «ЗАДАЧИ» — как в шлеме: один заголовок на список, строки под ним. Было по заголовку на строку
      // («В работе» ×4, «Задание» ×3 — стенд 18.12.2026), а «Задание» путали с вкладкой черновика задания.
      // Оба списка — сразу под «Сейчас», схема хода — под ними: внизу панели их срезал край экрана (пульт 1600×900, стенд
      // 19.12.2026: из «ЗАДАЧ» видно две строки, строка цели маршрута — за краем), а это самое живое на «ГОЛОВЕ».
      get("d-steps").replaceChildren(
        line("Сейчас", view.summary),
        line(MIND_RUNNING_TITLE, view.running.join("\n")),
        line(MIND_TASKS_TITLE, view.tasks.join("\n")),
        ...MIND_BLOCKS.map(id => {
          const block = view.blocks[id];
          const node = line(MIND_BLOCK_TITLES[id], [block.text, block.note].filter(Boolean).join(" · "));
          node.classList.toggle("current", view.current === id);
          return node;
        })
      );
    }
  };
}
