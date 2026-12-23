const paths = {
  sun: "M17 12a5 5 0 1 1-10 0 5 5 0 1 1 10 0 M12 2v2 M12 20v2 M2 12h2 M20 12h2 M5 5l1.5 1.5 M17.5 17.5L19 19 M5 19l1.5-1.5 M17.5 6.5L19 5",
  moon: "M20.5 14A9 9 0 0 1 10 3.5a9 9 0 1 0 10.5 10.5Z",
  logo: "M12 2 22 7.5 12 13 2 7.5Z M2 8v9l10 5 10-5V8 M12 13v9 M7 5l10 5.5V14",
  tars: "M3 5v14 M9 5v14 M15 5v14 M21 5v14",
  task: "M9 5H5v16h14V5h-4 M9 3h6v4H9z M8 14l3 3 5-6",
  mind: "M9 18H6a3 3 0 0 1-3-3v-4a9 9 0 0 1 18 0v4h-4v6H9z M7 11h2l2-4 2 7 2-3h2",
  faces: "M3 8V3h5 M16 3h5v5 M3 16v5h5 M16 21h5v-5 M9 9v1 M15 9v1 M8 14q4 5 8 0",
  observe: "M2 12s4-7 10-7 10 7 10 7-4 7-10 7S2 12 2 12z M15 12a3 3 0 1 1-6 0 3 3 0 1 1 6 0",
  code: "M8 6l-6 6 6 6 M16 6l6 6-6 6 M14 3l-4 18",
  metrics: "M3 3v17h18 M6 15l4-6 4 3 6-7",
  voice: "M3 10v4 M7.5 6v12 M12 3v18 M16.5 7v10 M21 10v4",
  streams: "M3 5h6m4 0h8M3 12h11m4 0h3M3 19h4m4 0h10 M9 3h4v4H9z M14 10h4v4h-4z M7 17h4v4H7z",
  camera: "M3 5h12v14H3z M15 10l6-4v12l-6-4z",
  map: "M2 5l7-3 6 3 7-3v17l-7 3-6-3-7 3z M9 2v17 M15 5v17",
  layers: "M2 8l10-5 10 5-10 5z M2 12l10 5 10-5 M2 16l10 5 10-5",
  ceiling: "M3 8V4h18v4 M12 8v13 M6 14l6-6 6 6",
  wheel: "M22 12a10 10 0 1 1-20 0 10 10 0 1 1 20 0 M2 11h20 M12 15v7 M9 11v2a3 3 0 0 0 6 0v-2",
  wifi: "M2 8q10-9 20 0 M5 12q7-6 14 0 M8 16q4-4 8 0 M12 19h.1",
  battery: "M2 6h17v12H2z M22 10v4 M6 10v4 M10 10v4 M14 10v4",
  mic: "M9 5a3 3 0 0 1 6 0v7a3 3 0 0 1-6 0z M5 10v2a7 7 0 0 0 14 0v-2 M12 19v3",
  radio: "M8 5V2 M6 6h12v15H6z M9 10h6 M10 15h4 M10 18h4",
  arrow: "M12 4v16 M5 11l7-7 7 7",
  expand: "M3 9V3h6 M15 3h6v6 M21 15v6h-6 M9 21H3v-6",
  chevron: "M6 9l6 6 6-6",
  speed: "M3 18a10 10 0 1 1 18 0H3z M12 14l5-6",
  turn: "M4 10a8 8 0 1 1 2 8 M4 4v6h6",
  scan: "M3 8V3h5 M16 3h5v5 M3 16v5h5 M16 21h5v-5 M8 8h8v8H8z",
  messages: "M3 4h18v13H9l-6 4z M7 9h10M7 13h6",
  // Докстанция (#6302): вилка зарядки.
  dock: "M9 2v5 M15 2v5 M6 7h12v4a6 6 0 0 1-12 0z M12 17v5"
};
export function icon(name: keyof typeof paths) {
  return `<svg aria-hidden="true" width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor"
    stroke-width="1.75" stroke-linecap="round" stroke-linejoin="round"><path d="${paths[name]}"/></svg>`;
}

export const sections = {
  tars: "ТАРС", task: "Задание", mind: "Голова", faces: "Лица", observe: "Наблюдение", code: "Код",
  metrics: "Графики", voice: "Голос", streams: "Потоки"
};
export type Section = keyof typeof sections;

export function get<T extends HTMLElement = HTMLElement>(id: string): T {
  const node = document.getElementById(id);
  if (!node) throw Error("Нет элемента " + id);
  return node as T;
}

export function put(id: string, value: string) {
  const node = get(id);
  if (node.textContent !== value) node.textContent = value;
}

export function button(label: string, click: () => void, active = false) {
  const el = document.createElement("button");
  el.type = "button";
  el.textContent = label;
  el.onclick = click;
  el.classList.toggle("active", active);
  return el;
}

export function line(label: string, value: string) {
  const row = document.createElement("div");
  row.className = "d-line";
  const key = document.createElement("small");
  key.textContent = label;
  row.append(key, value);
  return row;
}
