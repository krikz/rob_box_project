import type { createBridgeMusic } from "./bridge_music";
import type { RoomControls } from "../scene/room_dock";

/** Выбранные записи читаются только в браузере этой вкладки. */
export function mountMusicMenu(
  parent: HTMLElement, music: ReturnType<typeof createBridgeMusic>, controls: RoomControls
) {
  const menu = document.createElement("details");
  menu.className = "bridge-sound";
  const title = document.createElement("summary");
  title.textContent = "♫ Музыка";
  menu.append(title);
  const power = document.createElement("button");
  power.type = "button";
  power.onclick = () => controls.toggleMusic();
  const status = document.createElement("output");
  menu.append(power);
  for (const track of ["background", "turn"] as const) {
    const label = document.createElement("label");
    label.textContent = track === "turn" ? "Манёвр при повороте" : "Фон";
    const file = document.createElement("input");
    file.type = "file";
    file.accept = "audio/*";
    file.onchange = async () => {
      const chosen = file.files?.[0];
      if (!chosen) return;
      file.disabled = true;
      status.textContent = "Читаю запись…";
      try {
        await music.load(track, chosen);
        status.textContent = "Запись подключена локально";
      } catch {
        file.value = "";
        status.textContent = "Не удалось прочитать запись";
      } finally {
        file.disabled = false;
      }
    };
    label.append(file);
    menu.append(label);
  }
  status.textContent = "Без файлов звучит встроенная тема";
  menu.append(status);
  parent.append(menu);
  function refresh() {
    const state = music.status();
    power.textContent = state === "МУЗЫКА" ? "Включить" : "Выключить";
    title.textContent = state === "МУЗЫКА" ? "♫ Музыка" : state === "ФОН" ? "♫ Фон" : "♫ Манёвр";
  }
  refresh();
  return { menu, refresh };
}
