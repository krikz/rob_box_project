// Desktop-телеоп (дизайн §6): стрелки + Space (deadman) + E (emergency).
// Активируется автоматически, если XR недоступен.
//
// WASD раньше тоже вёл робота, но на десктопе WASD теперь ходит оператором
// по мостику (input/desktop_walk.ts, #3149). Робота ведут стрелки И ТОЛЬКО
// при зажатом Space: без deadman FSM twist не шлёт, так что случайная
// стрелка робота не сдвинет.

import type { TeleopFSM } from "./teleop_fsm";

export interface DesktopTeleopHandle {
  destroy(): void;
  isActive(): boolean;
  reset(): void;
}

export interface DesktopTeleopOptions {
  fsm: TeleopFSM;
  element?: HTMLElement | Window;
  canDrive?(): boolean;
  onEmergency(): void;
  onRelease?(): void;
}

const KEY_BINDINGS: Record<string, "linear+" | "linear-" | "angular+" | "angular-" | "deadman" | "emergency"> = {
  ArrowUp: "linear+",
  ArrowDown: "linear-",
  ArrowLeft: "angular+",
  ArrowRight: "angular-",
  Space: "deadman",
  KeyE: "emergency"
};

/** Клавиши, которые перехватывает телеоп (экспорт — для конфликт-теста с ходьбой). */
export const DESKTOP_TELEOP_KEYS: ReadonlyArray<string> = Object.freeze(Object.keys(KEY_BINDINGS));

export function createDesktopTeleop(opts: DesktopTeleopOptions): DesktopTeleopHandle {
  const fsm = opts.fsm;
  const target: HTMLElement | Window = opts.element ?? window;
  const pressed = new Set<string>();

  function onKeyDown(ev: KeyboardEvent): void {
    // Не перехватываем ввод в PIN-форме и текстовых полях.
    const tgt = ev.target as HTMLElement | null;
    if (
      tgt &&
      (tgt.tagName === "INPUT" ||
        tgt.tagName === "TEXTAREA" ||
        tgt.tagName === "SELECT" ||
        (tgt as HTMLElement).isContentEditable)
    ) {
      return;
    }
    const binding = KEY_BINDINGS[ev.code];
    if (!binding) return;
    if (binding === "emergency") {
      ev.preventDefault();
      if (ev.repeat) return;
      // Не ждём кадра: keyup может прийти до ближайшего опроса.
      pressed.clear();
      opts.onEmergency();
      return;
    }
    // Клавиатурный выбор кнопок (в том числе СТОП) не должен становиться взводом.
    if (tgt?.tagName === "BUTTON" || (opts.canDrive && !opts.canDrive())) return;
    ev.preventDefault();
    if (ev.repeat) return;
    pressed.add(ev.code);
    refresh();
  }

  function onKeyUp(ev: KeyboardEvent): void {
    if (pressed.delete(ev.code)) refresh();
  }

  function refresh(): void {
    const linear = (pressed.has("ArrowUp") ? 1 : 0) + (pressed.has("ArrowDown") ? -1 : 0);
    const angular = (pressed.has("ArrowLeft") ? 1 : 0) + (pressed.has("ArrowRight") ? -1 : 0);
    const deadman = pressed.has("Space");
    fsm.setLinear(linear);
    fsm.setAngular(angular);
    fsm.setDeadman(deadman);
  }

  function reset(): void {
    if (!pressed.size) return;
    const driving = pressed.has("Space");
    pressed.clear();
    refresh();
    if (driving) opts.onRelease?.();
  }

  target.addEventListener("keydown", onKeyDown as EventListener);
  target.addEventListener("keyup", onKeyUp as EventListener);
  target.addEventListener("blur", reset);

  return {
    reset,
    destroy(): void {
      target.removeEventListener("keydown", onKeyDown as EventListener);
      target.removeEventListener("keyup", onKeyUp as EventListener);
      target.removeEventListener("blur", reset);
      reset();
    },
    isActive(): boolean {
      return pressed.size > 0;
    }
  };
}
