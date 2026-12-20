// Сервер стыковки симулятора мостика (#6302): плитка «СТАНЦИЯ» проверяется без робота и без Nav2.
//
// Зеркало серверной стороны (rob_box_quest):
//   * dock {action} → dock_ack | dock_nack{reason} (server/dock_cmd.py; причины — core/dock.py, core/nav_goal.py);
//   * dock_status {state, seq, action, step?, retries?, elapsed_s?, reason?, ts_ms}: accepted → active (≤ 2 Гц,
//     DOCK_FEEDBACK_MIN_PERIOD_S) → succeeded / canceled (dock_bridge.py DockBridge);
//   * dock_cancel → dock_cancel_ack{had_goal} + dock_status{canceled};
//   * stop_emergency отменяет стыковку (quest_node.emergency_stop);
//   * вторая команда, пока идёт первая, — dock_nack{dock_busy}.
//
// Шаги идут по времени, робот при этом не едет: настоящий подъезд, поиск станции и заезд задом проверяются на симе
// Gazebo с сервером opennav_docking. Чистый модуль (без DOM/Three.js).

export type SimDockAction = "dock" | "undock";

/** Шаги стыковки по времени от начала, мс (имена — DockRobot.Feedback.state строчными). */
export const SIM_DOCK_STEPS: ReadonlyArray<{ untilMs: number; step: string }> = [
  { untilMs: 4000, step: "nav_to_staging_pose" },
  { untilMs: 5000, step: "initial_perception" },
  { untilMs: 8000, step: "controlling" }
];
/** Съезд со станции, мс. */
export const SIM_UNDOCK_MS = 3000;
/** dock_status{active} не чаще, мс (DOCK_FEEDBACK_MIN_PERIOD_S = 0.5). */
export const SIM_DOCK_FEEDBACK_MS = 500;

interface Run {
  seq: number;
  action: SimDockAction;
  startedMs: number;
  lastFeedbackMs: number;
}

export class SimDock {
  private run: Run | null = null;

  constructor(private readonly emit: (event: Record<string, unknown>) => void) {}

  busy(): boolean {
    return this.run !== null;
  }

  start(seq: number, action: SimDockAction, now: number): void {
    this.run = { seq, action, startedMs: now, lastFeedbackMs: Number.NEGATIVE_INFINITY };
    this.status("accepted", now);
  }

  /** Отменить. `false` — отменять нечего. */
  cancel(now: number): boolean {
    if (!this.run) return false;
    this.finish("canceled", now);
    return true;
  }

  step(now: number): void {
    const run = this.run;
    if (!run) return;
    const elapsed = now - run.startedMs;
    const total = run.action === "dock" ? SIM_DOCK_STEPS[SIM_DOCK_STEPS.length - 1].untilMs : SIM_UNDOCK_MS;
    if (elapsed >= total) {
      this.finish("succeeded", now);
      return;
    }
    if (now - run.lastFeedbackMs < SIM_DOCK_FEEDBACK_MS) return;
    run.lastFeedbackMs = now;
    const fields: Record<string, unknown> = {};
    if (run.action === "dock") {
      fields.step = SIM_DOCK_STEPS.find((s) => elapsed < s.untilMs)?.step ?? "controlling";
      fields.elapsed_s = Math.round(elapsed / 100) / 10;
    }
    this.status("active", now, fields);
  }

  private finish(state: string, now: number): void {
    this.status(state, now);
    this.run = null;
  }

  private status(state: string, now: number, fields: Record<string, unknown> = {}): void {
    const run = this.run;
    if (!run) return;
    this.emit({ type: "dock_status", state, seq: run.seq, action: run.action, ...fields, ts_ms: now });
  }
}
