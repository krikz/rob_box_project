// Цель с плана или жестом при свободном руле (#5766, «руль: три случая»).
//
// Консоль площадки пропускает `nav_goal` только от сеанса, которого свежий снимок арбитра робота называет
// держателем руля (`server/arbiter_watch.py`, `arbiter_grants_floor`). Оператор открыл план, щёлкнул точку и нажал
// «ЕХАТЬ», не взводя стик, — и получал «НЕ ПРИНЯТО: руль у другого», хотя руль был ничей. Теперь при свободном руле
// страница сама подаёт заявку и придерживает цель: руль выдан — цель уходит, а после `nav_goal_ack` руль отдаётся
// автопилоту (input/nav_autopilot.ts), как и после взвода. Пока цель ждёт руль и ответ консоли, страница держит руль
// heartbeat-ом — иначе сторож арбитра снял бы его через 0,5 с.
//
// Руль наш, чужой или неизвестен — цель уходит сразу, как раньше: про чужой руль ответит консоль («руль у другого»).
//
// С #6302 тот же гейт ведёт команду стыковки `dock` (плитка «СТАНЦИЯ»): консоль пропускает её тоже только от
// держателя руля, а после `dock_ack` руль так же отдаётся автопилоту.
//
// Чистая логика без сокета и DOM: `main.ts` шлёт заявку, цель и отпускание руля по её решениям.

import { ARM_CONFIRM_TIMEOUT_MS, type FloorLabel } from "../state/supervisor_state";

/** Сколько цель ждёт выдачи руля, мс: столько же, сколько взвод стиком ждёт подтверждения арбитра. */
export const GOAL_FLOOR_WAIT_MS = ARM_CONFIRM_TIMEOUT_MS;
/** Сколько руль держится под отправленную цель без ответа консоли, мс: дальше его отпускают. */
export const GOAL_ACK_WAIT_MS = 5000;

/** Причина отказа, когда руль под цель так и не выдали: строка NAV — «НЕ ПРИНЯТО: руль не выдан». */
export const REASON_FLOOR_NOT_GRANTED = "floor_not_granted";
/** Причина отказа, когда, пока цель ждала, руль взял другой сеанс (как у консоли — `floor_held`). */
export const REASON_FLOOR_HELD = "floor_held";

/** Команда под руль: номер нужен, чтобы узнать её ответ. */
export interface FloorCommand {
  seq: number;
}

/** Команда цели: поза — чтобы отменить её на плане. */
export interface GoalCommand extends FloorCommand {
  cmd: "nav_goal";
  x: number;
  y: number;
  yaw: number;
}

/**
 * Какими событиями консоль отвечает на команду под руль. Гейт один для цели Nav2 и для стыковки (#6302): обеим
 * консоль ставит один гейт руля (`server/dock_cmd.py` — как у `nav_goal`).
 */
export interface FloorReplies {
  ack: string;
  nack: string;
}

export const NAV_GOAL_REPLIES: FloorReplies = { ack: "nav_goal_ack", nack: "nav_goal_nack" };
export const DOCK_REPLIES: FloorReplies = { ack: "dock_ack", nack: "dock_nack" };

/** Что сделать с целью сейчас: отправить или подать заявку на руль и ждать. */
export type GoalSubmit = "send" | "acquire";

/** Решение тика: отправить ждавшую цель, отказать ей, отпустить руль, взятый под цель. */
export interface GoalFloorStep<T extends FloorCommand> {
  send?: T;
  refuse?: { type: string; seq: number; reason: string };
  release?: boolean;
}

/** Что сняла отмена: ждавшую руля цель (её надо закрыть на плане) и была ли подана заявка на руль. */
export interface GoalFloorDrop<T extends FloorCommand> {
  waiting: T | null;
  claimed: boolean;
}

/** Отказ ждавшей цели — событием, как отказ консоли: слой навигации пишет «НЕ ПРИНЯТО: …». */
export function goalRefusal(seq: number, reason: string): { type: "nav_goal_nack"; seq: number; reason: string } {
  return { type: "nav_goal_nack", seq, reason };
}

/** Ждавшую цель отменил оператор: событием «отменено», как статус консоли, — строка NAV пишет «ОТМЕНЕНО». */
export function goalCanceled(cmd: GoalCommand): Record<string, unknown> {
  return { type: "nav_status", state: "canceled", seq: cmd.seq, x: cmd.x, y: cmd.y, yaw: cmd.yaw };
}

export class GoalFloorGate<T extends FloorCommand> {
  private waiting: { cmd: T; sinceMs: number } | null = null;
  private sent: { seq: number; sinceMs: number } | null = null;

  /** `replies` — ответы консоли на команду; по умолчанию — на цель Nav2. */
  constructor(private readonly replies: FloorReplies = NAV_GOAL_REPLIES) {}

  private refusal(seq: number, reason: string): { type: string; seq: number; reason: string } {
    return { type: this.replies.nack, seq, reason };
  }

  /** Цель оператора: руль свободен — заявка и ожидание, иначе — отправить сразу. Прежняя ждавшая цель заменяется. */
  submit(cmd: T, claim: FloorLabel, nowMs: number): GoalSubmit {
    if (claim !== "free") {
      this.waiting = null;
      return "send";
    }
    this.waiting = { cmd, sinceMs: nowMs };
    return "acquire";
  }

  /** Каждый тик: руль выдан — цель уходит; руль взял другой или срок вышел — отказ. */
  tick(claim: FloorLabel, nowMs: number): GoalFloorStep<T> {
    if (this.waiting) {
      const { cmd, sinceMs } = this.waiting;
      if (claim === "my") {
        this.waiting = null;
        this.sent = { seq: cmd.seq, sinceMs: nowMs };
        return { send: cmd };
      }
      if (claim === "other") {
        this.waiting = null;
        return { refuse: this.refusal(cmd.seq, REASON_FLOOR_HELD) };
      }
      if (nowMs - sinceMs > GOAL_FLOOR_WAIT_MS) {
        this.waiting = null;
        // Заявка могла дойти до арбитра позже срока: отпускание не даст рулю повиснуть за сеансом без цели.
        return { refuse: this.refusal(cmd.seq, REASON_FLOOR_NOT_GRANTED), release: true };
      }
      return {};
    }
    if (this.sent && nowMs - this.sent.sinceMs > GOAL_ACK_WAIT_MS) {
      this.sent = null;
      return { release: claim === "my" };
    }
    return {};
  }

  /**
   * Ответ консоли на цель, под которую брали руль. Подтверждение — руль отдаст автопилот (`handOverToAutopilot`);
   * отказ — руль больше не нужен: `true` — отпустить.
   */
  settle(event: unknown): boolean {
    const ev = event as { type?: unknown; seq?: unknown } | null;
    if (!this.sent || (ev?.type !== this.replies.ack && ev?.type !== this.replies.nack)) return false;
    if (typeof ev.seq === "number" && ev.seq !== this.sent.seq) return false;
    this.sent = null;
    return ev.type === this.replies.nack;
  }

  /** Цель отменили, нажали стоп или пропала связь: снять ждавшую цель и руль под отправленную. */
  drop(): GoalFloorDrop<T> {
    const result = { waiting: this.waiting?.cmd ?? null, claimed: this.waiting !== null || this.sent !== null };
    this.waiting = null;
    this.sent = null;
    return result;
  }

  /** Руль держится под цель: ждём выдачи или ответа консоли — heartbeat нужен и без взвода. */
  holding(): boolean {
    return this.waiting !== null || this.sent !== null;
  }
}
