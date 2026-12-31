// Куда повёрнута голова оператора в шлеме: глаза робота смотрят туда же.
//
// Углы — от «прямо» мостика (−Z пространства XR, там экран-стена): смотришь на стену — робот смотрит прямо. Кадров в
// шлеме 72–120 в секунду, лицу хватает десяти. Голова повернулась на пару градусов — шлём сразу; стоит — напоминаем
// дважды в секунду: без вестей лицо через полторы секунды отпускает взгляд (LEAD_FRESH_S в head_relay.py).

import type { HeadPoseCmd } from "../wire/protocol_generated";

export const HEAD_SEND_MS = 100;
export const HEAD_KEEP_MS = 500;
export const HEAD_STEP_DEG = 2;

/** Поворот взгляда от «прямо», градусы: влево и вверх — плюс. */
export interface HeadTurn {
  leftDeg: number;
  upDeg: number;
}

interface QuaternionLike {
  x: number;
  y: number;
  z: number;
  w: number;
}

const DEGREES = 180 / Math.PI;

/** Направление взгляда из ориентации шлема. Наклон головы к плечу взгляд не меняет. */
export function headTurn({ x, y, z, w }: QuaternionLike): HeadTurn {
  const right = -2 * (x * z + w * y);
  const up = 2 * (w * x - y * z);
  const ahead = 1 - 2 * (x * x + y * y);
  return {
    leftDeg: Math.atan2(-right, ahead) * DEGREES,
    upDeg: Math.asin(Math.max(-1, Math.min(1, up))) * DEGREES
  };
}

const tenth = (value: number): number => Math.round(value * 10) / 10;

/** Прореживает кадры шлема: вызывать на каждом, уйдёт столько команд, сколько нужно лицу. */
export function createHeadSender(send: (cmd: HeadPoseCmd) => boolean): (turn: HeadTurn, nowMs: number) => void {
  let sent: HeadTurn | null = null;
  let sentAtMs = -Infinity;
  return (turn, nowMs) => {
    const sinceMs = nowMs - sentAtMs;
    if (sinceMs < HEAD_SEND_MS) return;
    const moved =
      sent === null ||
      Math.abs(turn.leftDeg - sent.leftDeg) >= HEAD_STEP_DEG ||
      Math.abs(turn.upDeg - sent.upDeg) >= HEAD_STEP_DEG;
    if (!moved && sinceMs < HEAD_KEEP_MS) return;
    if (!send({ cmd: "head_pose", ts_ms: Date.now(), left_deg: tenth(turn.leftDeg), up_deg: tenth(turn.upDeg) })) return;
    sent = turn;
    sentAtMs = nowMs;
  };
}
