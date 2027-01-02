import { describe, expect, it } from "vitest";
import { createHeadSender, HEAD_KEEP_MS, HEAD_SEND_MS, headTurn } from "../src/input/head_pose";
import type { HeadPoseCmd } from "../src/wire/protocol_generated";

/** Поворот вокруг оси на угол, градусы: Y вверх, X вправо, Z на оператора. */
function around(axis: "x" | "y" | "z", degrees: number): { x: number; y: number; z: number; w: number } {
  const half = (degrees * Math.PI) / 360;
  return { x: 0, y: 0, z: 0, w: Math.cos(half), [axis]: Math.sin(half) };
}

describe("headTurn", () => {
  it("прямо, влево, вправо, вверх", () => {
    expect(headTurn(around("y", 0)).leftDeg).toBeCloseTo(0);
    expect(headTurn(around("y", 40)).leftDeg).toBeCloseTo(40);
    expect(headTurn(around("y", -75)).leftDeg).toBeCloseTo(-75);
    expect(headTurn(around("y", 170)).leftDeg).toBeCloseTo(170);
    expect(headTurn(around("x", 25)).upDeg).toBeCloseTo(25);
    expect(headTurn(around("x", -30)).upDeg).toBeCloseTo(-30);
  });

  it("голова к плечу взгляд не уводит", () => {
    const turn = headTurn(around("z", 35));
    expect(turn.leftDeg).toBeCloseTo(0);
    expect(turn.upDeg).toBeCloseTo(0);
  });

  it("поворот и наклон вместе не мешают друг другу", () => {
    const yaw = around("y", 30);
    const pitch = around("x", 20);
    const both = {
      x: yaw.w * pitch.x,
      y: yaw.y * pitch.w,
      z: -yaw.y * pitch.x,
      w: yaw.w * pitch.w
    };
    const turn = headTurn(both);
    expect(turn.leftDeg).toBeCloseTo(30);
    expect(turn.upDeg).toBeCloseTo(20);
  });
});

describe("createHeadSender", () => {
  function run(turns: (ms: number) => { leftDeg: number; upDeg: number }, forMs: number, link = (): boolean => true): HeadPoseCmd[] {
    const sent: HeadPoseCmd[] = [];
    const tick = createHeadSender((cmd) => {
      if (!link()) return false;
      sent.push(cmd);
      return true;
    });
    for (let ms = 0; ms <= forMs; ms += 1000 / 90) tick(turns(ms), ms);
    return sent;
  }

  it("голова крутится — не чаще десяти раз в секунду", () => {
    const sent = run((ms) => ({ leftDeg: ms / 10, upDeg: 0 }), 1000);
    expect(sent.length).toBeGreaterThanOrEqual(9);
    expect(sent.length).toBeLessThanOrEqual(1000 / HEAD_SEND_MS + 1);
  });

  it("голова стоит — напоминаем дважды в секунду, дрожь не в счёт", () => {
    const sent = run((ms) => ({ leftDeg: 10 + Math.sin(ms), upDeg: 0 }), 3000);
    expect(sent.length).toBeLessThanOrEqual(3000 / HEAD_KEEP_MS + 1);
    expect(sent.length).toBeGreaterThanOrEqual(5);
  });

  it("связи нет — не запоминаем как отправленное: вернулась — уходит сразу", () => {
    let up = false;
    const sent = run((ms) => {
      up = ms > 200;
      return { leftDeg: 15.04, upDeg: -3.27 };
    }, 220, () => up);
    expect(sent).toHaveLength(1);
    expect(sent[0]).toMatchObject({ cmd: "head_pose", left_deg: 15, up_deg: -3.3 });
  });
});
