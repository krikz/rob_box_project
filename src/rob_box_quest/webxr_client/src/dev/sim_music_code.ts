// Мок-робот симулятора: живой код трека для панели «КОД» (#6949, Ж4) — как его шлёт узел консоли
// (core/music_code_feed.py): событие music_code на старте трека и на каждой смене, «не играет» — когда смолк.
//
// Строки настоящие — клубняк из диджей-сета (журнал голоса робота, 23.12.2026): прямая бочка на месте, а тарелки, бас,
// пэд и петли робот переписывает раз в шестнадцать тактов (32 с при 120). Здесь смена раз в 8 с, чтобы не ждать.
// Первый сет — на 5-й секунде второго круга «ГОЛОВЫ» (sim_mind.ts, 60 с), дальше раз в пять кругов.

import { SIM_MIND_CYCLE_S } from "./sim_mind";

export const SIM_MUSIC_START_S = SIM_MIND_CYCLE_S + 5;
export const SIM_MUSIC_EVERY_S = 5 * SIM_MIND_CYCLE_S;
export const SIM_MUSIC_STEP_S = 8;

const FIRST_LINES: readonly string[] = [
  "Clock.bpm = 120",
  'd1 >> play("X...X...X...X...")',
  'd2 >> play("X.XxX.X.X.XxX.X.")  # кит ride',
  'd3 >> play("....X.......X...")',
  "p1 >> bass(rolling8, amp=0.11)",
  "p2 >> ambi(held)",
  'p3 >> blip(hook="forgotab_4")',
  "c1 >> loop('dirt_psr_21')",
  "c3 >> loop('algorave_wun_beat')",
  "c2 >> loop('dirt_tech_tn1hit3')"
];

/** Смены: часть формы и строки, которые робот переписал. */
const REWRITES: readonly { section: string; lines: readonly string[] }[] = [
  {
    section: "build",
    lines: [
      'd2 >> play("xxXxxxXxxxXxxxX.")  # кит sixteenths',
      "p1 >> jbass(offbeat, amp=0.28)",
      "p2 >> sinepad(held)",
      "c1 >> loop('dirt_psr_05')",
      "c2 >> loop('dirt_hh_hh3hit3')"
    ]
  },
  {
    section: "drop",
    lines: [
      'd2 >> play("..X..xX...X..xX.")  # кит open',
      "p1 >> jbass(rolling8, amp=0.28)",
      "p2 >> strings(held)",
      "c1 >> loop('dirt_psr_14')",
      "c2 >> loop('dirt_hh_hh3rerc2')"
    ]
  },
  {
    section: "drop~2",
    lines: [
      'd2 >> play("..X.x.Xx..X.x.X.")  # кит shuffle',
      "p1 >> bass(offbeat, amp=0.11)",
      "p2 >> ambi(held)",
      "c1 >> loop('dirt_psr_08')",
      "c3 >> loop('array_perc_break')"
    ]
  }
];

interface SimMusicCard {
  set: string;
  track: string;
  section: string;
  lines: string[];
  changed: number[];
  title: string;
}

function simCards(): SimMusicCard[] {
  const head = { set: "sim", track: "sim:01", title: "клубняк вживую · трек 1 из 3" };
  const cards: SimMusicCard[] = [{ ...head, section: "intro", lines: [...FIRST_LINES], changed: [] }];
  for (const { section, lines: rewritten } of REWRITES) {
    const lines = [...cards[cards.length - 1].lines];
    const changed = rewritten.map((text) => {
      const n = lines.findIndex((line) => line.startsWith(text.slice(0, text.indexOf(" >>") + 3)));
      lines[n] = text;
      return n;
    });
    cards.push({ ...head, section, lines, changed: changed.sort((a, b) => a - b) });
  }
  return cards;
}

export const SIM_MUSIC_CARDS: readonly SimMusicCard[] = simCards();

export class SimMusicCode {
  private sent = 0;
  private card: SimMusicCard | null = null;

  constructor(private readonly startMs: number) {}

  /** События, которым к `nowMs` пора уйти клиентам: карточки сета по очереди, за последней — «не играет». */
  due(nowMs: number): Record<string, unknown>[] {
    const out: Record<string, unknown>[] = [];
    const perSet = SIM_MUSIC_CARDS.length + 1;
    for (;;) {
      const step = this.sent % perSet;
      const setAtS = SIM_MUSIC_START_S + Math.floor(this.sent / perSet) * SIM_MUSIC_EVERY_S;
      const atMs = this.startMs + (setAtS + step * SIM_MUSIC_STEP_S) * 1000;
      if (atMs > nowMs) return out;
      this.card = step < SIM_MUSIC_CARDS.length ? SIM_MUSIC_CARDS[step] : null;
      out.push(this.snapshot(atMs));
      this.sent += 1;
    }
  }

  /** Что верно сейчас — вошедшему, как у консоли. */
  snapshot(nowMs: number): Record<string, unknown> {
    return { type: "music_code", playing: this.card !== null, ...this.card, ts_ms: nowMs };
  }
}
