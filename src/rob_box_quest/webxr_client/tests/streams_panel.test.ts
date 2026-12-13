// Панель «ПОТОКИ» (issue #3150): разбор id целей, раскладка, форматирование,
// пересборка хит-мешей при смене набора потоков.
//
// jsdom не реализует canvas.getContext — ставим заглушку, как в
// tars1_text_panel.test.ts.

import { describe, it, expect, beforeAll } from "vitest";
import {
  computeStreamsLayout,
  createStreamsPanel,
  formatKbps,
  formatRate,
  parseStreamsTargetId,
  streamsTargetId,
  STREAMS_FONT_PX,
  STREAMS_PANEL_ANGLE_DEG,
  STREAMS_PANEL_H_M,
  STREAMS_PANEL_W_M
} from "../src/scene/streams_panel";
import { SUPERVISOR_PANEL_ANGLE_DEG } from "../src/scene/supervisor_panel";
import { VOICE_PIPELINE_ANGLE_DEG } from "../src/scene/voice_pipeline_panel";
import { consoleFoldTargetId, consoleHideRectPx } from "../src/scene/console_fold";
import { CONSOLE_DISTANCE_M, OPERATOR_EYE_HEIGHT_M, consolePose, dmm } from "../src/scene/console_layout";
import type { SubscriptionsView } from "../src/state/subscription_manager";

beforeAll(() => {
  const stubCtx = {
    fillStyle: "",
    font: "",
    textBaseline: "",
    fillRect: () => {},
    fillText: () => {},
    clearRect: () => {},
    strokeRect: () => {},
    measureText: (t: string) => ({ width: t.length * 7 })
  } as unknown as CanvasRenderingContext2D;
  HTMLCanvasElement.prototype.getContext = function () {
    return stubCtx;
  } as unknown as typeof HTMLCanvasElement.prototype.getContext;
});

function view(topics: string[]): SubscriptionsView {
  return {
    profile: "lan",
    totalKbps: 0,
    streams: topics.map((topic) => ({ topic, video: topic.startsWith("camera_"), enabled: true, maxHz: null, kbps: 0, fps: 0 }))
  };
}

describe("target ids", () => {
  it("round-trips all actions", () => {
    for (const a of [
      { kind: "profile", profile: "internet" },
      { kind: "toggle", topic: "camera_rear" },
      { kind: "rate", topic: "lidar_2d" }
    ] as const) {
      expect(parseStreamsTargetId(streamsTargetId(a))).toEqual(a);
    }
  });

  it("rejects foreign / malformed ids", () => {
    expect(parseStreamsTargetId("sup:mode:off")).toBeNull();
    expect(parseStreamsTargetId("str:profile:wat")).toBeNull();
    expect(parseStreamsTargetId("str:toggle:")).toBeNull();
    expect(parseStreamsTargetId("str:boom:x")).toBeNull();
    expect(parseStreamsTargetId("main_screen")).toBeNull();
  });
});

describe("layout", () => {
  it("rows fit inside the canvas and do not overlap", () => {
    const topics = ["a", "b", "c", "d", "e", "f", "g", "h"];
    const l = computeStreamsLayout(topics, 512, 640);
    expect(l.profiles).toHaveLength(4);
    for (let i = 0; i < l.rows.length; i++) {
      const r = l.rows[i];
      expect(r.toggle.y + r.toggle.h).toBeLessThanOrEqual(640);
      expect(r.toggle.x + r.toggle.w).toBeLessThan(r.rate.x);
      expect(r.rate.x + r.rate.w).toBeLessThan(r.stats.x);
      expect(r.stats.x + r.stats.w).toBeLessThanOrEqual(512);
      if (i > 0) expect(r.toggle.y).toBeGreaterThanOrEqual(l.rows[i - 1].toggle.y + l.rows[i - 1].toggle.h);
    }
    expect(l.rows[0].toggle.y).toBeGreaterThan(l.profiles[0].rect.y + l.profiles[0].rect.h);
  });

  it("is a console on the right, beyond the modes console, away from the pipeline", () => {
    // «ГОЛОС» — слева, «РЕЖИМЫ» и «ПОТОКИ» — справа, «ПОТОКИ» дальше от центра.
    expect(Math.sign(STREAMS_PANEL_ANGLE_DEG)).not.toBe(Math.sign(VOICE_PIPELINE_ANGLE_DEG));
    expect(STREAMS_PANEL_ANGLE_DEG).toBeGreaterThan(SUPERVISOR_PANEL_ANGLE_DEG);
    const pose = consolePose(STREAMS_PANEL_ANGLE_DEG);
    expect(pose.position.x).toBeGreaterThan(0);
    // Пульт в 1,2 м от глаз — а не в 2,4 м за спиной, как раньше.
    expect(Math.hypot(pose.position.x, pose.position.y - OPERATOR_EYE_HEIGHT_M, pose.position.z)).toBeCloseTo(
      CONSOLE_DISTANCE_M,
      6
    );
  });
});

describe("ergonomics on the console (issue #5550, этап 3)", () => {
  const W = 512;
  const H = 640;
  // Столько строк у пульта сегодня: три камеры и пять слоёв пола (main.ts).
  // Служебные потоки robot_status и voice_state подписаны всегда и строк не
  // занимают (issue #5660): с десятью строками цель была бы 53 dmm.
  const TOPICS = [
    "camera_rear",
    "camera_ceiling",
    "camera_oak_depth",
    "lidar_2d",
    "map_2d",
    "nav_path",
    "nav_local_path",
    "costmap_local"
  ];
  const dmmPerPx = dmm(STREAMS_PANEL_H_M / H, CONSOLE_DISTANCE_M);
  const layout = computeStreamsLayout(TOPICS, W, H);
  const targets = [
    ...layout.profiles.map((p) => ({ name: `профиль ${p.profile}`, hit: p.hit, drawn: p.rect })),
    ...layout.rows.flatMap((row) => [
      { name: `вкл/выкл ${row.topic}`, hit: row.toggleHit, drawn: row.toggle },
      { name: `частота ${row.topic}`, hit: row.rateHit, drawn: row.rate }
    ])
  ];

  it("every target is at least 64 dmm in both directions with eight streams", () => {
    expect(targets).toHaveLength(4 + 8 * 2);
    for (const { name, hit } of targets) {
      expect(hit.h * dmmPerPx, `${name}: высота`).toBeGreaterThanOrEqual(64);
      expect(hit.w * dmmPerPx, `${name}: ширина`).toBeGreaterThanOrEqual(64);
    }
  });

  it("a drawn button lies inside its target, and the target stays on the canvas", () => {
    for (const { name, hit, drawn } of targets) {
      expect(hit.x, name).toBeLessThanOrEqual(drawn.x);
      expect(hit.y, name).toBeLessThanOrEqual(drawn.y);
      expect(hit.x + hit.w, name).toBeGreaterThanOrEqual(drawn.x + drawn.w);
      expect(hit.y + hit.h, name).toBeGreaterThanOrEqual(drawn.y + drawn.h);
      expect(hit.x, name).toBeGreaterThanOrEqual(0);
      expect(hit.y, name).toBeGreaterThanOrEqual(0);
      expect(hit.x + hit.w, name).toBeLessThanOrEqual(W);
      expect(hit.y + hit.h, name).toBeLessThanOrEqual(H);
    }
  });

  it("targets do not overlap each other or the hide button", () => {
    const hide = consoleHideRectPx(W, H, STREAMS_PANEL_W_M, STREAMS_PANEL_H_M);
    const all = [...targets.map((t) => ({ name: t.name, rect: t.hit })), { name: "«СКРЫТЬ»", rect: hide }];
    for (let i = 0; i < all.length; i += 1) {
      for (let j = i + 1; j < all.length; j += 1) {
        const a = all[i].rect;
        const b = all[j].rect;
        const apart =
          a.x + a.w <= b.x + 1e-9 || b.x + b.w <= a.x + 1e-9 || a.y + a.h <= b.y + 1e-9 || b.y + b.h <= a.y + 1e-9;
        expect(apart, `${all[i].name} ↔ ${all[j].name}`).toBe(true);
      }
    }
  });

  it("all text is at least 20 dmm", () => {
    for (const [name, px] of Object.entries(STREAMS_FONT_PX)) {
      expect(px * dmmPerPx, name).toBeGreaterThanOrEqual(20);
    }
  });

  it("the longest stream name and the widest traffic figure fit their columns", () => {
    // Моноширинный шрифт: знак — 0,6 кегля.
    const charW = (px: number): number => px * 0.6;
    const row = layout.rows[0];
    const longestName = "● person_detections"; // самое длинное имя в каталоге потоков
    expect(longestName.length * charW(STREAMS_FONT_PX.button)).toBeLessThanOrEqual(row.toggle.w - 16);
    expect("15 Гц".length * charW(STREAMS_FONT_PX.button)).toBeLessThanOrEqual(row.rate.w - 16);
    for (const figure of [formatKbps(999), formatKbps(12_300), "29.9 fps"]) {
      expect(figure.length * charW(STREAMS_FONT_PX.stats), figure).toBeLessThanOrEqual(row.stats.w);
    }
  });

  it("two lines of traffic figures fit the height of a row", () => {
    const row = layout.rows[0];
    expect(2 * STREAMS_FONT_PX.stats).toBeLessThanOrEqual(row.stats.h - 8);
  });

  it("with fewer streams the row grows to the full 64 px step", () => {
    const five = computeStreamsLayout(TOPICS.slice(0, 5), W, H);
    expect(five.rows[0].toggleHit.h).toBe(64);
    expect(five.rows[0].toggle.h).toBe(60);
  });
});

describe("format", () => {
  it("kbps", () => {
    expect(formatKbps(0)).toBe("0 кбит/с");
    expect(formatKbps(3.24)).toBe("3.2 кбит/с");
    expect(formatKbps(512.4)).toBe("512 кбит/с");
    expect(formatKbps(2500)).toBe("2.5 Мбит/с");
    expect(formatKbps(Number.NaN)).toBe("0 кбит/с");
  });
  it("rate", () => {
    expect(formatRate(null)).toBe("макс");
    expect(formatRate(5)).toBe("5 Гц");
  });
});

describe("createStreamsPanel", () => {
  it("builds profile + per-stream targets, rebuilds only when topics change", () => {
    const p = createStreamsPanel();
    expect(p.render(view(["camera_rear", "lidar_2d"]))).toBe(true);
    const ids = p.targets().map((t) => t.id).sort();
    expect(ids).toEqual(
      [
        "str:profile:lan",
        "str:profile:internet",
        "str:profile:minimum",
        "str:profile:custom",
        "str:toggle:camera_rear",
        "str:rate:camera_rear",
        "str:toggle:lidar_2d",
        "str:rate:lidar_2d"
      ].sort()
    );
    expect(p.render(view(["camera_rear", "lidar_2d"]))).toBe(false);
    expect(p.render(view(["camera_front", "lidar_2d"]))).toBe(true);
    expect(p.targets().map((t) => t.id)).toContain("str:toggle:camera_front");
    p.dispose();
  });
});

describe("hide / show (в шлеме — console_fold.ts, #3150 хвост и #5550)", () => {
  it("fold target ids are not parsed as panel buttons", () => {
    expect(parseStreamsTargetId(consoleFoldTargetId("streams", "hide"))).toBeNull();
    expect(parseStreamsTargetId(consoleFoldTargetId("streams", "show"))).toBeNull();
  });

  it("setVisible hides the whole console group and shows it again", () => {
    const p = createStreamsPanel();
    expect(p.isVisible()).toBe(true);
    p.setVisible(false);
    expect(p.isVisible()).toBe(false);
    expect(p.object.visible).toBe(false);
    p.setVisible(true);
    expect(p.object.visible).toBe(true);
    p.dispose();
  });
});
