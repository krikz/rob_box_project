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
  streamsTabLabel,
  streamsTargetId,
  streamsTabCenter,
  STREAMS_PANEL_ANGLE_DEG,
  STREAMS_PANEL_H_M,
  STREAMS_TAB_H_M,
  STREAMS_TAB_TARGET_ID
} from "../src/scene/streams_panel";
import { SUPERVISOR_PANEL_ANGLE_DEG } from "../src/scene/supervisor_panel";
import { VOICE_PIPELINE_ANGLE_DEG } from "../src/scene/voice_pipeline_panel";
import {
  CONSOLE_DISTANCE_M,
  CONSOLE_TOP_ELEVATION_DEG,
  OPERATOR_EYE_HEIGHT_M,
  consolePoint,
  consolePose,
  sightAngles
} from "../src/scene/console_layout";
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

describe("streams tab (VR toggle, #3150 хвост)", () => {
  it("tab id is not parsed as a panel button", () => {
    expect(parseStreamsTargetId(STREAMS_TAB_TARGET_ID)).toBeNull();
  });

  it("sits just above the console's top edge, on its plane and azimuth", () => {
    const pose = consolePose(STREAMS_PANEL_ANGLE_DEG);
    const tab = streamsTabCenter();
    const tabSight = sightAngles(tab);
    // Над верхней кромкой пульта (а не у ног под нижней)…
    expect(tabSight.elevationDeg).toBeGreaterThan(CONSOLE_TOP_ELEVATION_DEG);
    expect(tabSight.elevationDeg).toBeLessThan(CONSOLE_TOP_ELEVATION_DEG + 5);
    expect(tabSight.azimuthDeg).toBeCloseTo(STREAMS_PANEL_ANGLE_DEG, 6);
    // …вплотную: зазор между кромкой пульта и вкладкой меньше её высоты.
    const topEdge = consolePoint(pose, 0, STREAMS_PANEL_H_M / 2);
    const gap = Math.hypot(tab.x - topEdge.x, tab.y - topEdge.y, tab.z - topEdge.z) - STREAMS_TAB_H_M / 2;
    expect(gap).toBeGreaterThan(0);
    expect(gap).toBeLessThan(STREAMS_TAB_H_M);
  });

  it("the tab mesh stands where streamsTabCenter says, tilted like the console", () => {
    const p = createStreamsPanel();
    const tab = streamsTabCenter();
    expect(p.tab.position.x).toBeCloseTo(tab.x, 6);
    expect(p.tab.position.y).toBeCloseTo(tab.y, 6);
    expect(p.tab.position.z).toBeCloseTo(tab.z, 6);
    expect(p.tab.rotation.x).toBeCloseTo(p.object.rotation.x, 6);
    expect(p.tab.rotation.y).toBeCloseTo(p.object.rotation.y, 6);
    p.dispose();
  });

  it("label says what the click will do", () => {
    expect(streamsTabLabel(true)).toMatch(/скрыть/i);
    expect(streamsTabLabel(false)).toMatch(/показать/i);
  });

  it("setVisible hides the panel but the tab stays outside its group", () => {
    const p = createStreamsPanel();
    expect(p.isVisible()).toBe(true);
    p.setVisible(false);
    expect(p.isVisible()).toBe(false);
    expect(p.object.visible).toBe(false);
    // Вкладка — не потомок группы панели: скрытая панель её не прячет.
    let inside = false;
    p.object.traverse((o) => {
      if (o === p.tab) inside = true;
    });
    expect(inside).toBe(false);
    expect(p.tab.visible).toBe(true);
    p.setVisible(true);
    expect(p.object.visible).toBe(true);
    p.dispose();
  });
});
