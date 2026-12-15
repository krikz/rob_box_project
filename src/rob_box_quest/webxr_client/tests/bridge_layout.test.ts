// Раскладка мостика целиком: боковая видеопанель не закрывает крылья TARS,
// пульты (issue #5550) не закрывают экраны и друг друга, HUD-полоса не лезет
// на видео и под потолок, оболочка не заходит в рабочий объём оператора.

import { describe, it, expect } from "vitest";
import * as THREE from "three";
import {
  ARM_HUD_CANVAS_H,
  ARM_HUD_CANVAS_W,
  ARM_HUD_LABEL_PX,
  ARM_HUD_NOTE_PX,
  ARM_HUD_STATE_PX,
  ARM_HUD_TEXT_RIGHT_PAD,
  ARM_HUD_TEXT_X,
  CEILING_SCREEN_POS,
  HUD_STRIP_SLOTS,
  HUD_STRIP_Y,
  HUD_STRIP_Z,
  MAIN_SCREEN_CENTER,
  MAIN_SCREEN_SIZE,
  SIDE_PANEL_ANGLES_DEG,
  TARS_FLARE_RAD,
  TARS_PANEL_SIZE,
  TARS_WING_GAP_M,
  TARS_WING_X,
  TARS_WING_Z,
  armHudLayout,
  hudStripBezel,
  panelHalfSpanDeg,
  tarsWingSectorDeg
} from "../src/scene/captain_bridge";
import { ARM_HUD_TITLE, ARM_NOTE_LINE_CHARS, ARM_NOTE_MAX_LINES } from "../src/state/supervisor_state";
import {
  VOICE_STATE_TITLE,
  VOICE_TILE_CANVAS_H,
  VOICE_TILE_CANVAS_W,
  VOICE_TILE_STATE_PX,
  VOICE_TILE_STATE_Y,
  VOICE_TILE_TEXT_X,
  VOICE_TILE_TITLE_PX,
  VOICE_TILE_TITLE_Y
} from "../src/ui/voice_state_indicator";
import { SUPERVISOR_PANEL_ANGLE_DEG, SUPERVISOR_PANEL_H_M, SUPERVISOR_PANEL_W_M } from "../src/scene/supervisor_panel";
import { STREAMS_PANEL_ANGLE_DEG, STREAMS_PANEL_H_M, STREAMS_PANEL_W_M } from "../src/scene/streams_panel";
import { VOICE_PIPELINE_ANGLE_DEG, VOICE_PIPELINE_H_M, VOICE_PIPELINE_W_M } from "../src/scene/voice_pipeline_panel";
import { CONSOLE_FOLD_H_M, CONSOLE_SHOW_W_M, consoleFoldOffset } from "../src/scene/console_fold";
import { OPERATOR_EYE_HEIGHT_M, consolePoint, consolePose, dmm, sightAngles } from "../src/scene/console_layout";
import { bridgeShellBoxes, SHELL_HALF_D, SHELL_HALF_W, SHELL_HEIGHT } from "../src/scene/bridge_shell";

// PanelManager по умолчанию: радиус 2.0 м, панель 1.2 × 0.7 м на высоте глаз (panel_manager.ts).
const VIDEO_PANEL_RADIUS_M = 2.0;
const VIDEO_PANEL_W_M = 1.2;
const VIDEO_PANEL_H_M = 0.7;
const VIDEO_PANEL_Y_M = 1.6;

const EYE = new THREE.Vector3(0, OPERATOR_EYE_HEIGHT_M, 0);
const DEG = Math.PI / 180;

/** Прямоугольник сцены как меш: по нему пускаем лучи из глаз оператора. */
function rect(name: string, width: number, height: number): THREE.Mesh {
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(width, height),
    new THREE.MeshBasicMaterial({ side: THREE.DoubleSide })
  );
  mesh.name = name;
  return mesh;
}

/** Пульт на азимуте `azimuthDeg` — в той же позе, что ставит панель. */
function consoleRect(name: string, azimuthDeg: number, width: number, height: number): THREE.Mesh {
  const pose = consolePose(azimuthDeg);
  const mesh = rect(name, width, height);
  mesh.position.set(pose.position.x, pose.position.y, pose.position.z);
  mesh.rotation.set(pose.pitchRad, pose.yawRad, 0, "YXZ");
  mesh.updateMatrixWorld(true);
  return mesh;
}

function consoles(): THREE.Mesh[] {
  return [
    consoleRect("voice", VOICE_PIPELINE_ANGLE_DEG, VOICE_PIPELINE_W_M, VOICE_PIPELINE_H_M),
    consoleRect("modes", SUPERVISOR_PANEL_ANGLE_DEG, SUPERVISOR_PANEL_W_M, SUPERVISOR_PANEL_H_M),
    consoleRect("streams", STREAMS_PANEL_ANGLE_DEG, STREAMS_PANEL_W_M, STREAMS_PANEL_H_M)
  ];
}

/**
 * Вкладки «ПОКАЗАТЬ …» (console_fold.ts): то, что остаётся от скрытого пульта —
 * на его плоскости, в правом верхнем углу.
 */
function foldTabs(): THREE.Mesh[] {
  return consoles().map((panel) => {
    const { width, height } = (panel.geometry as THREE.PlaneGeometry).parameters;
    const pose = {
      position: { x: panel.position.x, y: panel.position.y, z: panel.position.z },
      yawRad: panel.rotation.y,
      pitchRad: panel.rotation.x
    };
    const offset = consoleFoldOffset("show", width, height);
    const centre = consolePoint(pose, offset.right, offset.up);
    const mesh = rect(`${panel.name}-tab`, CONSOLE_SHOW_W_M, CONSOLE_FOLD_H_M);
    mesh.position.set(centre.x, centre.y, centre.z);
    mesh.rotation.set(pose.pitchRad, pose.yawRad, 0, "YXZ");
    mesh.updateMatrixWorld(true);
    return mesh;
  });
}

/** Боковые видеопанели в позе PanelManager по умолчанию. */
function sideVideoPanels(): THREE.Mesh[] {
  return SIDE_PANEL_ANGLES_DEG.map((angleDeg, index) => {
    const mesh = rect(`video#${index}`, VIDEO_PANEL_W_M, VIDEO_PANEL_H_M);
    mesh.position.set(
      VIDEO_PANEL_RADIUS_M * Math.sin(angleDeg * DEG),
      VIDEO_PANEL_Y_M,
      -VIDEO_PANEL_RADIUS_M * Math.cos(angleDeg * DEG)
    );
    mesh.rotation.y = Math.atan2(-Math.sin(angleDeg * DEG), Math.cos(angleDeg * DEG));
    mesh.updateMatrixWorld(true);
    return mesh;
  });
}

/** Точки на прямоугольнике (сетка n×n, включая кромки) в мировых координатах. */
function samplePoints(mesh: THREE.Mesh, n = 13): THREE.Vector3[] {
  const { width, height } = (mesh.geometry as THREE.PlaneGeometry).parameters;
  const points: THREE.Vector3[] = [];
  for (let i = 0; i < n; i += 1) {
    for (let j = 0; j < n; j += 1) {
      const local = new THREE.Vector3((i / (n - 1) - 0.5) * width, (j / (n - 1) - 0.5) * height, 0);
      points.push(local.applyMatrix4(mesh.matrixWorld));
    }
  }
  return points;
}

/** Закрывает ли `front` хоть одну точку `other`, если смотреть из глаз (или наоборот). */
function overlapInView(a: THREE.Mesh, b: THREE.Mesh): boolean {
  const raycaster = new THREE.Raycaster();
  for (const [from, onto] of [
    [a, b],
    [b, a]
  ]) {
    for (const point of samplePoints(from)) {
      raycaster.set(EYE, point.clone().sub(EYE).normalize());
      if (raycaster.intersectObject(onto, false).length > 0) return true;
    }
  }
  return false;
}

/**
 * Под каким возвышением из глаз видна нижняя кромка рамки экрана на азимуте
 * `azimuthDeg`: экран-стена или крыло TARS. `null` — на этом азимуте экрана нет.
 */
function screenLowerEdgeDeg(azimuthDeg: number): number | null {
  const FRAME_M = 0.05;
  const bottomY = MAIN_SCREEN_CENTER.y - MAIN_SCREEN_SIZE.height / 2 - FRAME_M;
  const dirX = Math.sin(azimuthDeg * DEG);
  const dirZ = -Math.cos(azimuthDeg * DEG);
  const distances: number[] = [];
  // Экран-стена: плоскость z = MAIN_SCREEN_CENTER.z.
  if (dirZ < 0) {
    const s = MAIN_SCREEN_CENTER.z / dirZ;
    if (Math.abs(s * dirX) <= MAIN_SCREEN_SIZE.width / 2 + FRAME_M) distances.push(s);
  }
  // Крылья: отрезок от шарнира вдоль отгиба, длиной в ширину панели (с рамкой).
  for (const side of [1, -1]) {
    const hingeX = side * (MAIN_SCREEN_SIZE.width / 2 + TARS_WING_GAP_M);
    const hingeZ = MAIN_SCREEN_CENTER.z;
    const alongX = side * Math.cos(TARS_FLARE_RAD);
    const alongZ = Math.sin(TARS_FLARE_RAD);
    // hinge + t·along = s·dir
    const det = alongX * -dirZ - alongZ * -dirX;
    if (Math.abs(det) < 1e-9) continue;
    const t = (-hingeX * -dirZ + hingeZ * -dirX) / det;
    const s = dirX !== 0 ? (hingeX + t * alongX) / dirX : (hingeZ + t * alongZ) / dirZ;
    if (s > 0 && t >= -FRAME_M && t <= TARS_PANEL_SIZE.width + FRAME_M) distances.push(s);
  }
  if (distances.length === 0) return null;
  // Ближний экран виден ниже всех — под него пульт и должен уместиться.
  return Math.min(...distances.map((s) => Math.atan2(bottomY - OPERATOR_EYE_HEIGHT_M, s) / DEG));
}

describe("TARS wing sector", () => {
  it("covers the flared wing from the main-screen edge to its far edge", () => {
    const s = tarsWingSectorDeg();
    // Шарнир крыла (2.6, −3.9) — 0.2 м от кромки главного — ≈ 33.7°, дальняя кромка ≈ 87.7°.
    expect(s.min).toBeCloseTo(33.7, 0);
    expect(s.max).toBeCloseTo(87.7, 0);
  });
});

describe("TARS wings vs main screen", () => {
  // Рамка главного экрана выступает за видео примерно на 0.05 м.
  const FRAME_MARGIN_M = 0.05;
  const MIN_VISIBLE_GAP_M = 0.15;

  /** Вид сверху: отрезок крыла в XZ (центр ± половина ширины вдоль отгиба). */
  function wingSegment(side: 1 | -1): { x0: number; x1: number; z0: number; z1: number } {
    const hw = TARS_PANEL_SIZE.width / 2;
    const dx = hw * Math.cos(TARS_FLARE_RAD);
    const dz = hw * Math.sin(TARS_FLARE_RAD);
    const cx = side * TARS_WING_X;
    return { x0: cx - dx, x1: cx + dx, z0: TARS_WING_Z - dz, z1: TARS_WING_Z + dz };
  }

  it.each([1, -1] as const)("side %i: bbox крыла не пересекает bbox главного экрана, зазор >= порога", (side) => {
    const seg = wingSegment(side);
    const wingMinAbsX = Math.min(Math.abs(seg.x0), Math.abs(seg.x1));
    const mainHalfW = MAIN_SCREEN_SIZE.width / 2;
    const gapToVideo = wingMinAbsX - mainHalfW;
    expect(gapToVideo).toBeGreaterThan(0);
    expect(gapToVideo).toBeCloseTo(TARS_WING_GAP_M, 6);
    // Зазор до рамки, а не только до видео.
    expect(gapToVideo - FRAME_MARGIN_M).toBeGreaterThanOrEqual(MIN_VISIBLE_GAP_M);
  });

  it("крылья симметричны и не выходят за боковые стены оболочки", () => {
    const l = wingSegment(-1);
    const r = wingSegment(1);
    expect(r.x1).toBeCloseTo(-l.x0, 6);
    expect(Math.abs(r.x1)).toBeLessThan(SHELL_HALF_W);
    expect(Math.max(r.z0, r.z1)).toBeLessThan(SHELL_HALF_D);
  });

  it("сектор крыла начинается за краем главного экрана (не заходит на видео)", () => {
    const screenEdgeAz =
      (Math.atan2(MAIN_SCREEN_SIZE.width / 2, -MAIN_SCREEN_CENTER.z) * 180) / Math.PI;
    expect(tarsWingSectorDeg().min).toBeGreaterThan(screenEdgeAz);
  });
});

describe("side video panels", () => {
  it("never cover a TARS wing (outside its azimuth sector)", () => {
    const wing = tarsWingSectorDeg();
    const half = panelHalfSpanDeg(VIDEO_PANEL_W_M, VIDEO_PANEL_RADIUS_M);
    for (const angleDeg of SIDE_PANEL_ANGLES_DEG) {
      // Панель целиком дальше крыла по азимуту…
      expect(Math.abs(angleDeg) - half).toBeGreaterThan(wing.max);
      // …и не уходит за спину (180°) — её ещё видно поворотом головы.
      expect(Math.abs(angleDeg) + half).toBeLessThan(180);
    }
  });

  it("depth sits next to TARS2 (right)", () => {
    for (const angleDeg of SIDE_PANEL_ANGLES_DEG) expect(angleDeg).toBeGreaterThan(0);
  });
});

describe("consoles (issue #5550)", () => {
  /** Запас между верхом пульта и рамкой экрана над ним, градусы возвышения. */
  const SCREEN_CLEARANCE_DEG = 1;

  it("the screen lower edge is where the scene puts it", () => {
    // Середина экрана-стены: низ рамки 0.10 м, 3.9 м от глаз.
    expect(screenLowerEdgeDeg(0)).toBeCloseTo(-21.04, 1);
    // Между экраном-стеной и крылом — щель, экрана нет.
    expect(screenLowerEdgeDeg(32.8)).toBeNull();
    // Дальняя кромка крыла: ≈ 5.7 м от глаз.
    expect(screenLowerEdgeDeg(87)).toBeCloseTo(-14.9, 0);
    // За крылом экранов нет.
    expect(screenLowerEdgeDeg(100)).toBeNull();
  });

  it("stay below the wall screen and the TARS wings, corners included — folded to a tab as well", () => {
    for (const mesh of [...consoles(), ...foldTabs()]) {
      for (const point of samplePoints(mesh)) {
        const sight = sightAngles(point);
        const screenEdge = screenLowerEdgeDeg(sight.azimuthDeg);
        if (screenEdge === null) continue;
        expect(
          sight.elevationDeg,
          `${mesh.name}: точка на азимуте ${sight.azimuthDeg.toFixed(1)}° закрывает экран`
        ).toBeLessThan(screenEdge - SCREEN_CLEARANCE_DEG);
      }
    }
  });

  it("do not overlap each other or the side video panel in the operator's view", () => {
    const meshes = [...consoles(), ...sideVideoPanels()];
    for (let i = 0; i < meshes.length; i += 1) {
      for (let j = i + 1; j < meshes.length; j += 1) {
        expect(overlapInView(meshes[i], meshes[j]), `${meshes[i].name} ↔ ${meshes[j].name}`).toBe(false);
      }
    }
  });

  it("a folded console frees the floor: its tab covers a small part of what the console covered", () => {
    // Вкладка стоит внутри прямоугольника пульта (console_fold.test.ts), поэтому
    // соседей и экраны не закрывает; от пульта остаётся меньше одной десятой.
    const tabArea = CONSOLE_SHOW_W_M * CONSOLE_FOLD_H_M;
    for (const panel of consoles()) {
      const { width, height } = (panel.geometry as THREE.PlaneGeometry).parameters;
      expect(tabArea / (width * height), panel.name).toBeLessThan(0.1);
    }
    const tabs = foldTabs();
    for (let i = 0; i < tabs.length; i += 1) {
      for (let j = i + 1; j < tabs.length; j += 1) {
        expect(overlapInView(tabs[i], tabs[j]), `${tabs[i].name} ↔ ${tabs[j].name}`).toBe(false);
      }
    }
  });

  it("would overlap if all three stood in a row 38° apart (why streams moved to the side)", () => {
    const modes = consoleRect("modes", 38, SUPERVISOR_PANEL_W_M, SUPERVISOR_PANEL_H_M);
    const neighbour = consoleRect("streams", 76, STREAMS_PANEL_W_M, STREAMS_PANEL_H_M);
    expect(overlapInView(modes, neighbour)).toBe(true);
  });

  it("leave the centre free: the floor ahead with the map, lidar and nav goal", () => {
    for (const mesh of consoles()) {
      for (const point of samplePoints(mesh)) {
        const sight = sightAngles(point);
        // У нижней кромки пульты сходятся к центру сильнее всего.
        expect(Math.abs(sight.azimuthDeg), mesh.name).toBeGreaterThan(8);
      }
    }
    // У верхней кромки (взгляд вперёд-вниз, 3–4 м перед роботом) — шире.
    const pose = consolePose(SUPERVISOR_PANEL_ANGLE_DEG);
    const topLeft = new THREE.Vector3(-SUPERVISOR_PANEL_W_M / 2, SUPERVISOR_PANEL_H_M / 2, 0)
      .applyEuler(new THREE.Euler(pose.pitchRad, pose.yawRad, 0, "YXZ"))
      .add(new THREE.Vector3(pose.position.x, pose.position.y, pose.position.z));
    expect(sightAngles(topLeft).azimuthDeg).toBeGreaterThan(20);
  });

  it("speech is on the left under TARS1, control on the right under TARS2", () => {
    expect(VOICE_PIPELINE_ANGLE_DEG).toBeLessThan(0);
    expect(SUPERVISOR_PANEL_ANGLE_DEG).toBe(-VOICE_PIPELINE_ANGLE_DEG);
    expect(STREAMS_PANEL_ANGLE_DEG).toBeGreaterThan(SUPERVISOR_PANEL_ANGLE_DEG);
    const wing = tarsWingSectorDeg();
    expect(Math.abs(VOICE_PIPELINE_ANGLE_DEG)).toBeGreaterThan(wing.min);
    expect(Math.abs(VOICE_PIPELINE_ANGLE_DEG)).toBeLessThan(wing.max);
  });
});

describe("TELEOP tile: the state and the reason are readable from the operator's place (issue #5550)", () => {
  const slot = HUD_STRIP_SLOTS.arm;
  // Оператор стоит в начале координат, глаза на OPERATOR_EYE_HEIGHT_M; плитка — в шапке над экраном-стеной.
  const distance = Math.hypot(slot.x, HUD_STRIP_Y - OPERATOR_EYE_HEIGHT_M, HUD_STRIP_Z);
  const metresPerPx = slot.width / ARM_HUD_CANVAS_W;
  const textDmm = (px: number) => dmm(px * metresPerPx, distance);

  it("the canvas keeps the proportions of the sprite", () => {
    expect(ARM_HUD_CANVAS_W / ARM_HUD_CANVAS_H).toBeCloseTo(slot.width / slot.height, 2);
  });

  it("the state word is at least 20 dmm", () => {
    expect(textDmm(ARM_HUD_STATE_PX)).toBeGreaterThanOrEqual(20);
  });

  it("the reason line is at least 20 dmm — it was 10 dmm as a single 30 px line", () => {
    expect(textDmm(ARM_HUD_NOTE_PX)).toBeGreaterThanOrEqual(20);
    expect(textDmm(30)).toBeLessThan(11);
  });

  it("a full reason line fits the tile at that size (monospace advance 0.6 em)", () => {
    const room = ARM_HUD_CANVAS_W - ARM_HUD_TEXT_X - ARM_HUD_TEXT_RIGHT_PAD;
    expect(ARM_NOTE_LINE_CHARS * 0.6 * ARM_HUD_NOTE_PX).toBeLessThanOrEqual(room);
  });

  it("the tile label is at least 20 dmm — at 30 px it was 10 dmm, and «ВЫКЛ» without it says nothing (issue #5837)", () => {
    expect(textDmm(ARM_HUD_LABEL_PX)).toBeGreaterThanOrEqual(20);
    expect(textDmm(30)).toBeLessThan(11);
    const room = ARM_HUD_CANVAS_W - ARM_HUD_TEXT_X - ARM_HUD_TEXT_RIGHT_PAD;
    expect(ARM_HUD_TITLE.length * 0.6 * ARM_HUD_LABEL_PX).toBeLessThanOrEqual(room);
  });

  it("without a reason the tile shows the label and the state; they do not overlap and stay inside", () => {
    const layout = armHudLayout(0);
    expect(layout.labelY).not.toBeNull();
    expect(layout.noteYs).toEqual([]);
    expect(layout.labelY! - ARM_HUD_LABEL_PX / 2).toBeGreaterThanOrEqual(0);
    expect(layout.stateY + ARM_HUD_STATE_PX / 2).toBeLessThanOrEqual(ARM_HUD_CANVAS_H);
    expect(layout.stateY - ARM_HUD_STATE_PX / 2).toBeGreaterThan(layout.labelY! + ARM_HUD_LABEL_PX / 2);
  });

  it("with a reason the state and every reason line stay inside the tile and do not overlap", () => {
    for (let lines = 1; lines <= ARM_NOTE_MAX_LINES; lines += 1) {
      const layout = armHudLayout(lines);
      expect(layout.labelY).toBeNull();
      expect(layout.noteYs).toHaveLength(lines);
      expect(layout.stateY - ARM_HUD_STATE_PX / 2).toBeGreaterThanOrEqual(0);
      let bottom = layout.stateY + ARM_HUD_STATE_PX / 2;
      for (const y of layout.noteYs) {
        expect(y - ARM_HUD_NOTE_PX / 2).toBeGreaterThanOrEqual(bottom);
        bottom = y + ARM_HUD_NOTE_PX / 2;
      }
      expect(bottom).toBeLessThanOrEqual(ARM_HUD_CANVAS_H);
    }
  });
});

describe("«ДИАЛОГ» tile: the label and the state are readable from the operator's place (issue #5837)", () => {
  const slot = HUD_STRIP_SLOTS.voice;
  const distance = Math.hypot(slot.x, HUD_STRIP_Y - OPERATOR_EYE_HEIGHT_M, HUD_STRIP_Z);
  const textDmm = (px: number) => dmm((px * slot.width) / VOICE_TILE_CANVAS_W, distance);

  it("the canvas keeps the proportions of the sprite", () => {
    expect(VOICE_TILE_CANVAS_W / VOICE_TILE_CANVAS_H).toBeCloseTo(slot.width / slot.height, 2);
  });

  it("the label and the state are at least 20 dmm — the label was 10 dmm at 30 px", () => {
    expect(textDmm(VOICE_TILE_TITLE_PX)).toBeGreaterThanOrEqual(20);
    expect(textDmm(VOICE_TILE_STATE_PX)).toBeGreaterThanOrEqual(20);
    expect(textDmm(30)).toBeLessThan(11);
  });

  it("the label fits the tile; the label and the state do not overlap and stay inside", () => {
    expect(VOICE_STATE_TITLE.length * 0.6 * VOICE_TILE_TITLE_PX).toBeLessThanOrEqual(VOICE_TILE_CANVAS_W - VOICE_TILE_TEXT_X - 16);
    expect(VOICE_TILE_TITLE_Y - VOICE_TILE_TITLE_PX / 2).toBeGreaterThanOrEqual(0);
    expect(VOICE_TILE_STATE_Y - VOICE_TILE_STATE_PX / 2).toBeGreaterThan(VOICE_TILE_TITLE_Y + VOICE_TILE_TITLE_PX / 2);
    expect(VOICE_TILE_STATE_Y + VOICE_TILE_STATE_PX / 2).toBeLessThanOrEqual(VOICE_TILE_CANVAS_H);
  });
});

describe("HUD strip", () => {
  const screenTop = MAIN_SCREEN_CENTER.y + MAIN_SCREEN_SIZE.height / 2;
  const slots = Object.values(HUD_STRIP_SLOTS);

  it("sits above the wall-screen video and its frame (frame top ≈ 3.04 m)", () => {
    for (const s of slots) {
      expect(HUD_STRIP_Y - s.height / 2).toBeGreaterThan(screenTop + 0.2);
    }
  });

  it("stays under the shell ceiling beams", () => {
    for (const s of slots) {
      expect(HUD_STRIP_Y + s.height / 2).toBeLessThan(SHELL_HEIGHT - 0.16);
    }
  });

  it("slots do not overlap and stay within the wall-screen width", () => {
    const sorted = [...slots].sort((a, b) => a.x - b.x);
    for (let i = 1; i < sorted.length; i += 1) {
      const prevRight = sorted[i - 1].x + sorted[i - 1].width / 2;
      const left = sorted[i].x - sorted[i].width / 2;
      expect(left).toBeGreaterThan(prevRight);
    }
    const bz = hudStripBezel();
    expect(bz.width).toBeLessThanOrEqual(MAIN_SCREEN_SIZE.width + 0.01);
  });

  it("is not hidden by the ceiling screen", () => {
    // Потолочный экран висит над оператором (z = 0), полоса — у стены.
    expect(Math.abs(CEILING_SCREEN_POS.z - MAIN_SCREEN_CENTER.z)).toBeGreaterThan(3);
  });
});

describe("bridge shell", () => {
  const boxes = bridgeShellBoxes({ hudBezel: hudStripBezel() });

  it("keeps out of the operator's working volume", () => {
    // Всё, что ближе стен комнаты, — выше 3 м (шапка, подложка HUD, потолок):
    // панели, крылья TARS и видео стоят внутри |x| < 5.5, |z| < 4.3, y < 3.
    for (const b of boxes) {
      const nearWall =
        Math.abs(b.center.x) > SHELL_HALF_W - 0.3 || Math.abs(b.center.z) > SHELL_HALF_D - 0.3;
      const aboveWork = b.center.y - b.size.y / 2 >= 3.0;
      expect(nearWall || aboveWork, JSON.stringify(b.center)).toBe(true);
    }
  });

  it("encloses the sides and the back (walls on x = ±W and z = +D)", () => {
    const tall = boxes.filter((b) => b.size.y >= SHELL_HEIGHT - 0.01 && b.layer === "solid");
    expect(tall.some((b) => b.center.x < -SHELL_HALF_W + 0.3)).toBe(true);
    expect(tall.some((b) => b.center.x > SHELL_HALF_W - 0.3)).toBe(true);
    expect(tall.some((b) => b.center.z > SHELL_HALF_D - 0.3)).toBe(true);
  });

  it("stays light for Quest (few hundred boxes → two merged meshes)", () => {
    expect(boxes.length).toBeLessThan(300);
    expect(new Set(boxes.map((b) => b.layer))).toEqual(new Set(["solid", "glow"]));
  });
});

describe("bridge shell in the open space (issue #5663)", () => {
  const bezel = hudStripBezel();
  const open = bridgeShellBoxes({ hudBezel: bezel, enclosure: false });

  it("has no walls and no ceiling: nothing tall, nothing at the room border, nothing overhead", () => {
    for (const b of open) {
      expect(b.size.y, JSON.stringify(b.center)).toBeLessThan(1);
      expect(Math.abs(b.center.x)).toBeLessThan(SHELL_HALF_W - 0.5);
      expect(b.center.z).toBeLessThan(0);
      expect(b.center.y).toBeLessThan(SHELL_HEIGHT);
    }
  });

  it("keeps only the plate behind the HUD strip", () => {
    expect(open.length).toBe(3);
    for (const b of open) {
      expect(Math.abs(b.center.y - bezel.center.y)).toBeLessThanOrEqual(bezel.height / 2 + 0.06);
      expect(b.center.z).toBeLessThan(bezel.center.z);
    }
  });

  it("without the HUD strip the open shell is empty", () => {
    expect(bridgeShellBoxes({ enclosure: false })).toEqual([]);
  });

  it("the room is still the default of the shell builder (вид «room»)", () => {
    expect(bridgeShellBoxes({ hudBezel: bezel }).length).toBeGreaterThan(open.length + 50);
  });
});
