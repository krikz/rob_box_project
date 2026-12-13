// voice_pipeline_panel: pure-логика (без Three.js).
// Формат-разбор, геометрия раскладки и hit-test — детерминированные
// функции; render/WebGL не тестируем (jsdom не даёт WebGL, как в
// supervisor_panel.test.ts и status_hud.test.ts).

import { describe, it, expect } from "vitest";
import {
  CANVAS_H,
  CANVAS_W,
  FALLBACK_PRESETS,
  LANG_LABELS,
  LANG_ORDER,
  LLM_TARGET_ID,
  PRESET_ORDER,
  STYLE_OFF_TARGET_ID,
  PIPELINE_DESIGN_CANVAS_H,
  PIPELINE_DRAG_TARGET_ID,
  PIPELINE_FONT_PX,
  STT_TARGET_ID,
  TTS_TARGET_ID,
  computePipelineLayout,
  hitTest,
  langTargetId,
  parsePipelineTargetId,
  pipelineCanvasHeight,
  presetTargetId,
  renderHud,
  VOICE_PIPELINE_ANGLE_DEG,
  VOICE_PIPELINE_H_M,
  VOICE_PIPELINE_W_M
} from "../src/scene/voice_pipeline_panel";
import { CONSOLE_DISTANCE_M, CONSOLE_HEIGHT_M, consolePose, dmm, sightAngles } from "../src/scene/console_layout";
import type { VoiceLanguage, VoicePreset } from "../src/wire/messages";

describe("renderHud", () => {
  it("пусто → ST:--", () => {
    expect(renderHud(null, null)).toBe("ST:--");
  });
  it("пресет без языка → ST:LENIN", () => {
    expect(renderHud("lenin", null)).toBe("ST:LENIN");
  });
  it("пресет + язык → ST:LENIN@RU", () => {
    expect(renderHud("lenin", "ru")).toBe("ST:LENIN@RU");
  });
  it("legacy-пресет тоже апперкейсится", () => {
    expect(renderHud("Lenin" as VoicePreset, "ru")).toBe("ST:LENIN@RU");
  });
});

describe("parsePipelineTargetId", () => {
  it("stt / llm / tts", () => {
    expect(parsePipelineTargetId(STT_TARGET_ID)).toEqual({ kind: "stt" });
    expect(parsePipelineTargetId(LLM_TARGET_ID)).toEqual({ kind: "llm" });
    expect(parsePipelineTargetId(TTS_TARGET_ID)).toEqual({ kind: "tts" });
  });
  it("preset", () => {
    expect(parsePipelineTargetId(presetTargetId("lenin"))).toEqual({ kind: "preset", preset: "lenin" });
  });
  it("lang", () => {
    expect(parsePipelineTargetId(langTargetId("en"))).toEqual({ kind: "lang", language: "en" });
  });
  it("чужие id → null", () => {
    expect(parsePipelineTargetId("sup:mode:mixed")).toBeNull();
    expect(parsePipelineTargetId("tts:launch")).toBeNull();
    expect(parsePipelineTargetId("panel_0")).toBeNull();
  });
  it("пустой preset/lang → null", () => {
    expect(parsePipelineTargetId("vpl:preset:")).toBeNull();
    expect(parsePipelineTargetId("vpl:lang:")).toBeNull();
  });
  it("drag-ручка не является кнопкой", () => {
    expect(PIPELINE_DRAG_TARGET_ID).toBe("vpl:drag");
    expect(parsePipelineTargetId(PIPELINE_DRAG_TARGET_ID)).toBeNull();
  });
});

describe("FALLBACK_PRESETS", () => {
  it("6 стилей с русскими именами", () => {
    expect(FALLBACK_PRESETS).toHaveLength(6);
    expect(FALLBACK_PRESETS.map((p) => p.id)).toEqual([...PRESET_ORDER]);
    expect(FALLBACK_PRESETS.find((p) => p.id === "lenin")?.name).toBe("Ленин");
  });

  it("перевода среди стилей нет: это выбор языка (issue #5680)", () => {
    expect(PRESET_ORDER).not.toContain("translate");
    expect(FALLBACK_PRESETS.map((p) => p.name)).not.toContain("Перевод");
  });
});

describe("языки вывода", () => {
  it("ru/en/fr/de/zh/hi — как в voice_presets.yaml", () => {
    expect([...LANG_ORDER]).toEqual(["ru", "en", "fr", "de", "zh", "hi"]);
  });
  it("у каждого языка есть подпись кнопки", () => {
    for (const lang of LANG_ORDER) {
      expect(LANG_LABELS[lang], `нет подписи для ${lang}`).toBeTruthy();
    }
  });
});

describe("computePipelineLayout", () => {
  const layout = computePipelineLayout(CANVAS_W);

  it("6 чипов стилей + 6 языков", () => {
    expect(layout.presetChips).toHaveLength(6);
    expect(layout.langButtons).toHaveLength(6);
  });

  it("высота канваса считается из раскладки, а не задана числом", () => {
    expect(CANVAS_H).toBe(pipelineCanvasHeight(layout));
  });

  it("все rect внутри канваса", () => {
    const rects = [
      layout.header,
      layout.progress,
      layout.stt,
      layout.llm,
      layout.tts,
      layout.sectionLabel,
      layout.noStyle.rect,
      layout.loading,
      ...layout.presetChips.map((c) => c.rect),
      ...layout.langButtons.map((b) => b.rect)
    ];
    for (const r of rects) {
      expect(r.x).toBeGreaterThanOrEqual(0);
      expect(r.y).toBeGreaterThanOrEqual(0);
      expect(r.x + r.w).toBeLessThanOrEqual(CANVAS_W + 0.001);
      expect(r.y + r.h).toBeLessThanOrEqual(CANVAS_H + 0.001);
    }
  });

  it("кнопки не наезжают друг на друга", () => {
    const boxes = [
      layout.stt,
      layout.llm,
      layout.tts,
      layout.noStyle.rect,
      ...layout.presetChips.map((c) => c.rect),
      ...layout.langButtons.map((b) => b.rect)
    ];
    for (let i = 0; i < boxes.length; i++) {
      for (let j = i + 1; j < boxes.length; j++) {
        const a = boxes[i];
        const b = boxes[j];
        const overlap = a.x < b.x + b.w && a.x + a.w > b.x && a.y < b.y + b.h && a.y + a.h > b.y;
        expect(overlap, `buttons ${i} and ${j} overlap`).toBe(false);
      }
    }
  });

  it("чипы не пересекаются между собой", () => {
    const chips = layout.presetChips;
    for (let i = 0; i < chips.length; i++) {
      for (let j = i + 1; j < chips.length; j++) {
        const a = chips[i].rect;
        const b = chips[j].rect;
        const overlap = a.x < b.x + b.w && a.x + a.w > b.x && a.y < b.y + b.h && a.y + a.h > b.y;
        expect(overlap, `chips ${i} and ${j} overlap`).toBe(false);
      }
    }
  });

  it("id чипов соответствуют порядку PRESET_ORDER", () => {
    expect(layout.presetChips.map((c) => c.buttonId)).toEqual(
      PRESET_ORDER.map((p) => `preset:${p}`)
    );
  });
});

describe("нормы пульта: размер текста и целей (issue #5550)", () => {
  const layout = computePipelineLayout(CANVAS_W);
  /** Сколько dmm в одном пикселе канваса: пульт в 1,2 м от глаз. */
  const dmmPerPx = dmm(VOICE_PIPELINE_H_M / CANVAS_H, CONSOLE_DISTANCE_M);
  const buttons: Array<[string, { x: number; y: number; w: number; h: number }]> = [
    ["stt", layout.stt],
    ["llm", layout.llm],
    ["tts", layout.tts],
    ["style_off", layout.noStyle.rect],
    ...layout.presetChips.map((c): [string, typeof c.rect] => [c.buttonId, c.rect]),
    ...layout.langButtons.map((b): [string, typeof b.rect] => [b.buttonId, b.rect])
  ];

  it("канвас 512×640: один пиксель — около 1,08 dmm", () => {
    expect(CANVAS_W).toBe(512);
    expect(CANVAS_H).toBe(PIPELINE_DESIGN_CANVAS_H);
    expect(CANVAS_H).toBe(640);
    expect(dmmPerPx).toBeCloseTo(1.076, 2);
  });

  it("каждая кнопка — цель для луча не меньше 64 dmm по высоте и по ширине", () => {
    // Было: ряды по 40–44 px на канвасе 744 px — 37–41 dmm.
    for (const [name, r] of buttons) {
      expect(r.h * dmmPerPx, `${name}: высота`).toBeGreaterThanOrEqual(64);
      expect(r.w * dmmPerPx, `${name}: ширина`).toBeGreaterThanOrEqual(64);
    }
  });

  it("весь текст — не мельче 20 dmm", () => {
    // Было: подписи 15 dmm, подсказки 11 dmm.
    for (const [name, px] of Object.entries(PIPELINE_FONT_PX)) {
      expect(px * dmmPerPx, name).toBeGreaterThanOrEqual(20);
    }
  });

  it("STT и LLM стоят в одном ряду в порядке пути реплики, выбор голоса — строкой ниже", () => {
    expect(layout.stt.y).toBe(layout.llm.y);
    expect(layout.stt.x).toBeLessThan(layout.llm.x);
    expect(layout.tts.y).toBeGreaterThanOrEqual(layout.stt.y + layout.stt.h);
    expect(layout.tts.w).toBeGreaterThan(layout.stt.w * 2);
  });

  it("«Без стиля» — первая ячейка сетки стилей, того же размера, что и стили", () => {
    const first = layout.presetChips[0].rect;
    expect(layout.noStyle.rect.y).toBe(first.y);
    expect(layout.noStyle.rect.x).toBeLessThan(first.x);
    expect(layout.noStyle.rect.w).toBeCloseTo(first.w, 6);
    expect(layout.noStyle.rect.h).toBe(first.h);
    // «Без стиля» и 6 стилей — три строки по три ячейки, в последней строке одна ячейка.
    const rows = new Set([layout.noStyle.rect.y, ...layout.presetChips.map((c) => c.rect.y)]);
    expect(rows.size).toBe(3);
  });

  it("языки стоят одним рядом под сеткой стилей", () => {
    const rowY = layout.langButtons[0].rect.y;
    for (const b of layout.langButtons) expect(b.rect.y).toBe(rowY);
    const gridBottom = Math.max(...layout.presetChips.map((c) => c.rect.y + c.rect.h));
    expect(rowY).toBeGreaterThanOrEqual(gridBottom);
  });

  it("строка «Загрузка пресетов…» не занимает своего ряда: она справа от заголовка секции", () => {
    expect(layout.loading.y).toBe(layout.sectionLabel.y);
    expect(layout.loading.x).toBeGreaterThanOrEqual(layout.sectionLabel.x + layout.sectionLabel.w);
  });
});

describe("hitTest", () => {
  const layout = computePipelineLayout(CANVAS_W);

  function center(rect: { x: number; y: number; w: number; h: number }): [number, number] {
    return [rect.x + rect.w / 2, rect.y + rect.h / 2];
  }

  it("тумблеры STT / LLM / TTS", () => {
    const [sx, sy] = center(layout.stt);
    expect(hitTest(sx / CANVAS_W, sy / CANVAS_H, layout, CANVAS_W, CANVAS_H)).toBe(STT_TARGET_ID);
    const [lx, ly] = center(layout.llm);
    expect(hitTest(lx / CANVAS_W, ly / CANVAS_H, layout, CANVAS_W, CANVAS_H)).toBe(LLM_TARGET_ID);
    const [tx, ty] = center(layout.tts);
    expect(hitTest(tx / CANVAS_W, ty / CANVAS_H, layout, CANVAS_W, CANVAS_H)).toBe(TTS_TARGET_ID);
  });

  it("чип пресета", () => {
    const chip = layout.presetChips[5]; // lenin
    const [x, y] = center(chip.rect);
    expect(hitTest(x / CANVAS_W, y / CANVAS_H, layout, CANVAS_W, CANVAS_H)).toBe(chip.id);
  });

  it("кнопка «Без стиля»", () => {
    const [x, y] = center(layout.noStyle.rect);
    expect(hitTest(x / CANVAS_W, y / CANVAS_H, layout, CANVAS_W, CANVAS_H)).toBe(
      STYLE_OFF_TARGET_ID
    );
    expect(parsePipelineTargetId(STYLE_OFF_TARGET_ID)).toEqual({ kind: "style_off" });
  });

  it("кнопка языка", () => {
    const b = layout.langButtons[4]; // zh
    const [x, y] = center(b.rect);
    expect(hitTest(x / CANVAS_W, y / CANVAS_H, layout, CANVAS_W, CANVAS_H)).toBe(b.id);
  });

  it("вне кнопок → null", () => {
    // header не кликабелен.
    const [x, y] = center(layout.header);
    expect(hitTest(x / CANVAS_W, y / CANVAS_H, layout, CANVAS_W, CANVAS_H)).toBeNull();
    // loading-строка тоже.
    const [lx, ly] = center(layout.loading);
    expect(hitTest(lx / CANVAS_W, ly / CANVAS_H, layout, CANVAS_W, CANVAS_H)).toBeNull();
  });

  it("невалидные координаты → null", () => {
    expect(hitTest(Number.NaN, 0.5, layout, CANVAS_W, CANVAS_H)).toBeNull();
    expect(hitTest(0.5, 0.5, layout, 0, CANVAS_H)).toBeNull();
    expect(hitTest(2, 0.5, layout, CANVAS_W, CANVAS_H)).toBeNull();
  });
});

describe("геометрия панели", () => {
  it("левый пульт спереди-внизу, под крылом TARS1 (issue #5550)", () => {
    // Было −100°: за пределом удобного поворота головы.
    expect(VOICE_PIPELINE_ANGLE_DEG).toBeLessThan(0);
    expect(VOICE_PIPELINE_ANGLE_DEG).toBeGreaterThanOrEqual(-45);
    const pose = consolePose(VOICE_PIPELINE_ANGLE_DEG);
    expect(pose.position.x).toBeLessThan(0);
    expect(pose.position.z).toBeLessThan(0);
    expect(sightAngles(pose.position).elevationDeg).toBeLessThan(-20);
  });

  it("высота — высота пульта, ширина — в аспекте канваса (hit-test не промахивается)", () => {
    expect(VOICE_PIPELINE_H_M).toBe(CONSOLE_HEIGHT_M);
    expect(VOICE_PIPELINE_W_M / VOICE_PIPELINE_H_M).toBeCloseTo(CANVAS_W / CANVAS_H, 6);
  });
});

describe("типы языков", () => {
  it("LANG id нормализуется в id цели", () => {
    expect(langTargetId("ru" as VoiceLanguage)).toBe("vpl:lang:ru");
  });
});
