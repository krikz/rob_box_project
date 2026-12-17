// У видеопанели мостика свой поток: меню выбора потока нет (issue #5750).
//
// Владелец, 14.12.2026: «можно выбирать разные топики, но они не работают, только глубина. Может, тогда не надо
// там выбор». Проверка показала: из четырёх вариантов меню не работал ни один — у двух потоков нет источника
// (`camera_front`, `camera_oak_color`), два других уже стоят на экране-стене и на потолке, и на боковую панель их
// кадры не шли (`ingestPanelFrame` отдаёт их экрану, на панели замирал последний кадр глубины).
//
// Мостик создаётся только с WebGL, поэтому проводку тест читает из исходников (приём main_link_loss_wiring.test.ts).
// Правило для сохранённой раскладки — чистая функция, её проверяет panel_layout_store.test.ts.

import { describe, expect, it } from "vitest";
import { existsSync, readFileSync, readdirSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import {
  CEILING_SCREEN_TOPIC,
  MAIN_SCREEN_TOPIC,
  SIDE_PANEL_TOPICS,
  STORED_PANEL_TOPICS
} from "../src/scene/captain_bridge";
import { restrictPanelTopics } from "../src/scene/panel_layout_store";

const here = dirname(fileURLToPath(import.meta.url));
const src = join(here, "..", "src");
const bridgeSource = readFileSync(join(src, "scene", "captain_bridge.ts"), "utf-8");
const mainSource = readFileSync(join(src, "main.ts"), "utf-8");

/** Исходник без комментариев: слово в пояснении не должно сходить за код. */
function codeOnly(source: string): string {
  return source
    .replace(/\/\*[\s\S]*?\*\//g, "")
    .split("\n")
    .map((line) => line.replace(/\/\/.*$/, ""))
    .join("\n");
}

/** Тело `{ ... }` сразу после первого совпадения `openPattern` (оно обязано кончаться на `{`). */
function bracedBlock(source: string, openPattern: RegExp): string {
  const match = openPattern.exec(source);
  if (!match) throw new Error(`pattern not found: ${openPattern}`);
  const start = match.index + match[0].length;
  let depth = 1;
  let index = start;
  for (; index < source.length && depth > 0; index += 1) {
    if (source[index] === "{") depth += 1;
    else if (source[index] === "}") depth -= 1;
  }
  if (depth !== 0) throw new Error(`unbalanced braces after: ${openPattern}`);
  return source.slice(start, index - 1);
}

describe("мостик: у видеопанели нет выбора потока", () => {
  const bridgeCode = codeOnly(bridgeSource);
  const mainCode = codeOnly(mainSource);

  it("модуля меню потоков нет, и никто его не подключает", () => {
    expect(existsSync(join(src, "scene", "stream_menu.ts"))).toBe(false);
    const importers = readdirSync(src, { recursive: true, encoding: "utf-8" })
      .filter((file) => file.endsWith(".ts"))
      .filter((file) => /from "[^"]*stream_menu"/.test(readFileSync(join(src, file), "utf-8")));
    expect(importers).toEqual([]);
  });

  it("нажатие лучом на видеопанель панель не выбирает и поток ей не меняет", () => {
    const onSelect = codeOnly(bracedBlock(bridgeSource, /onSelect: \(id\) => \{/));
    expect(onSelect).not.toMatch(/panelMgr\./);
    // Всё, что обработчик умеет, — известные цели: отмена цели, план этажа, «РАМКИ» и «ГЛУБИНА» (#6037, #5785), экран
    // «ЛИЦА» (#6033), вкладка «✕ К ГОЛОВЕ»
    // экрана задания личности (#5917), вкладка «ГОЛОВА» (#5895), пульты, меню голосов, «ПОТОКИ».
    const handled = [...onSelect.matchAll(/^\s*(?:if \((.+)\) \{|const \w+ = (\w+)\(id\);)$/gm)].map(
      (match) => match[1] ?? match[2]
    );
    expect(handled).toEqual([
      'id.startsWith("emergency:")',
      'id.startsWith("nav:")',
      "wallPlan.select(id)",
      "detectionOverlay.select(id)",
      "depthOverlay.select(id)",
      "facesPanel.select(id)",
      "taskDraftPanel.select(id)",
      "mindPanel.select(id)",
      "consoleFolds.handleSelect(id)",
      "parsePipelineTargetId",
      "pipelineTarget !== null",
      "parseTtsTargetId",
      "ttsTarget !== null",
      "parseStreamsTargetId",
      "streamsAction !== null"
    ]);
    // Кнопок пульта «РЕЖИМЫ» (`sup:*`) больше нет (#5844): им и маршрута нет.
    expect(onSelect).not.toMatch(/PANEL_TARGET_PREFIX|onSupervisorAction/);
  });

  it("сцена нигде не выбирает панель и не меняет её поток", () => {
    expect(bridgeCode).not.toMatch(/panelMgr\.select\(/);
    expect(bridgeCode).not.toMatch(/switchStream|StreamMenu|setAvailableStreams|onPanelTopicChange/);
  });

  it("перетаскивание панели лучом осталось", () => {
    const onDrag = codeOnly(bracedBlock(bridgeSource, /onDrag: \(id, position\) => \{/));
    expect(onDrag).toContain("panelMgr.move(id, position.x, position.z, position.y);");
    expect(onDrag).toContain("scheduleLayoutSave();");
  });

  it("страница не шлёт stream_select и не запрашивает список потоков", () => {
    expect(mainCode).not.toMatch(/stream_select|requestStreamList|onStreamList|replaceTopic/);
  });
});

describe("мостик: сохранённая раскладка возвращает боковой панели её поток", () => {
  it("боковая панель одна, её поток — глубина", () => {
    expect([...SIDE_PANEL_TOPICS]).toEqual(["camera_oak_depth"]);
  });

  it("раскладка читается по списку прежних потоков меню, потоки панелей приводятся к боковым", () => {
    const restore = codeOnly(bracedBlock(bridgeSource, /function applyStoredLayout\(\): boolean \{/));
    expect(restore).toContain("parseLayout(raw, STORED_PANEL_TOPICS)");
    expect(restore).toContain("restrictPanelTopics(parsed.panels, SIDE_PANEL_TOPICS)");
    expect(restore).toContain("applyLayout({ ...parsed, panels }, panelMgr);");
  });

  it("в списке прежних потоков — всё, что предлагало меню, и свой поток панели", () => {
    for (const topic of [MAIN_SCREEN_TOPIC, CEILING_SCREEN_TOPIC, "camera_front", "camera_oak_color", ...SIDE_PANEL_TOPICS]) {
      expect(STORED_PANEL_TOPICS.has(topic)).toBe(true);
    }
  });

  it.each([MAIN_SCREEN_TOPIC, CEILING_SCREEN_TOPIC, "camera_front", "camera_oak_color"])(
    "панель, сохранённая с потоком %s, встаёт на своё место с глубиной",
    (topic) => {
      const stored = { id: "p1", topic, angleDeg: 96, heightM: 1.45, widthM: 1.6, heightPanelM: 0.9 };
      expect(restrictPanelTopics([stored], SIDE_PANEL_TOPICS)).toEqual([{ ...stored, topic: "camera_oak_depth" }]);
    }
  );
});
