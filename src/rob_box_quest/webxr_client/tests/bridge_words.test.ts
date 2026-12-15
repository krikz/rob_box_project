// Слова мостика для оператора (issue #5837).
//
// Рядом с русскими подписями на мостике стояли имена из кода: `camera_rear` на пульте «ПОТОКИ», `VOICE IDLE` и
// `TELEOP DISARM` над экраном-стеной, `floor teleop my · voice free` и `ptt none` на экране ТАРС. Здесь — что словарь
// полон для всего, что мостик показывает, что слова помещаются в свои плитки и кнопки и что экраны действительно
// берут слова из словаря, а не имя из каталога.

import { afterEach, beforeEach, describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import {
  LINK_WORDS,
  MODE_TITLES,
  PTT_TITLES,
  STREAM_TITLES,
  floorWord,
  floorsLine,
  linkWord,
  modeTitle,
  pttTitle,
  streamTitle
} from "../src/state/bridge_words";
import { ARM_HUD_TITLE, ARM_HUD_WORDS } from "../src/state/supervisor_state";
import {
  ARM_HUD_CANVAS_W,
  ARM_HUD_STATE_PX,
  ARM_HUD_TEXT_RIGHT_PAD,
  ARM_HUD_TEXT_X,
  CEILING_SCREEN_TOPIC,
  MAIN_SCREEN_TOPIC,
  STORED_PANEL_TOPICS
} from "../src/scene/captain_bridge";
import { DEFAULT_VIDEO_TOPICS } from "../src/scene/panel_manager";
import { STREAMS_FONT_PX, computeStreamsLayout, createStreamsPanel, formatFrameRate } from "../src/scene/streams_panel";
import { humanMode, type AvatarMode } from "../src/scene/supervisor_panel";
import type { SubscriptionsView } from "../src/state/subscription_manager";

const here = dirname(fileURLToPath(import.meta.url));
const sourceOf = (relative: string): string => readFileSync(join(here, "..", "src", relative), "utf-8");
const mainSource = sourceOf("main.ts");
const bridgeSource = sourceOf("scene/captain_bridge.ts");

/** Латиница, кроме имён собственных, которые оператор и так знает. */
const hasCodeWords = (text: string): boolean => /[A-Za-z]/.test(text.replace(/OAK|telegram|PIN/g, ""));

/** Потоки, которые `main.ts` отдаёт менеджеру подписок помимо видео: литералы списка NON_VIDEO_TOPICS. */
function nonVideoTopics(): string[] {
  const topics: string[] = [];
  for (const line of mainSource.split("\n")) {
    if (!/NON_VIDEO_TOPICS(\s*=|\.push)/.test(line)) continue;
    for (const match of line.matchAll(/"([a-z0-9_]+)"/g)) topics.push(match[1]);
  }
  return topics;
}

describe("имена потоков для оператора", () => {
  const shown = [
    MAIN_SCREEN_TOPIC,
    CEILING_SCREEN_TOPIC,
    ...DEFAULT_VIDEO_TOPICS,
    ...STORED_PANEL_TOPICS,
    ...nonVideoTopics()
  ];

  it("у каждого потока, который мостик знает, есть имя в словаре", () => {
    expect(nonVideoTopics()).toEqual(
      expect.arrayContaining(["lidar_2d", "map_2d", "nav_path", "nav_local_path", "costmap_local"])
    );
    for (const topic of shown) {
      expect(Object.keys(STREAM_TITLES), topic).toContain(topic);
      expect(streamTitle(topic), topic).not.toBe(topic);
    }
  });

  it("имена — словами: без латиницы из каталога, без подчёркиваний, разные у разных потоков", () => {
    const titles = Object.values(STREAM_TITLES);
    for (const title of titles) {
      expect(hasCodeWords(title), title).toBe(false);
      expect(title, title).not.toContain("_");
    }
    expect(new Set(titles).size).toBe(titles.length);
  });

  it("камеры названы как в описании мостика: цветная, потолочная, глубина", () => {
    expect(streamTitle("camera_rear")).toBe("цветная камера");
    expect(streamTitle("camera_ceiling")).toBe("потолочная камера");
    expect(streamTitle("camera_oak_depth")).toBe("камера глубины");
    expect(streamTitle("lidar_2d")).toBe("лидар");
    expect(streamTitle("map_2d")).toBe("карта");
  });

  it("потока в словаре нет — имя из каталога как есть: не выдумываем", () => {
    expect(streamTitle("camera_new")).toBe("camera_new");
    expect(streamTitle("")).toBe("");
    // Имена полей самого объекта словарём не считаются.
    expect(streamTitle("constructor")).toBe("constructor");
    expect(streamTitle("toString")).toBe("toString");
  });

  it("имя с меткой «●» помещается в кнопку пульта «ПОТОКИ» без ужатия", () => {
    const onConsole = shown.filter((topic) => topic !== "robot_status" && topic !== "voice_state");
    const layout = computeStreamsLayout(onConsole);
    // Кнопка рисует подпись с полями по 8 px; моноширинный жирный — шаг знака 0,6 кегля.
    const room = layout.rows[0].toggle.w - 16;
    for (const topic of onConsole) {
      const label = `● ${streamTitle(topic)}`;
      expect(label.length * STREAMS_FONT_PX.button * 0.6, label).toBeLessThanOrEqual(room);
    }
  });
});

describe("пульт «ПОТОКИ» рисует слова оператора", () => {
  let drawn: string[] = [];
  let originalGetContext: HTMLCanvasElement["getContext"];

  beforeEach(() => {
    drawn = [];
    originalGetContext = HTMLCanvasElement.prototype.getContext;
    const recording = {
      fillStyle: "",
      font: "",
      textBaseline: "",
      fillRect: () => {},
      clearRect: () => {},
      strokeRect: () => {},
      fillText: (text: string) => {
        drawn.push(text);
      },
      measureText: (text: string) => ({ width: text.length * 7 })
    } as unknown as CanvasRenderingContext2D;
    HTMLCanvasElement.prototype.getContext = function () {
      return recording;
    } as unknown as HTMLCanvasElement["getContext"];
  });

  afterEach(() => {
    HTMLCanvasElement.prototype.getContext = originalGetContext;
  });

  function view(topics: string[], enabled = true): SubscriptionsView {
    return {
      profile: "lan",
      totalKbps: 2600,
      streams: topics.map((topic) => ({ topic, video: topic.startsWith("camera_"), enabled, maxHz: null, kbps: 941, fps: 8.94 }))
    };
  }

  it("строки названы словами, частота кадров — «к/с»; имён каталога и fps на пульте нет", () => {
    const panel = createStreamsPanel();
    panel.setVisible(true);
    panel.render(view(["camera_rear", "camera_ceiling", "camera_oak_depth", "lidar_2d", "map_2d", "nav_path", "nav_local_path", "costmap_local"]));
    expect(drawn).toContain("● цветная камера");
    expect(drawn).toContain("● потолочная камера");
    expect(drawn).toContain("● препятствия рядом");
    expect(drawn).toContain("8.9 к/с");
    for (const line of drawn) {
      expect(line, line).not.toMatch(/camera_|lidar_|map_2d|nav_|costmap|fps/);
    }
    panel.dispose();
  });

  it("выключенный поток назван тем же словом, с пустой меткой", () => {
    const panel = createStreamsPanel();
    panel.setVisible(true);
    panel.render(view(["camera_rear"], false));
    expect(drawn).toContain("○ цветная камера");
    panel.dispose();
  });

  it("поток, которого нет в словаре, показан как пришёл", () => {
    const panel = createStreamsPanel();
    panel.setVisible(true);
    panel.render(view(["camera_new"]));
    expect(drawn).toContain("● camera_new");
    panel.dispose();
  });

  it("частота кадров — с одним знаком после запятой", () => {
    expect(formatFrameRate(8.94)).toBe("8.9 к/с");
    expect(formatFrameRate(0)).toBe("0.0 к/с");
  });
});

describe("подпись видеопанели", () => {
  it("в углу панели — имя потока словами, а не имя каталога", () => {
    expect(bridgeSource).toContain("vp.setLabel(streamTitle(s.topic));");
    expect(bridgeSource).not.toContain("vp.setLabel(s.topic)");
  });
});

describe("плитка «УПРАВЛЕНИЕ» над экраном-стеной", () => {
  it("подпись и три состояния — по-русски", () => {
    expect(ARM_HUD_TITLE).toBe("УПРАВЛЕНИЕ");
    expect(ARM_HUD_WORDS).toEqual({ disarmed: "ВЫКЛ", waiting: "ЖДУ РУЛЬ", armed: "ВКЛ" });
    for (const word of [ARM_HUD_TITLE, ...Object.values(ARM_HUD_WORDS)]) expect(hasCodeWords(word), word).toBe(false);
  });

  it("каждое состояние помещается в плитку кеглем состояния", () => {
    const room = ARM_HUD_CANVAS_W - ARM_HUD_TEXT_X - ARM_HUD_TEXT_RIGHT_PAD;
    for (const word of Object.values(ARM_HUD_WORDS)) {
      expect(word.length * ARM_HUD_STATE_PX * 0.6, word).toBeLessThanOrEqual(room);
    }
  });

  it("сцена рисует слова из словаря; DISARM, ARM и TELEOP на плитке больше не пишутся", () => {
    expect(bridgeSource).toContain("ctx.fillText(ARM_HUD_TITLE, ARM_HUD_TEXT_X, layout.labelY);");
    // Подпись плитки — кеглем, который читается в шлеме, а не прежними 30 px.
    expect(bridgeSource).toContain("ctx.font = `bold ${ARM_HUD_LABEL_PX}px monospace`;");
    expect(bridgeSource).not.toContain('ctx.font = "bold 30px monospace";');
    expect(bridgeSource).toContain("text: ARM_HUD_WORDS[state]");
    expect(bridgeSource).not.toMatch(/fillText\("TELEOP"/);
    expect(bridgeSource).not.toMatch(/text: "(DISARM|ARM)"/);
  });
});

describe("экран ТАРС: значения строк «СЛУЖЕБНОЕ»", () => {
  it("чьи руль и голос — теми же словами, что в таблице статуса", () => {
    expect(floorWord("my")).toBe("мой");
    expect(floorWord("free")).toBe("свободен");
    expect(floorWord("other")).toBe("занят");
    expect(floorWord("unknown")).toBeNull();
    expect(floorsLine("my", "free")).toBe("руль мой · голос свободен");
    expect(floorsLine("other", "my")).toBe("руль занят · голос мой");
  });

  it("чего не знаем — «?», а не «свободен»", () => {
    expect(floorsLine("unknown", "unknown")).toBe("руль ? · голос ?");
    expect(floorsLine("my", "unknown")).toBe("руль мой · голос ?");
  });

  it("микрофон: режим PTT словами; незнакомый режим — как пришёл", () => {
    expect(PTT_TITLES).toEqual({ none: "выключен", radio: "рация", robot_voice: "голосом робота" });
    expect(pttTitle("none")).toBe("выключен");
    expect(pttTitle("robot_voice")).toBe("голосом робота");
    expect(pttTitle("whisper")).toBe("whisper");
  });

  it("режим — те же слова, что в заголовке пульта «РЕЖИМЫ»", () => {
    for (const mode of Object.keys(MODE_TITLES)) {
      expect(humanMode(mode as AvatarMode), mode).toBe(modeTitle(mode));
      expect(modeTitle(mode), mode).not.toContain("_");
    }
    expect(modeTitle("avatar_present")).toBe("вы — оператор");
    expect(modeTitle("mixed")).toBe("смешанный");
    expect(modeTitle("off")).toBe("аватар выкл");
    expect(modeTitle("night_watch")).toBe("night_watch");
  });

  it("связь: у каждой строки состояния страницы есть слово для экрана ТАРС", () => {
    const pageStatuses = [...mainSource.matchAll(/setStatus\("([^"]+)"/g)].map((match) => match[1]);
    expect(pageStatuses.length).toBeGreaterThanOrEqual(5);
    for (const status of pageStatuses) {
      expect(Object.keys(LINK_WORDS), status).toContain(status);
      expect(hasCodeWords(linkWord(status)!), status).toBe(false);
    }
    expect(linkWord("CONNECTED")).toBe("есть");
    expect(linkWord("RECONNECTING…")).toBe("подключаюсь заново…");
    expect(linkWord(null)).toBeNull();
    expect(linkWord("HANDSHAKE")).toBe("HANDSHAKE");
  });

  it("main.ts отдаёт экрану слова, а не имена из кода", () => {
    const block = mainSource.slice(mainSource.indexOf("function syncTarsInfo(): void {"), mainSource.indexOf("function logLastTarsEvent"));
    const flat = block.replace(/\s+/g, " ");
    expect(flat).toContain("link: linkWord(tarsLinkText),");
    expect(flat).toContain(
      'floor: sup ? floorsLine(floorLabel(sup, "teleop", supervisorMyClientId), floorLabel(sup, "voice", supervisorMyClientId)) : null,'
    );
    expect(flat).toContain("mode: sup ? modeTitle(String(sup.mode)) : null,");
    expect(flat).toContain("ptt: pttTitle(voicePttMode),");
    expect(flat).not.toContain("teleop ${");
  });
});

describe("экран ТАРС: колонка подписей", () => {
  it("колонка значений отмеряется по самой длинной подписи, а не по «реплика»", () => {
    const source = sourceOf("scene/tars1_text_panel.ts");
    expect(source).toContain("const labelW = c.measureText(INFO_LABEL_SAMPLE).width + 6;");
    expect(source).not.toContain('measureText("реплика ")');
  });
});

describe("правый экран ТАРС", () => {
  it("в покое пишет по-русски", () => {
    const source = sourceOf("scene/tars2_metrics_panel.ts");
    expect(source).toContain('"Жду запроса."');
    expect(source).not.toContain('"Idle."');
  });
});
