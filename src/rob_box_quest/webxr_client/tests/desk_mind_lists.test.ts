// Пульт `?desk=1`, «ГОЛОВА»: нижние списки — один заголовок на список и те же слова, что в шлеме (стенд 18.12.2026:
// «В работе» стоял над каждой строкой списка, «Задание» — над каждым шагом вереницы и путался с вкладкой черновика
// задания). Пульт — DOM без обвязки для запуска в тесте: проверка читает исходник, как desk_mind_expire.test.ts.

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { MIND_RUNNING_TITLE, MIND_TASKS_TITLE } from "../src/state/mind_feed";

const here = dirname(fileURLToPath(import.meta.url));
const read = (file: string): string => readFileSync(join(here, "..", "src", file), "utf-8");
const desk = read("desk/panels.ts");
const helmet = read("scene/mind_panel.ts");

describe("«ГОЛОВА»: нижние списки на пульте и в шлеме", () => {
  it("слова списков — как в шлеме: ИСПОЛНЯЕТСЯ и ЗАДАЧИ", () => {
    expect(MIND_RUNNING_TITLE).toBe("ИСПОЛНЯЕТСЯ");
    expect(MIND_TASKS_TITLE).toBe("ЗАДАЧИ");
    expect(helmet).toContain("title(layout.running, MIND_RUNNING_TITLE, AMBER, LOWER_TITLE_H);");
    expect(helmet).toContain("title(layout.tasks, MIND_TASKS_TITLE, AMBER, LOWER_TITLE_H);");
  });

  it("пульт: один заголовок на список, строки списка — под ним", () => {
    expect(desk).toContain('line(MIND_RUNNING_TITLE, view.running.join("\\n"))');
    expect(desk).toContain('line(MIND_TASKS_TITLE, view.tasks.join("\\n"))');
    expect(desk).not.toMatch(/view\.running\.map\(/);
    expect(desk).not.toMatch(/view\.tasks\.map\(/);
    expect(desk).not.toContain('"В работе"');
    expect(desk).not.toContain('line("Задание"');
  });

  it("пульт: списки — сразу под «Сейчас», схема хода — под ними (внизу панели списки срезал край экрана)", () => {
    const now = desk.indexOf('line("Сейчас", view.summary)');
    const running = desk.indexOf('line(MIND_RUNNING_TITLE, view.running.join("\\n"))');
    const tasks = desk.indexOf('line(MIND_TASKS_TITLE, view.tasks.join("\\n"))');
    const scheme = desk.indexOf("...MIND_BLOCKS.map(");
    expect(now).toBeGreaterThan(0);
    expect(now).toBeLessThan(running);
    expect(running).toBeLessThan(tasks);
    expect(tasks).toBeLessThan(scheme);
  });
});
