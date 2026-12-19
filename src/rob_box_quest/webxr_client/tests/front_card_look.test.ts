// Приметы человека на карточке «кто перед роботом» (#6256, слово владельца 18.12.2026 18:13Z: «он мог бы описать
// его, как он выглядит: приметы, во что одет, усы, причёска»). Источник — строка лица `face_list` (`people_service._row`
// → `look`), консоль пропускает её как есть; здесь — разбор, текст карточки и раскладка строк холста в шлеме.

import { describe, expect, it } from "vitest";
import { FACE_LOOK_MAX, parseFaceList, type FaceRow } from "../src/state/faces";
import { frontCardText, type FrontFace, type FrontPersonView } from "../src/state/front_person";
import { FRONT_CARD_CANVAS_H, FRONT_CARD_TEXT_W, frontCardRows } from "../src/scene/front_person_card";

/** Моноширинный шрифт: ширина — 0,6 кегля на знак (кегль — из строки шрифта). */
function measure(text: string, font: string): number {
  const size = Number(/(\d+)px/.exec(font)?.[1] ?? 20);
  return text.length * size * 0.6;
}

function listWith(row: Record<string, unknown>): FaceRow {
  return parseFaceList({ type: "face_list", ok: true, filter: "today", people: [{ id: "5a1f0001", ...row }] })!.people[0];
}

function cardView(patch: Partial<FrontPersonView>): FrontPersonView {
  return {
    personId: "5a1f0001-0000",
    role: "front",
    heading: "ПЕРЕД РОБОТОМ",
    title: "Пётр Сергеевич",
    epithet: "«Тёплая улыбка»",
    details: "76 встреч",
    look: null,
    photo: null,
    photoPending: false,
    ...patch
  };
}

describe("приметы в строке лица", () => {
  it("look — строкой; нет или пустое — null; длиннее FACE_LOOK_MAX — обрезано с «…»", () => {
    expect(listWith({ look: "  рыжие усы, синий комбинезон  " }).look).toBe("рыжие усы, синий комбинезон");
    expect(listWith({}).look).toBeNull();
    expect(listWith({ look: "   " }).look).toBeNull();
    expect(listWith({ look: 42 }).look).toBeNull();
    const long = listWith({ look: "у".repeat(FACE_LOOK_MAX + 30) }).look!;
    expect(long).toHaveLength(FACE_LOOK_MAX);
    expect(long.endsWith("…")).toBe(true);
  });

  it("текст карточки несёт приметы строки; строки нет — приметов нет", () => {
    const face: FrontFace = { personId: "5a1f0001-0000", name: "Пётр Сергеевич", area: 0.02 };
    expect(frontCardText(face, listWith({ name: "Пётр Сергеевич", look: "седые волосы, тёмный костюм" })).look).toBe(
      "седые волосы, тёмный костюм"
    );
    expect(frontCardText(face, null).look).toBeNull();
  });
});

describe("холст карточки в шлеме: раскладка строк", () => {
  it("без примет — как было: шапка 26, имя 50, кличка 34, нижняя 30", () => {
    const rows = frontCardRows(cardView({}), measure);
    expect(rows.map((row) => [row.font, row.y])).toEqual([
      ["bold 26px monospace", 42],
      ["bold 50px monospace", 108],
      ["34px monospace", 162],
      ["30px monospace", 230]
    ]);
  });

  it("с приметами и кличкой — одна строка «приметы: …» между кличкой и нижней; длинная — с «…»", () => {
    const rows = frontCardRows(cardView({ look: "седые волосы, тёмный костюм, красный галстук, очки в тонкой оправе" }), measure);
    const look = rows.filter((row) => row.text.startsWith("приметы:"));
    expect(look).toHaveLength(1);
    expect(look[0].text.endsWith("…")).toBe(true);
    expect(measure(look[0].text, look[0].font)).toBeLessThanOrEqual(FRONT_CARD_TEXT_W);
  });

  it("с приметами без клички — до двух строк примет", () => {
    const rows = frontCardRows(cardView({ title: "«Упрямый курильщик»", epithet: null, look: "рыжие усы, красная кепка, синий комбинезон, гаечный ключ в руке, серые перчатки" }), measure);
    expect(rows.filter((row) => row.text.startsWith("приметы:") || row.font === "24px monospace")).toHaveLength(2);
  });

  it("строки идут сверху вниз, не налезают одна на другую и не выходят за холст", () => {
    for (const patch of [{}, { look: "седые волосы" }, { epithet: null, look: "рыжие усы, красная кепка, синий комбинезон, ключ" }]) {
      const rows = frontCardRows(cardView(patch), measure);
      for (let i = 1; i < rows.length; i += 1) {
        const size = Number(/(\d+)px/.exec(rows[i].font)![1]);
        expect(rows[i].y - size * 0.8, JSON.stringify(patch)).toBeGreaterThan(rows[i - 1].y);
      }
      expect(rows[rows.length - 1].y).toBeLessThan(FRONT_CARD_CANVAS_H);
      expect(rows[rows.length - 1].text).toBe("76 встреч");
    }
  });
});
