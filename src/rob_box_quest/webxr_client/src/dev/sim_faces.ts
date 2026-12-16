// Мок экрана «ЛИЦА» для симулятора (#6033, #6051): сегодня — восемь лиц на две страницы, вся база — 42 лица
// (две страницы владельца по 30: экран листает и дозапрашивает), склейка «ОДИН ЧЕЛОВЕК» меняет эту базу до
// перезагрузки страницы.
//
// Снимок — один и тот же силуэт 96×96 (JPEG base64): в симуляторе важно, как лягут сетка, подписи и страницы, а не
// чьё лицо. У третьего лица снимка нет — ячейка «нет снимка». В старой части базы есть дубли («Вася», «в очках») —
// кандидаты на склейку.

/** Силуэт 96×96, JPEG base64. */
export const SIM_FACE_JPEG_B64 =
  "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAoHBwgHBgoICAgLCgoLDhgQDg0NDh0VFhEYIx8lJCIfIiEmKzcvJik0KSEiMEExNDk7Pj4+JS5ESUM8SDc9Pjv/2wBDAQoLCw4NDhwQEBw7KCIoOzs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozv/wAARCABgAGADASIAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdhcRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwDyqiiig5gooooAKKK0bHQdU1KIy2lm7x9nJCg9ehJGeh6UAZ1Fal34b1ixgM89i4jXqVZXwMZydpOBx1rLoC9wooooAKKKKACiiigAooq/odiNS1q1tGAKPJlwSRlRyw49gaAOp8KeFIvITUdRjSUyruhhYBlCkfePqSOg7fXp2NFFI527hXN+JfCkWpRNc2MaRXi5JAAUTdzn/a9/z9R0lFAk7Hi1FbnjCxFl4hmKgBLgCZQCT165z/tAn8aw6Z0p3QUUUUAFFFFABWv4Vmjg8S2TyNtUsUBxnllKj9SKyKcjvFIskbFHUgqynBBHcGgHqj2eis3QtZh1rT1mRh5ygCaMDGxvp6Ht/jmtKpOZ6BRRVXUdRttLs3urp9qLwAOrHsAO5oA4Tx3NHL4gVEbLRQKjjHQ5LfyIrm6nvLuW/vJbuc5klYseTgewz2HQVBVHQlZBRRRQMKKKKACiiun0fwqHRLjUQcMDiDkH2JPb6fT3FAm0tzAsb+6025FxZzGKQAjIwcg9iDwa7Cx+IERiI1G0cSDo1vghuvYnjt3P4Vp21nbWabbaBIhgA7VwTjpk9/xqakZOSfQybv4gWggP2K0meY8DzsKo468E55xxx9a5HVNXvdYnEt5Lu252IBhUBPQD+vXgV6JUc1vDcIEnhSVQcgOoYZ/GgFJLoeZUV12qeE4Xj8zTv3bqv+qJJDn6k8H9OnSuSdGRyjqVZTggjBBpmqkmJRRRQMKKKKAOg8KaatzdteSg7bcjYCvDMc9/br+IrsayPC8SR6FCyjBkZmbnqckfyArXpGEndhRRRSJCiiigArmPF2mrsXUYwd2QkgC8Y5wxP6flXT1S1iJJdHu1cZAiZuvcDI/UCmOLszzuiiimdAUUUUAd54ZdW0GAKwJUsGAPQ7iefwIrVrk/CF+scsljIx/enfEMcZA+bn6AflXWUjCSswooopEhRRRQAVU1Z1TSLwswUeS4yTjkjA/Wrdc74uv1jtFsUY+ZKQ7jHGwZ7/UDp6UxxV2chRRRTOg//9k=";

const MINUTE_S = 60;
const HOUR_S = 3600;
/** Строк в одном ответе, как у владельца лиц (`people_service.LIST_MAX`). */
export const SIM_OWNER_PAGE = 30;
/** Старых записей (встречены до сегодня): вместе с сегодняшними — 42. */
const OLDER_COUNT = 34;

interface SimFace {
  id: string;
  name: string | null;
  epithet: string | null;
  /** Сколько секунд назад встречали. */
  ageS: number;
  encounters: number;
  hasSnapshot: boolean;
}

function buildBase(): SimFace[] {
  const today: Array<[string | null, string | null, number]> = [
    ["Вася", null, 3],
    [null, "в очках", 1],
    [null, null, 2],
    ["Шифу", null, 12],
    [null, null, 1],
    [null, "в красной куртке", 4],
    [null, null, 1],
    ["Маша", null, 21]
  ];
  const rows: SimFace[] = today.map(([name, epithet, encounters], index) => ({
    id: `5a1f00${String(index).padStart(2, "0")}`,
    name,
    epithet,
    ageS: index * 7 * MINUTE_S,
    encounters,
    hasSnapshot: index !== 2
  }));
  for (let i = 0; i < OLDER_COUNT; i += 1) {
    rows.push({
      id: `6b2e${String(i).padStart(4, "0")}`,
      name: i === 3 ? "Вася" : null,
      epithet: i === 7 ? "в очках" : i % 5 === 0 ? "в капюшоне" : null,
      ageS: 26 * HOUR_S + i * 3 * HOUR_S,
      encounters: 1 + (i % 4),
      hasSnapshot: true
    });
  }
  return rows;
}

let base: SimFace[] | null = null;

function simBase(): SimFace[] {
  base ??= buildBase();
  return base;
}

/** База симулятора заново (склейки забыты) — для тестов. */
export function resetSimFaces(): void {
  base = null;
}

function ownerRow(face: SimFace, nowS: number): Record<string, unknown> {
  return {
    id: face.id,
    name: face.name,
    epithet: face.epithet,
    last_encounter_ts: nowS - face.ageS,
    encounters: face.encounters,
    voice_linked: face.name !== null,
    has_snapshot: face.hasSnapshot
  };
}

/** Строки списка, как у владельца (`people_service._row`); время — от `nowS`. Сегодня — встреченные за 12 часов. */
export function simFaceRows(nowS: number, filter: string = "today"): Array<Record<string, unknown>> {
  const faces = simBase().filter((face) => {
    if (filter === "all") return true;
    if (filter === "unnamed") return face.name === null;
    return face.ageS < 12 * HOUR_S;
  });
  return faces.map((face) => ownerRow(face, nowS));
}

/** Ответ на `face_list`: страница с `offset` по `SIM_OWNER_PAGE` строк. */
export function simFaceList(filter: unknown, nowMs: number, offset = 0): Record<string, unknown> {
  const flt = filter === "all" || filter === "unnamed" ? filter : "today";
  const rows = simFaceRows(nowMs / 1000, flt);
  const from = Number.isInteger(offset) && offset > 0 ? offset : 0;
  const people = rows.slice(from, from + SIM_OWNER_PAGE);
  return {
    type: "face_list",
    ok: true,
    filter: flt,
    people,
    total: rows.length,
    shown: people.length,
    offset: from,
    ts_ms: nowMs
  };
}

/** Ответ на `face_photo`: силуэт, у лица без снимка — отказ `no_snapshot`. */
export function simFacePhoto(personId: string, nowMs: number): Record<string, unknown> {
  const face = simBase().find((item) => item.id === personId);
  if (!face || !face.hasSnapshot) {
    const reason = face ? "no_snapshot" : "person_not_found";
    return { type: "face_photo", ok: false, reason, person_id: personId, ts_ms: nowMs };
  }
  const name = face.name ?? undefined;
  return { type: "face_photo", ok: true, person_id: personId, name, jpeg_b64: SIM_FACE_JPEG_B64, ts_ms: nowMs };
}

/** Ответ на `face_merge`: источники влиты в цель (встречи сложены, имя — цели, нет — первое из влитых), как у
 * владельца. */
export function simFaceMerge(targetId: string, sourceIds: readonly string[], nowMs: number): Record<string, unknown> {
  const faces = simBase();
  const target = faces.find((face) => face.id === targetId);
  const sources = sourceIds.map((id) => faces.find((face) => face.id === id));
  if (!target || sources.length === 0 || sources.some((face) => !face || face === target)) {
    const reason = target ? "bad_ids" : "person_not_found";
    return { type: "face_merge", ok: false, reason, target_id: targetId, ts_ms: nowMs };
  }
  for (const face of sources as SimFace[]) {
    target.encounters += face.encounters;
    target.ageS = Math.min(target.ageS, face.ageS);
    target.name ??= face.name;
    target.hasSnapshot ||= face.hasSnapshot;
  }
  base = faces.filter((face) => !sourceIds.includes(face.id));
  return {
    type: "face_merge",
    ok: true,
    target_id: targetId,
    merged: sources.length,
    name: target.name ?? undefined,
    merged_ids: [...sourceIds],
    ts_ms: nowMs
  };
}

/**
 * Ответ на `face_similar`: тёзки первыми (как у владельца), затем записи с той же кличкой или без имени — со сходством
 * 0,4–0,7; образец в список не входит. Нет такой записи — `person_not_found`.
 */
export function simFaceSimilar(personId: string, nowMs: number): Record<string, unknown> {
  const faces = simBase();
  const anchor = faces.find((face) => face.id === personId);
  if (!anchor) {
    const reason = "person_not_found";
    return { type: "face_similar", ok: false, reason, person_id: personId, candidates: [], ts_ms: nowMs };
  }
  const others = faces.filter((face) => face !== anchor);
  const namesakes = others.filter((face) => anchor.name !== null && face.name === anchor.name);
  const lookalikes = others
    .filter((face) => !namesakes.includes(face) && (face.epithet === anchor.epithet || face.name === null))
    .slice(0, 5);
  const candidates = [...namesakes, ...lookalikes].map((face, index) => ({
    ...ownerRow(face, nowMs / 1000),
    n: index + 1,
    similarity: Number((0.7 - index * 0.05).toFixed(3)),
    same_name: namesakes.includes(face)
  }));
  const name = anchor.name ?? undefined;
  return { type: "face_similar", ok: true, person_id: personId, name, candidates, ts_ms: nowMs };
}
