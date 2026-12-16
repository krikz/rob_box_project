// Мок экрана «ЛИЦА» для симулятора (#6033): восемь лиц на две страницы, как ответ владельца лиц через консоль.
//
// Снимок — один и тот же силуэт 96×96 (JPEG base64): в симуляторе важно, как лягут сетка, подписи и страницы, а не
// чьё лицо. У третьего лица снимка нет — ячейка «нет снимка».

/** Силуэт 96×96, JPEG base64. */
export const SIM_FACE_JPEG_B64 =
  "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAoHBwgHBgoICAgLCgoLDhgQDg0NDh0VFhEYIx8lJCIfIiEmKzcvJik0KSEiMEExNDk7Pj4+JS5ESUM8SDc9Pjv/2wBDAQoLCw4NDhwQEBw7KCIoOzs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozv/wAARCABgAGADASIAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdhcRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwDyqiiig5gooooAKKK0bHQdU1KIy2lm7x9nJCg9ehJGeh6UAZ1Fal34b1ixgM89i4jXqVZXwMZydpOBx1rLoC9wooooAKKKKACiiigAooq/odiNS1q1tGAKPJlwSRlRyw49gaAOp8KeFIvITUdRjSUyruhhYBlCkfePqSOg7fXp2NFFI527hXN+JfCkWpRNc2MaRXi5JAAUTdzn/a9/z9R0lFAk7Hi1FbnjCxFl4hmKgBLgCZQCT165z/tAn8aw6Z0p3QUUUUAFFFFABWv4Vmjg8S2TyNtUsUBxnllKj9SKyKcjvFIskbFHUgqynBBHcGgHqj2eis3QtZh1rT1mRh5ygCaMDGxvp6Ht/jmtKpOZ6BRRVXUdRttLs3urp9qLwAOrHsAO5oA4Tx3NHL4gVEbLRQKjjHQ5LfyIrm6nvLuW/vJbuc5klYseTgewz2HQVBVHQlZBRRRQMKKKKACiiun0fwqHRLjUQcMDiDkH2JPb6fT3FAm0tzAsb+6025FxZzGKQAjIwcg9iDwa7Cx+IERiI1G0cSDo1vghuvYnjt3P4Vp21nbWabbaBIhgA7VwTjpk9/xqakZOSfQybv4gWggP2K0meY8DzsKo468E55xxx9a5HVNXvdYnEt5Lu252IBhUBPQD+vXgV6JUc1vDcIEnhSVQcgOoYZ/GgFJLoeZUV12qeE4Xj8zTv3bqv+qJJDn6k8H9OnSuSdGRyjqVZTggjBBpmqkmJRRRQMKKKKAOg8KaatzdteSg7bcjYCvDMc9/br+IrsayPC8SR6FCyjBkZmbnqckfyArXpGEndhRRRSJCiiigArmPF2mrsXUYwd2QkgC8Y5wxP6flXT1S1iJJdHu1cZAiZuvcDI/UCmOLszzuiiimdAUUUUAd54ZdW0GAKwJUsGAPQ7iefwIrVrk/CF+scsljIx/enfEMcZA+bn6AflXWUjCSswooopEhRRRQAVU1Z1TSLwswUeS4yTjkjA/Wrdc74uv1jtFsUY+ZKQ7jHGwZ7/UDp6UxxV2chRRRTOg//9k=";

const MINUTE_S = 60;

/** Строки списка, как у владельца (`people_service._row`); время — от `nowS`. */
export function simFaceRows(nowS: number): Array<Record<string, unknown>> {
  const names: Array<[string | null, string | null]> = [
    ["Вася", null],
    [null, "в очках"],
    [null, null],
    ["Шифу", null],
    [null, null],
    [null, "в красной куртке"],
    [null, null],
    ["Маша", null]
  ];
  return names.map(([name, epithet], index) => ({
    id: `5a1f00${String(index).padStart(2, "0")}`,
    name,
    epithet,
    last_encounter_ts: nowS - index * 7 * MINUTE_S,
    encounters: [3, 1, 2, 12, 1, 4, 1, 21][index],
    voice_linked: name !== null,
    has_snapshot: index !== 2
  }));
}

/** Ответ на `face_list`. */
export function simFaceList(filter: unknown, nowMs: number): Record<string, unknown> {
  const rows = simFaceRows(nowMs / 1000);
  const flt = filter === "all" ? "all" : "today";
  return { type: "face_list", ok: true, filter: flt, people: rows, total: rows.length, shown: rows.length, ts_ms: nowMs };
}

/** Ответ на `face_photo`: силуэт, у лица без снимка — отказ `no_snapshot`. */
export function simFacePhoto(personId: string, nowMs: number): Record<string, unknown> {
  const row = simFaceRows(nowMs / 1000).find((item) => item.id === personId);
  if (!row || row.has_snapshot !== true) {
    return { type: "face_photo", ok: false, reason: row ? "no_snapshot" : "person_not_found", person_id: personId, ts_ms: nowMs };
  }
  return { type: "face_photo", ok: true, person_id: personId, name: row.name ?? undefined, jpeg_b64: SIM_FACE_JPEG_B64, ts_ms: nowMs };
}
