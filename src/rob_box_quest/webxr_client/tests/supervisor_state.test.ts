// AV-17: чистая логика supervisor-state (src/state/supervisor_state.ts).
//
// Wire-формат берём из сервера (`rob_box_supervisor/core/state.py::pack`):
//   {mode, teleop_floor, voice_floor, last_event, since_ms, version}
// где *_floor = null | {client_id, since_ms, last_heartbeat_ms}.

import { describe, it, expect } from "vitest";
import {
  parseSupervisorState,
  floorLabel,
  floorIsFree,
  floorIsMine,
  supervisorEffect,
  questServerClientId,
  sameFloorClient,
  teleopFloorClaim,
  armStickDecision,
  armHudState,
  armConfirmExpired,
  armBlockNote,
  armNoteLines,
  armNoteStillTrue,
  floorLossNote,
  floorRefusalNote,
  ARBITER_SILENT_ALERT,
  ARM_CONFIRM_TIMEOUT_MS,
  ARM_NOTES,
  ARM_NOTE_LINE_CHARS,
  ARM_NOTE_MAX_LINES
} from "../src/state/supervisor_state";

const flat = (over: Record<string, unknown> = {}) => ({
  mode: "avatar_present",
  teleop_floor: { client_id: "quest-1", since_ms: 1000, last_heartbeat_ms: 1500 },
  voice_floor: null,
  last_event: null,
  since_ms: 900,
  version: 1,
  ...over
});

describe("parseSupervisorState", () => {
  it("парсит плоский серверный формат (teleop_floor / voice_floor)", () => {
    const st = parseSupervisorState(flat());
    expect(st).not.toBeNull();
    expect(st!.mode).toBe("avatar_present");
    expect(st!.teleopFloor).toEqual({ clientId: "quest-1", sinceMs: 1000 });
    expect(st!.voiceFloor).toEqual({ clientId: null, sinceMs: 0 });
    expect(st!.updatedMs).toBe(900);
  });

  it("принимает вложенный вариант floors:{teleop,voice} (forward-compat)", () => {
    const st = parseSupervisorState({
      mode: "mixed",
      floors: {
        teleop: { client_id: "quest-1", since_ms: 5 },
        voice: { client_id: "tg-42", since_ms: 7 }
      },
      updated_ms: 11
    });
    expect(st).not.toBeNull();
    expect(st!.teleopFloor.clientId).toBe("quest-1");
    expect(st!.voiceFloor.clientId).toBe("tg-42");
    expect(st!.updatedMs).toBe(11);
  });

  it("map без floor-полей вообще → null (не выдумываем «свободно»)", () => {
    expect(parseSupervisorState({ mode: "off", since_ms: 1 })).toBeNull();
  });

  it("mode не строка → null", () => {
    expect(parseSupervisorState({ mode: 7, teleop_floor: null, voice_floor: null })).toBeNull();
  });

  it("не-map payload → null", () => {
    expect(parseSupervisorState(null)).toBeNull();
    expect(parseSupervisorState(42)).toBeNull();
    expect(parseSupervisorState([1, 2, 3])).toBeNull();
    expect(parseSupervisorState("mode=off")).toBeNull();
  });

  it("битый floor (строка вместо map) → floor трактуется как свободный, state валиден", () => {
    const st = parseSupervisorState(flat({ teleop_floor: "quest-1" }));
    expect(st).not.toBeNull();
    expect(st!.teleopFloor).toEqual({ clientId: null, sinceMs: 0 });
  });

  it("отсутствующий since_ms/updated_ms → 0, а не NaN", () => {
    const st = parseSupervisorState({ mode: "off", teleop_floor: null, voice_floor: null });
    expect(st!.updatedMs).toBe(0);
  });

  it("неизвестный серверный режим не ломает парсинг (forward-compat)", () => {
    const st = parseSupervisorState(flat({ mode: "future_mode_x" }));
    expect(st!.mode).toBe("future_mode_x");
  });
});

describe("floorLabel / floorIsMine / floorIsFree", () => {
  const st = parseSupervisorState(
    flat({
      teleop_floor: { client_id: "quest-1", since_ms: 1 },
      voice_floor: { client_id: "tg-42", since_ms: 2 }
    })
  )!;

  it("наш floor → my (в том числе голый session_id против quest:<uuid>)", () => {
    expect(floorLabel(st, "teleop", "quest-1")).toBe("my");
    expect(floorIsMine(st, "teleop", "quest-1")).toBe(true);
    const prefixed = parseSupervisorState(
      flat({ teleop_floor: { client_id: "quest:abc-123", since_ms: 1 } })
    )!;
    expect(floorLabel(prefixed, "teleop", "abc-123")).toBe("my");
    expect(floorIsMine(prefixed, "teleop", "abc-123")).toBe(true);
  });

  it("чужой floor → other", () => {
    expect(floorLabel(st, "voice", "quest-1")).toBe("other");
    expect(floorIsMine(st, "voice", "quest-1")).toBe(false);
  });

  it("свободный floor → free", () => {
    const free = parseSupervisorState(flat({ teleop_floor: null }))!;
    expect(floorLabel(free, "teleop", "quest-1")).toBe("free");
    expect(floorIsFree(free, "teleop")).toBe(true);
  });

  it("myClientId неизвестен, floor занят → unknown, НЕ free и НЕ other", () => {
    expect(floorLabel(st, "teleop", null)).toBe("unknown");
    expect(floorIsMine(st, "teleop", null)).toBe(false);
  });
});

describe("teleopFloorClaim / armStickDecision — клик ARM (#4694)", () => {
  const sid = "abc-123";
  const mine = "quest:abc-123";

  it("session_id и quest:<uuid> — один клиент", () => {
    expect(questServerClientId(sid)).toBe(mine);
    expect(questServerClientId(mine)).toBe(mine);
    expect(questServerClientId(null)).toBeNull();
    expect(questServerClientId("")).toBeNull();
    expect(sameFloorClient(mine, sid)).toBe(true);
    expect(sameFloorClient(sid, sid)).toBe(true);
    expect(sameFloorClient("quest:other", sid)).toBe(false);
    expect(sameFloorClient(null, sid)).toBe(false);
    expect(sameFloorClient(mine, null)).toBe(false);
  });

  it("руль свободен → acquire, потом ARM; повтор без hasFloor снова acquire", () => {
    expect(teleopFloorClaim(null, sid, true)).toBe("free");
    expect(armStickDecision("free", false)).toEqual({ action: "acquire_then_arm" });
    // Подтверждённый floor (hasFloor) на свободной метке — уже тоггл, не вторая заявка.
    expect(armStickDecision("free", true)).toEqual({ action: "toggle" });
  });

  it("руль наш (quest:<uuid> против голого session_id) → тоггл, acquire не нужен", () => {
    expect(teleopFloorClaim(mine, sid, true)).toBe("my");
    expect(armStickDecision("my", true)).toEqual({ action: "toggle" });
    expect(armStickDecision("my", false)).toEqual({ action: "toggle" });
  });

  it("руль чужой → блок: тост, armed не ставить", () => {
    expect(teleopFloorClaim("telegram", sid, true)).toBe("other");
    expect(teleopFloorClaim("quest:other-session", sid, true)).toBe("other");
    expect(armStickDecision("other", false)).toEqual({ action: "block" });
    expect(armStickDecision("other", true)).toEqual({ action: "block" });
  });

  it("floor_lost без нового держателя — не «свободен», acquire не слать", () => {
    expect(teleopFloorClaim("lost", sid, true)).toBe("unknown");
    expect(armStickDecision("unknown", false)).toEqual({ action: "block" });
  });

  it("STATE_UPDATE ещё не приходил → unknown, не выдумываем «свободен»", () => {
    expect(teleopFloorClaim(null, sid, false)).toBe("unknown");
    expect(armStickDecision("unknown", false)).toEqual({ action: "block" });
    // Оптимистичный hasFloor до WELCOME — как TeleopFSM default.
    expect(armStickDecision("unknown", true)).toEqual({ action: "toggle" });
  });
});

describe("supervisorEffect — реакция UI на потерю teleop-floor", () => {
  // Сборка типового «наш → забрали»-перехода.
  const ourFloor = (): ReturnType<typeof parseSupervisorState> =>
    parseSupervisorState(
      flat({ teleop_floor: { client_id: "quest-1", since_ms: 1 } })
    );
  const otherClientTakes = (): ReturnType<typeof parseSupervisorState> =>
    parseSupervisorState(
      flat({ teleop_floor: { client_id: "telegram-42", since_ms: 2 } })
    );
  const freeFloor = (): ReturnType<typeof parseSupervisorState> =>
    parseSupervisorState(flat({ teleop_floor: null }));

  it("my → other (забрал Telegram-бот) → DISARM + тост с именем держателя", () => {
    const prev = ourFloor()!;
    expect(floorLabel(prev, "teleop", "quest-1")).toBe("my");
    const eff = supervisorEffect("my", otherClientTakes(), "quest-1");
    expect(eff.disarm).toBe(true);
    expect(eff.teleopLabel).toBe("other");
    expect(eff.toast).toMatch(/^Руль забрал другой клиент \(telegram…\)$/);
  });

  it("my → free (свободен, оператор отпустил) → DISARM + generic тост", () => {
    const eff = supervisorEffect("my", freeFloor(), "quest-1");
    expect(eff.disarm).toBe(true);
    expect(eff.teleopLabel).toBe("free");
    expect(eff.toast).toBe("Руль снят супервизором");
  });

  it("my → null (reconnect, STATE_UPDATE ещё не пришёл) → DISARM, метка unknown", () => {
    const eff = supervisorEffect("my", null, "quest-1");
    expect(eff.disarm).toBe(true);
    expect(eff.teleopLabel).toBe("unknown");
    // Без нового держателя (next=null) — generic «снят», не «забрал».
    expect(eff.toast).toBe("Руль снят супервизором");
  });

  it("other → my (перехватили назад) → НЕ дисарм", () => {
    const eff = supervisorEffect("other", ourFloor(), "quest-1");
    expect(eff.disarm).toBe(false);
    expect(eff.teleopLabel).toBe("my");
    expect(eff.toast).toBeNull();
  });

  it("free → other (мы и не были armed) → НЕ дисарм", () => {
    const eff = supervisorEffect("free", otherClientTakes(), "quest-1");
    expect(eff.disarm).toBe(false);
    expect(eff.teleopLabel).toBe("other");
    expect(eff.toast).toBeNull();
  });

  it("my → my (стабильно наш) → НЕ дисарм, тоста нет", () => {
    const eff = supervisorEffect("my", ourFloor(), "quest-1");
    expect(eff.disarm).toBe(false);
    expect(eff.teleopLabel).toBe("my");
    expect(eff.toast).toBeNull();
  });

  it("двойной DISARM не срабатывает (после первого перехода prev становится other)", () => {
    // Сценарий: бот забрал → отпустил → супервизор ещё не прислал ничего →
    // мы опять на my. Второй эффект на «my → my» уже ничего не делает.
    const afterTakeover = supervisorEffect("my", otherClientTakes(), "quest-1");
    expect(afterTakeover.disarm).toBe(true);
    expect(afterTakeover.teleopLabel).toBe("other");
    // Аналогично для возврата: «other → my» — не дисарм (не «потеря»).
    const regained = supervisorEffect("other", ourFloor(), "quest-1");
    expect(regained.disarm).toBe(false);
    // И повторный «my → other» — да, опять дисарм (правильно, руль только что забрали).
    const takenAgain = supervisorEffect("my", otherClientTakes(), "quest-1");
    expect(takenAgain.disarm).toBe(true);
  });
});

// #5594: плитка TELEOP — единственное, что говорит оператору в шлеме о руле (тосты клиента — DOM).
describe("armHudState: взвод стика и руль — разные вещи", () => {
  it("стик не взведён → DISARM, даже если руль записан за нами", () => {
    expect(armHudState(false, true)).toBe("disarmed");
    expect(armHudState(false, false)).toBe("disarmed");
  });

  it("стик взведён, руль арбитр ещё не подтвердил → «ЖДУ РУЛЬ», а не ARM", () => {
    expect(armHudState(true, false)).toBe("waiting");
  });

  it("стик взведён и руль наш → ARM", () => {
    expect(armHudState(true, true)).toBe("armed");
  });
});

describe("armConfirmExpired: заявка на руль без ответа", () => {
  it("заявки нет → не истекла", () => {
    expect(armConfirmExpired(null, 1_000_000)).toBe(false);
  });

  it("в пределах срока ждём, после срока — взвод снимается", () => {
    expect(armConfirmExpired(1000, 1000 + ARM_CONFIRM_TIMEOUT_MS)).toBe(false);
    expect(armConfirmExpired(1000, 1001 + ARM_CONFIRM_TIMEOUT_MS)).toBe(true);
  });

  it("срок длиннее ожидания узла консоли (0,8 с): отказ сервера приходит раньше истечения", () => {
    expect(ARM_CONFIRM_TIMEOUT_MS).toBeGreaterThan(800);
  });
});

describe("floorRefusalNote: причина отказа — та, что назвал сервер", () => {
  it("«у другого» — только когда руль действительно держит другой", () => {
    expect(floorRefusalNote("held_by_other; held_by=telegram:7")).toBe("руль у другого");
    expect(floorRefusalNote("teleop_floor held by 'quest:abc'")).toBe("руль у другого");
  });

  it("арбитр не ответил — так и пишем, а не «у другого»", () => {
    expect(floorRefusalNote("supervisor_service_timeout:acquire_floor")).toBe("робот не ответил");
    expect(floorRefusalNote("arbiter_timeout; held_by=")).toBe("робот не ответил");
  });

  it("сервис недоступен или упал", () => {
    expect(floorRefusalNote("arbiter_unavailable")).toBe("руль недоступен");
    expect(floorRefusalNote("supervisor_service_failed:acquire_floor:RuntimeError: x")).toBe("руль недоступен");
    expect(floorRefusalNote("supervisor_service_unavailable:acquire_floor")).toBe("руль недоступен");
  });

  it("незнакомая причина → нейтральная строка без выдуманного держателя", () => {
    expect(floorRefusalNote("monitor_mode")).toBe("руль не выдан");
    expect(floorRefusalNote("")).toBe("руль не выдан");
  });

  it("консоль не слышит арбитр робота (#5621) — «робот не отвечает», а не «руль не выдан»", () => {
    expect(floorRefusalNote("arbiter_silent")).toBe("робот не отвечает");
  });
});

describe("armBlockNote: клик стика отклонён на клиенте", () => {
  it("руль у другого клиента", () => {
    expect(armBlockNote("other")).toBe("руль у другого");
  });

  it("состояние руля неизвестно — не говорим, что он чей-то", () => {
    expect(armBlockNote("unknown")).toBe("нет данных о руле");
  });

  it("руль неизвестен, потому что арбитр молчит (#5621), — называем причину", () => {
    expect(armBlockNote("unknown", true)).toBe("робот не отвечает");
    // Пока арбитр молчит, прежнее «руль у другого» уже не знание.
    expect(armBlockNote("other", true)).toBe("робот не отвечает");
    expect(armBlockNote("unknown", false)).toBe("нет данных о руле");
  });
});

describe("armNoteLines: пояснение плитки TELEOP ложится в строки, которые читаются в шлеме (#5550)", () => {
  it("переносит по словам и не режет слова", () => {
    expect(armNoteLines("руль снят роботом")).toEqual(["руль снят", "роботом"]);
    expect(armNoteLines("руль забрал другой")).toEqual(["руль забрал", "другой"]);
    expect(armNoteLines("нет данных о руле")).toEqual(["нет данных", "о руле"]);
    expect(armNoteLines("  связь   прервалась ")).toEqual(["связь", "прервалась"]);
  });

  it("без пояснения строк нет", () => {
    expect(armNoteLines("")).toEqual([]);
    expect(armNoteLines("   ")).toEqual([]);
  });

  it("каждое пояснение клиента укладывается в строки плитки, не длиннее отведённого", () => {
    for (const [name, note] of Object.entries(ARM_NOTES)) {
      const lines = armNoteLines(note);
      expect(lines.length, name).toBeGreaterThan(0);
      expect(lines.length, name).toBeLessThanOrEqual(ARM_NOTE_MAX_LINES);
      for (const line of lines) expect(line.length, `${name}: «${line}»`).toBeLessThanOrEqual(ARM_NOTE_LINE_CHARS);
      // Текст не теряется: строки складываются обратно в то же пояснение.
      expect(lines.join(" "), name).toBe(note);
    }
  });

  it("слишком длинный текст не теряется: хвост дописывается в последнюю строку", () => {
    const lines = armNoteLines("очень длинное пояснение которое не поместится никак");
    expect(lines.length).toBe(ARM_NOTE_MAX_LINES);
    expect(lines.join(" ")).toBe("очень длинное пояснение которое не поместится никак");
  });

  it("причину, которой клиент не знает, он не называет: руль снят роботом, без «арбитра» и «связи»", () => {
    expect(ARM_NOTES.takenByRobot).toBe("руль снят роботом");
  });

  it("«нет связи» ложится в две строки", () => {
    expect(armNoteLines(ARM_NOTES.silence)).toEqual(["руль снят:", "нет связи"]);
  });

  it("«робот не отвечает» (#5621) ложится в две строки и не называет причину, которой клиент не знает", () => {
    expect(armNoteLines(ARM_NOTES.robotSilent)).toEqual(["робот не", "отвечает"]);
    // Молчит линк до робота или сам арбитр — консоль не различает: ни «связи», ни «арбитра» в текстах нет.
    expect(`${ARM_NOTES.robotSilent} ${ARBITER_SILENT_ALERT}`).not.toMatch(/связ|арбитр/i);
  });

  it("строка тревоги о молчании арбитра помещается в полосу таблицы статуса", () => {
    // Полоса 1536 px, поля по 20 px, жирный моноширинный 36 px — около 21,6 px на знак (status_hud.ts).
    expect(ARBITER_SILENT_ALERT.length).toBeLessThanOrEqual(Math.floor((1536 - 40) / 21.6));
  });
});

describe("last_event: срабатывание сторожа арбитра доходит до клиента", () => {
  const trip = (clientId: string, count: number) => ({
    timestamp_ms: 1797115143336,
    client_id: clientId,
    kind: "dead_man_trip",
    args: { trip_count: count }
  });

  it("разбирает событие, как его пакует сервер (core/state.py: timestamp_ms, client_id, kind, args)", () => {
    const st = parseSupervisorState(flat({ teleop_floor: null, last_event: trip("quest:abc", 2) }));
    expect(st!.lastEvent).toEqual({ kind: "dead_man_trip", clientId: "quest:abc", tripCount: 2 });
  });

  it("нет события или оно битое — null, состояние при этом разбирается", () => {
    expect(parseSupervisorState(flat())!.lastEvent).toBeNull();
    expect(parseSupervisorState(flat({ last_event: "oops" }))!.lastEvent).toBeNull();
    expect(parseSupervisorState(flat({ last_event: { kind: 7 } }))!.lastEvent).toBeNull();
    const noCount = parseSupervisorState(flat({ last_event: { kind: "dead_man_trip", client_id: "quest:abc" } }));
    expect(noCount!.lastEvent).toEqual({ kind: "dead_man_trip", clientId: "quest:abc", tripCount: null });
  });
});

describe("floorLossNote: почему руль снят — только то, что сказал арбитр (#5550)", () => {
  const mine = "abc";
  const held = (over: Record<string, unknown> = {}) =>
    parseSupervisorState(flat({ teleop_floor: { client_id: "quest:abc", since_ms: 1, last_heartbeat_ms: 2 }, ...over }));
  const free = (over: Record<string, unknown> = {}) => parseSupervisorState(flat({ teleop_floor: null, ...over }));
  const trip = (clientId: string, count: number) => ({
    timestamp_ms: 5,
    client_id: clientId,
    kind: "dead_man_trip",
    args: { trip_count: count }
  });

  it("сторож арбитра снял руль у нас — «нет связи»", () => {
    expect(floorLossNote(held(), free({ last_event: trip("quest:abc", 1) }), mine)).toBe("руль снят: нет связи");
    // session_id клиента и ``quest:<uuid>`` сервера — один клиент.
    expect(floorLossNote(held(), free({ last_event: trip("quest:abc", 1) }), "quest:abc")).toBe(
      "руль снят: нет связи"
    );
  });

  it("второе срабатывание за сеанс — счётчик вырос, это снова тишина", () => {
    const before = held({ last_event: trip("quest:abc", 1) });
    expect(floorLossNote(before, free({ last_event: trip("quest:abc", 2) }), mine)).toBe("руль снят: нет связи");
  });

  it("старое событие в состоянии — не причина нынешнего снятия: причину не выдумываем", () => {
    const before = held({ last_event: trip("quest:abc", 1) });
    expect(floorLossNote(before, free({ last_event: trip("quest:abc", 1) }), mine)).toBe("руль снят роботом");
  });

  it("сторож сработал у другого клиента или события нет — «снят роботом»", () => {
    expect(floorLossNote(held(), free({ last_event: trip("quest:other", 1) }), mine)).toBe("руль снят роботом");
    expect(floorLossNote(held(), free(), mine)).toBe("руль снят роботом");
    expect(floorLossNote(held(), null, mine)).toBe("руль снят роботом");
  });

  it("руль теперь у другого — так и говорим, даже если в состоянии есть наше событие", () => {
    const taken = parseSupervisorState(
      flat({ teleop_floor: { client_id: "telegram:7", since_ms: 1, last_heartbeat_ms: 2 }, last_event: trip("quest:abc", 1) })
    );
    expect(floorLossNote(held(), taken, mine)).toBe("руль забрал другой");
  });
});

describe("armNoteStillTrue: «руль у другого» гаснет, как только руль перестал быть чужим", () => {
  it("пока руль у другого — пояснение остаётся", () => {
    expect(armNoteStillTrue(ARM_NOTES.heldByOther, "other")).toBe(true);
  });

  it("руль освободился, стал нашим или состояние потеряно — пояснение неправда", () => {
    expect(armNoteStillTrue(ARM_NOTES.heldByOther, "free")).toBe(false);
    expect(armNoteStillTrue(ARM_NOTES.heldByOther, "my")).toBe(false);
    expect(armNoteStillTrue(ARM_NOTES.heldByOther, "unknown")).toBe(false);
  });

  it("остальные пояснения от держателя руля не зависят и доживают свой срок", () => {
    for (const note of [ARM_NOTES.takenByRobot, ARM_NOTES.linkLost, ARM_NOTES.noAnswer, ARM_NOTES.takenByOther, ""]) {
      expect(armNoteStillTrue(note, "free"), note).toBe(true);
    }
  });
});
