// AV-27 / issue #1919: чистая логика TTS picker'а (src/state/tts_picker_state.ts).
//
// Меню рисуется на canvas, которого в jsdom нет (см. комментарий в
// stream_menu.test.ts / bridge_environment.test.ts), поэтому здесь тестируется
// только редьюсер + маршрутизация id целей указателя + форматирование строк.
// Именно на них держится поведение UI: пять состояний из карточки
// (loading / empty / populated / previewing / applying), честный текст
// пустого состояния и лок UI на время set_voice.

import { describe, it, expect } from "vitest";
import {
  APPLY_TARGET_ID,
  CLOSE_TARGET_ID,
  EMPTY_VOICES_TEXT,
  INITIAL_TTS_PICKER_STATE,
  LAUNCH_TARGET_ID,
  NEXT_PAGE_TARGET_ID,
  NO_VOICE_LIST_TEXT,
  PAGE_SIZE,
  pageOfVoice,
  ttsErrorText,
  ttsPageRangeText,
  PREV_PAGE_TARGET_ID,
  STOP_TARGET_ID,
  TTS_TARGET_PREFIX,
  canApply,
  canStopPreview,
  isInteractive,
  newPreviewRequestId,
  pageCount,
  parseTtsTargetId,
  previewTargetId,
  selectTargetId,
  ttsEmptyText,
  ttsFooterText,
  ttsHeaderText,
  ttsPageInfo,
  ttsPickerReducer,
  ttsRowViews,
  type TtsPickerAction,
  type TtsPickerState
} from "../src/state/tts_picker_state";
import type { VoiceInfo } from "../src/wire/messages";

const VOICES: VoiceInfo[] = [
  {
    voice_id: "alena",
    display_name: "Алёна",
    language: "ru-RU",
    gender: "female",
    provider: "yandex",
    presets: ["standard", "friendly"]
  },
  {
    voice_id: "male-qn-qingse",
    display_name: "Qingse",
    language: "zh-CN",
    gender: "male",
    provider: "minimax"
  }
];

/** Прогнать цепочку действий от начального состояния. */
function run(actions: TtsPickerAction[], from: TtsPickerState = INITIAL_TTS_PICKER_STATE): TtsPickerState {
  return actions.reduce((st, a) => ttsPickerReducer(st, a), from);
}

const opened = (): TtsPickerState => run([{ kind: "open" }]);

const populated = (): TtsPickerState =>
  run([
    { kind: "open" },
    { kind: "voice_list", voices: VOICES, activeVoice: "alena", activeProvider: "yandex" }
  ]);

describe("ttsPickerReducer — состояние 1: loading", () => {
  it("open переводит в loading (список запрашивается заново)", () => {
    const st = opened();
    expect(st.phase).toBe("loading");
    expect(st.voices).toEqual([]);
    expect(st.error).toBeNull();
  });

  it("повторный open — no-op (тот же объект, лишнего рендера нет)", () => {
    const st = opened();
    expect(ttsPickerReducer(st, { kind: "open" })).toBe(st);
  });

  it("footer в loading честно говорит, что ждём сервер", () => {
    expect(ttsFooterText(opened()).text).toBe("жду список голосов от робота…");
  });

  it("строк в loading нет — выдумывать голоса нельзя", () => {
    expect(ttsRowViews(opened())).toEqual([]);
  });
});

describe("ttsPickerReducer — состояние 2: empty", () => {
  it("voices: [] → phase=empty", () => {
    const st = run([{ kind: "open" }, { kind: "voice_list", voices: [] }]);
    expect(st.phase).toBe("empty");
    expect(st.voices).toEqual([]);
  });

  it("footer говорит, что список не отдаёт провайдер, — это не «голосов нет» (смысл из карточки AV-27)", () => {
    const st = run([{ kind: "open" }, { kind: "voice_list", voices: [] }]);
    expect(ttsFooterText(st).text).toBe(EMPTY_VOICES_TEXT);
    expect(EMPTY_VOICES_TEXT).toBe("Провайдер не отдаёт список голосов");
  });

  it("в empty строк нет (никаких придуманных записей)", () => {
    const st = run([{ kind: "open" }, { kind: "voice_list", voices: [] }]);
    expect(ttsRowViews(st)).toEqual([]);
  });

  it("header в empty показывает прочерк, а не нулевой голос", () => {
    const st = run([{ kind: "open" }, { kind: "voice_list", voices: [] }]);
    expect(ttsHeaderText(st)).toBe("ГОЛОС РОБОТА · —");
  });
});

describe("ttsPickerReducer — списка нет, и провайдер ни при чём (issue #5831)", () => {
  const unavailable = (): TtsPickerState =>
    run([{ kind: "open" }, { kind: "voice_list", voices: [], error: "tts_unreachable" }]);

  it("в начале причины нет", () => {
    expect(INITIAL_TTS_PICKER_STATE.listUnavailable).toBeNull();
    expect(opened().listUnavailable).toBeNull();
  });

  it("пустой список с причиной от консоли — фаза empty и причина в состоянии", () => {
    const st = unavailable();
    expect(st.phase).toBe("empty");
    expect(st.listUnavailable).toBe("tts_unreachable");
  });

  it("меню говорит «робот не прислал список», а провайдера не винит", () => {
    const st = unavailable();
    expect(ttsEmptyText(st)).toBe(NO_VOICE_LIST_TEXT);
    expect(NO_VOICE_LIST_TEXT).toBe("Робот не прислал список голосов");
    expect(ttsFooterText(st)).toEqual({ text: "Робот не прислал список голосов", level: "warn" });
    expect(ttsFooterText(st).text).not.toBe(EMPTY_VOICES_TEXT);
  });

  it("пустой список без причины — это по-прежнему «провайдер не отдаёт»", () => {
    const st = run([{ kind: "open" }, { kind: "voice_list", voices: [] }]);
    expect(st.listUnavailable).toBeNull();
    expect(ttsEmptyText(st)).toBe(EMPTY_VOICES_TEXT);
  });

  it("пустая строка и null вместо причины — причины нет", () => {
    for (const error of ["", null]) {
      const st = run([{ kind: "open" }, { kind: "voice_list", voices: [], error }]);
      expect(st.listUnavailable).toBeNull();
      expect(ttsFooterText(st).text).toBe(EMPTY_VOICES_TEXT);
    }
  });

  it("список пришёл вместе с причиной — список важнее: голоса показаны, причина не запоминается", () => {
    const st = run([{ kind: "open" }, { kind: "voice_list", voices: VOICES, error: "tts_unreachable" }]);
    expect(st.phase).toBe("ready");
    expect(st.listUnavailable).toBeNull();
    expect(ttsRowViews(st)).toHaveLength(2);
  });

  it("следующий ответ со списком снимает причину", () => {
    const st = ttsPickerReducer(unavailable(), { kind: "voice_list", voices: VOICES, activeVoice: "alena" });
    expect(st.phase).toBe("ready");
    expect(st.listUnavailable).toBeNull();
  });

  it("следующий пустой ответ без причины возвращает текст про провайдера", () => {
    const st = ttsPickerReducer(unavailable(), { kind: "voice_list", voices: [] });
    expect(st.listUnavailable).toBeNull();
    expect(ttsFooterText(st).text).toBe(EMPTY_VOICES_TEXT);
  });

  it("обрыв связи причину стирает: что скажет консоль после переподключения — неизвестно", () => {
    const st = ttsPickerReducer(unavailable(), { kind: "disconnected" });
    expect(st.phase).toBe("loading");
    expect(st.listUnavailable).toBeNull();
    expect(ttsFooterText(st).text).toBe("жду список голосов от робота…");
  });

  it("меню открыли заново — на экране загрузка, а не прежняя причина: список запрошен снова", () => {
    const reopened = run([{ kind: "close" }, { kind: "open" }], unavailable());
    expect(reopened.phase).toBe("loading");
    expect(ttsHeaderText(reopened)).toBe("ГОЛОС РОБОТА · загрузка…");
    expect(ttsFooterText(reopened).text).toBe("жду список голосов от робота…");
  });

  it("оба текста пустого списка — по-русски, без латиницы", () => {
    for (const line of [NO_VOICE_LIST_TEXT, EMPTY_VOICES_TEXT]) {
      expect(line).not.toMatch(/[A-Za-z]/);
    }
  });

  it("пустые имена провайдера и голоса от консоли — «не знаю»: то, что уже известно, ими не стирается", () => {
    const st = ttsPickerReducer(populated(), {
      kind: "voice_list",
      voices: [],
      activeVoice: "",
      activeProvider: "",
      error: "tts_unreachable"
    });
    expect(st.currentVoiceId).toBe("alena");
    expect(st.activeProvider).toBe("yandex");
  });

  it("с пустыми именами и без прежнего знания голос и провайдер остаются неизвестными, а не пустой строкой", () => {
    const st = run([
      { kind: "open" },
      { kind: "voice_list", voices: VOICES, activeVoice: "", activeProvider: "" }
    ]);
    expect(st.currentVoiceId).toBeNull();
    expect(st.activeProvider).toBeNull();
    expect(ttsHeaderText(st)).toBe("ГОЛОС РОБОТА · — · сейчас: —");
  });
});

describe("ttsPickerReducer — состояние 3: populated", () => {
  it("voice_list наполняет список и активный голос/провайдер", () => {
    const st = populated();
    expect(st.phase).toBe("ready");
    expect(st.voices).toHaveLength(2);
    expect(st.currentVoiceId).toBe("alena");
    expect(st.activeProvider).toBe("yandex");
  });

  it("активный голос подсвечен, остальные — нет", () => {
    const rows = ttsRowViews(populated());
    expect(rows.map((r) => [r.voiceId, r.current])).toEqual([
      ["alena", true],
      ["male-qn-qingse", false]
    ]);
  });

  it("строка показывает display_name + язык и provider/gender/presets", () => {
    const rows = ttsRowViews(populated());
    expect(rows[0].title).toBe("Алёна · ru-RU");
    expect(rows[0].subtitle).toBe("yandex · женский · standard/friendly");
    expect(rows[1].subtitle).toBe("minimax · мужской");
  });

  it("пол голоса — по-русски; слово, которого в словаре нет, показывается как пришло", () => {
    const voices: VoiceInfo[] = [
      { voice_id: "n", display_name: "N", language: "ru", gender: "neutral" },
      { voice_id: "x", display_name: "X", language: "ru", gender: "robotic" as VoiceInfo["gender"] }
    ];
    const rows = ttsRowViews(run([{ kind: "open" }, { kind: "voice_list", voices }]));
    expect(rows.map((r) => r.subtitle)).toEqual(["нейтральный", "robotic"]);
  });

  it("select выделяет существующий голос", () => {
    const st = ttsPickerReducer(populated(), { kind: "select", voiceId: "male-qn-qingse" });
    expect(st.selectedVoiceId).toBe("male-qn-qingse");
    expect(canApply(st)).toBe(true);
  });

  it("select неизвестного голоса игнорируется", () => {
    const base = populated();
    expect(ttsPickerReducer(base, { kind: "select", voiceId: "nope" })).toBe(base);
  });

  it("header показывает провайдера и текущий голос", () => {
    expect(ttsHeaderText(populated())).toBe("ГОЛОС РОБОТА · yandex · сейчас: Алёна");
  });

  it("новый voice_list сбрасывает выбор, если голоса больше нет в списке", () => {
    const st = run(
      [
        { kind: "select", voiceId: "male-qn-qingse" },
        { kind: "voice_list", voices: [VOICES[0]], activeVoice: "alena" }
      ],
      populated()
    );
    expect(st.selectedVoiceId).toBeNull();
  });

  it("новый voice_list сохраняет выбор, если голос остался", () => {
    const st = run(
      [
        { kind: "select", voiceId: "alena" },
        { kind: "voice_list", voices: VOICES, activeVoice: "alena" }
      ],
      populated()
    );
    expect(st.selectedVoiceId).toBe("alena");
  });
});

describe("ttsPickerReducer — состояние 4: previewing", () => {
  it("preview_sent создаёт прогресс на нужном голосе", () => {
    const st = run([{ kind: "preview_sent", requestId: "r1", voiceId: "alena" }], populated());
    expect(st.preview).toEqual({
      requestId: "r1",
      voiceId: "alena",
      received: 0,
      total: 0,
      done: false
    });
    expect(canStopPreview(st)).toBe(true);
  });

  it("preview_audio считает чанки и запоминает total", () => {
    const st = run(
      [
        { kind: "preview_sent", requestId: "r1", voiceId: "alena" },
        { kind: "preview_audio", requestId: "r1", seq: 0, total: 3 },
        { kind: "preview_audio", requestId: "r1", seq: 1, total: 3 }
      ],
      populated()
    );
    expect(st.preview).toMatchObject({ received: 2, total: 3, done: false });
    expect(ttsFooterText(st).text).toBe("играет Алёна: часть 2 из 3…");
  });

  it("чанк чужого request_id игнорируется (несколько preview параллельно)", () => {
    const base = run([{ kind: "preview_sent", requestId: "r1", voiceId: "alena" }], populated());
    expect(ttsPickerReducer(base, { kind: "preview_audio", requestId: "r2", seq: 0, total: 1 })).toBe(base);
  });

  it("preview_done помечает завершение, STOP гаснет", () => {
    const st = run(
      [
        { kind: "preview_sent", requestId: "r1", voiceId: "alena" },
        { kind: "preview_audio", requestId: "r1", seq: 0, total: 1 },
        { kind: "preview_done", requestId: "r1" }
      ],
      populated()
    );
    expect(st.preview?.done).toBe(true);
    expect(canStopPreview(st)).toBe(false);
    expect(ttsFooterText(st)).toEqual({ text: "прослушан: Алёна", level: "ok" });
  });

  it("строка голоса помечена previewing только пока preview не завершён", () => {
    const running = run([{ kind: "preview_sent", requestId: "r1", voiceId: "alena" }], populated());
    expect(ttsRowViews(running)[0].previewing).toBe(true);
    const done = ttsPickerReducer(running, { kind: "preview_done", requestId: "r1" });
    expect(ttsRowViews(done)[0].previewing).toBe(false);
  });

  it("preview_error чистит прогресс и показывает reason (честный FAIL)", () => {
    const st = run(
      [
        { kind: "preview_sent", requestId: "r1", voiceId: "alena" },
        { kind: "preview_error", requestId: "r1", reason: "preview_synthesis_not_implemented_in_mvp" }
      ],
      populated()
    );
    expect(st.preview).toBeNull();
    expect(ttsFooterText(st)).toEqual({
      // Код, которого нет в словаре причин, показывается как пришёл: объяснение не выдумывается.
      text: "ОШИБКА: preview_synthesis_not_implemented_in_mvp",
      level: "bad"
    });
  });

  it("preview_error чужого request_id не трогает активный preview", () => {
    const base = run([{ kind: "preview_sent", requestId: "r1", voiceId: "alena" }], populated());
    expect(ttsPickerReducer(base, { kind: "preview_error", requestId: "r2", reason: "x" })).toBe(base);
  });

  it("preview_stopped (кнопка STOP) снимает прогресс", () => {
    const st = run(
      [
        { kind: "preview_sent", requestId: "r1", voiceId: "alena" },
        { kind: "preview_stopped" }
      ],
      populated()
    );
    expect(st.preview).toBeNull();
    expect(canStopPreview(st)).toBe(false);
  });
});

describe("ttsPickerReducer — состояние 5: applying", () => {
  it("apply_sent лочит UI", () => {
    const st = run(
      [{ kind: "select", voiceId: "alena" }, { kind: "apply_sent", voiceId: "alena" }],
      populated()
    );
    expect(st.applyingVoiceId).toBe("alena");
    expect(isInteractive(st)).toBe(false);
    expect(canApply(st)).toBe(false);
    expect(ttsHeaderText(st)).toBe("ПРИМЕНЯЮ: Алёна…");
  });

  it("второй apply_sent до ответа игнорируется", () => {
    const locked = run([{ kind: "apply_sent", voiceId: "alena" }], populated());
    expect(ttsPickerReducer(locked, { kind: "apply_sent", voiceId: "male-qn-qingse" })).toBe(locked);
  });

  it("select во время лока игнорируется", () => {
    const locked = run([{ kind: "apply_sent", voiceId: "alena" }], populated());
    expect(ttsPickerReducer(locked, { kind: "select", voiceId: "male-qn-qingse" })).toBe(locked);
  });

  it("voice_set_ack снимает лок и переносит активный голос", () => {
    const st = run(
      [
        { kind: "select", voiceId: "male-qn-qingse" },
        { kind: "apply_sent", voiceId: "male-qn-qingse" },
        { kind: "voice_set_ack", voiceId: "male-qn-qingse", preset: "friendly" }
      ],
      populated()
    );
    expect(st.applyingVoiceId).toBeNull();
    expect(st.currentVoiceId).toBe("male-qn-qingse");
    expect(st.selectedVoiceId).toBeNull();
    expect(ttsRowViews(st).find((r) => r.current)?.voiceId).toBe("male-qn-qingse");
  });

  it("voice_set_nack снимает лок и показывает ошибку в подвале, по-русски", () => {
    const st = run(
      [
        { kind: "apply_sent", voiceId: "ghost" },
        { kind: "voice_set_nack", voiceId: "ghost", reason: "voice_unavailable" }
      ],
      populated()
    );
    expect(st.applyingVoiceId).toBeNull();
    expect(st.currentVoiceId).toBe("alena"); // активный голос НЕ поменялся
    expect(ttsFooterText(st)).toEqual({ text: "ОШИБКА: голос недоступен", level: "bad" });
  });

  it("voice_set_nack.available попадает в текст ошибки (не более 4 штук)", () => {
    const st = run(
      [
        { kind: "apply_sent", voiceId: "ghost" },
        {
          kind: "voice_set_nack",
          reason: "voice_unavailable",
          available: ["alena", "filipp", "ermil", "jane", "omazh"]
        }
      ],
      populated()
    );
    expect(ttsFooterText(st).text).toBe("ОШИБКА: голос недоступен (доступно: alena, filipp, ermil, jane)");
  });

  // UX-honesty (ADR-0018, issue #2138.B): после nack picker не залипает
  // в applying — оператор должен видеть ошибку И иметь возможность
  // сразу попробовать снова (тот же голос или другой), не переоткрывая
  // меню. Без этого теста любой рефакторинг reducer'а мог бы «починить»
  // лок и оставить оператора с дохлой кнопкой APPLY.
  it("после nack picker возвращается в интерактивное состояние (UX-honesty)", () => {
    const st = run(
      [
        { kind: "select", voiceId: "male-qn-qingse" },
        { kind: "apply_sent", voiceId: "male-qn-qingse" },
        {
          kind: "voice_set_nack",
          voiceId: "male-qn-qingse",
          reason: "voice_unavailable"
        }
      ],
      populated()
    );
    expect(st.applyingVoiceId).toBeNull();
    expect(isInteractive(st)).toBe(true);
    // Тот же голос остался выбран — APPLY снова активен, можно
    // ретрайнуть без переоткрытия меню.
    expect(st.selectedVoiceId).toBe("male-qn-qingse");
    expect(canApply(st)).toBe(true);
    // Заголовок уже не «ПРИМЕНЯЮ…».
    expect(ttsHeaderText(st)).not.toContain("ПРИМЕНЯЮ");
  });

  it("после nack можно перевыбрать другой голос и снова жать APPLY", () => {
    const base = run(
      [
        { kind: "select", voiceId: "male-qn-qingse" },
        { kind: "apply_sent", voiceId: "male-qn-qingse" },
        {
          kind: "voice_set_nack",
          voiceId: "male-qn-qingse",
          reason: "voice_unavailable"
        }
      ],
      populated()
    );
    const next = ttsPickerReducer(base, { kind: "select", voiceId: "alena" });
    expect(next.selectedVoiceId).toBe("alena");
    expect(canApply(next)).toBe(true);
  });

  it("повторный apply_sent после nack снова лочит UI (nack не оставил лок-блок)", () => {
    const base = run(
      [
        { kind: "apply_sent", voiceId: "alena" },
        { kind: "voice_set_nack", voiceId: "alena", reason: "voice_unavailable" }
      ],
      populated()
    );
    expect(base.applyingVoiceId).toBeNull();
    const retried = ttsPickerReducer(base, { kind: "apply_sent", voiceId: "alena" });
    expect(retried.applyingVoiceId).toBe("alena");
    expect(isInteractive(retried)).toBe(false);
  });

  // Симуляция applyTimeout (main.ts: armApplyTimeout, 6с без ответа):
  // таймер шлёт `voice_set_nack` с reason="нет ответа от робота". Тот же
  // reducer-путь, что и серверный nack — тест гарантирует, что footer
  // рисует именно этот текст (а не выдуманный «применилось»).
  it("applyTimeout: nack('нет ответа от робота') рисуется честно в footer", () => {
    const st = run(
      [
        { kind: "apply_sent", voiceId: "alena" },
        {
          kind: "voice_set_nack",
          voiceId: "alena",
          reason: "нет ответа от робота"
        }
      ],
      populated()
    );
    expect(st.applyingVoiceId).toBeNull();
    expect(isInteractive(st)).toBe(true);
    expect(ttsFooterText(st)).toEqual({
      text: "ОШИБКА: нет ответа от робота",
      level: "bad"
    });
    // Заголовок не «ПРИМЕНЯЮ» — оператор видит, что действие отменилось.
    expect(ttsHeaderText(st)).not.toContain("ПРИМЕНЯЮ");
  });
});

describe("ttsPickerReducer — close / disconnect", () => {
  it("close скрывает меню и чистит preview/ошибку", () => {
    const st = run(
      [
        { kind: "preview_sent", requestId: "r1", voiceId: "alena" },
        { kind: "close" }
      ],
      populated()
    );
    expect(st.phase).toBe("closed");
    expect(st.preview).toBeNull();
    expect(st.error).toBeNull();
  });

  it("disconnected обнуляет активный голос (после разрыва он не факт, ADR-0018)", () => {
    const st = run([{ kind: "disconnected" }], populated());
    expect(st.phase).toBe("loading");
    expect(st.currentVoiceId).toBeNull();
    expect(st.applyingVoiceId).toBeNull();
    expect(st.preview).toBeNull();
  });

  it("disconnected на закрытом меню его не открывает", () => {
    const st = ttsPickerReducer(INITIAL_TTS_PICKER_STATE, { kind: "disconnected" });
    expect(st.phase).toBe("closed");
  });

  it("disconnected снимает лок apply (ответа уже не будет)", () => {
    const st = run([{ kind: "apply_sent", voiceId: "alena" }, { kind: "disconnected" }], populated());
    expect(st.applyingVoiceId).toBeNull();
    expect(isInteractive(st)).toBe(true);
  });
});

describe("parseTtsTargetId — маршрутизация клика указателя", () => {
  it("строка голоса", () => {
    expect(parseTtsTargetId(selectTargetId("alena"))).toEqual({ kind: "select", voiceId: "alena" });
  });

  it("кнопка PREVIEW строки", () => {
    expect(parseTtsTargetId(previewTargetId("alena"))).toEqual({ kind: "preview", voiceId: "alena" });
  });

  it("кнопки меню", () => {
    expect(parseTtsTargetId(APPLY_TARGET_ID)).toEqual({ kind: "apply" });
    expect(parseTtsTargetId(STOP_TARGET_ID)).toEqual({ kind: "stop" });
    expect(parseTtsTargetId(CLOSE_TARGET_ID)).toEqual({ kind: "close" });
    expect(parseTtsTargetId(LAUNCH_TARGET_ID)).toEqual({ kind: "launch" });
  });

  it("id панели и строки stream_menu — не наши (клик уходит дальше)", () => {
    expect(parseTtsTargetId("p1")).toBeNull();
    expect(parseTtsTargetId("menu:camera_rear")).toBeNull();
    expect(parseTtsTargetId("main_screen")).toBeNull();
  });

  it("не путает префикс в середине id", () => {
    expect(parseTtsTargetId("panel_tts:apply")).toBeNull();
  });

  it("пустой voice_id → null (не создаём безымянную цель)", () => {
    expect(parseTtsTargetId(`${TTS_TARGET_PREFIX}voice:`)).toBeNull();
    expect(parseTtsTargetId(`${TTS_TARGET_PREFIX}preview:`)).toBeNull();
  });

  it("неизвестный суффикс → null", () => {
    expect(parseTtsTargetId(`${TTS_TARGET_PREFIX}wat`)).toBeNull();
  });

  it("id голоса с двоеточием внутри разбирается целиком", () => {
    expect(parseTtsTargetId(selectTargetId("minimax:male-qn"))).toEqual({
      kind: "select",
      voiceId: "minimax:male-qn"
    });
  });
});

describe("newPreviewRequestId", () => {
  it("использует переданный uuid-генератор", () => {
    expect(newPreviewRequestId(Math.random, () => "uuid-1")).toBe("uuid-1");
  });

  it("fallback без crypto даёт непустую строку с префиксом pv-", () => {
    const saved = globalThis.crypto;
    delete (globalThis as { crypto?: unknown }).crypto;
    try {
      const id = newPreviewRequestId(() => 0.5);
      expect(id.startsWith("pv-")).toBe(true);
      expect(id.length).toBeGreaterThan(4);
    } finally {
      Object.defineProperty(globalThis, "crypto", { value: saved, configurable: true });
    }
  });
});

describe("footer подсказки в обычном состоянии", () => {
  it("без выбора — подсказка: что можно сделать с голосом", () => {
    expect(ttsFooterText(populated())).toEqual({
      text: "выберите голос: СЛУШАТЬ или ПРИМЕНИТЬ",
      level: "ok"
    });
  });

  it("с выбором — что применится", () => {
    const st = ttsPickerReducer(populated(), { kind: "select", voiceId: "alena" });
    expect(ttsFooterText(st).text).toBe("выбран Алёна — нажмите ПРИМЕНИТЬ");
  });

  it("ошибка приоритетнее прогресса preview", () => {
    const st = run(
      [
        { kind: "apply_sent", voiceId: "ghost" },
        { kind: "voice_set_nack", reason: "tts_unreachable" }
      ],
      populated()
    );
    expect(ttsFooterText(st).level).toBe("bad");
  });
});

// ---------------------------------------------------------------------------
// Листание списка голосов.
//
// У yandex 11 голосов, у minimax 10 (tts_voice_registry.PROVIDER_VOICES), а в
// меню помещается страница — PAGE_SIZE строк (пять: с восемью меню над пультом
// выходило мельче нормы, issue #5827). До листания последние голоса просто не
// отображались, и выбрать их было нечем.
// ---------------------------------------------------------------------------

describe("листание списка голосов", () => {
  const many = (n: number): VoiceInfo[] =>
    Array.from({ length: n }, (_, i) => ({
      voice_id: `v${i}`,
      display_name: `Voice ${i}`,
      language: "ru",
      gender: "male" as const
    }));

  function ready(n: number): TtsPickerState {
    return [
      { kind: "open" } as TtsPickerAction,
      { kind: "voice_list", voices: many(n) } as TtsPickerAction
    ].reduce(ttsPickerReducer, INITIAL_TTS_PICKER_STATE);
  }

  it("первая страница — ровно PAGE_SIZE строк", () => {
    const s = ready(11);
    expect(ttsRowViews(s)).toHaveLength(PAGE_SIZE);
    expect(ttsRowViews(s)[0].voiceId).toBe("v0");
  });

  it("страница — пять строк: цели луча и текст над пультом в норме только так (issue #5827)", () => {
    expect(PAGE_SIZE).toBe(5);
    expect(pageCount(11)).toBe(3);
    expect(pageCount(10)).toBe(2);
  });

  it("следующие страницы показывают остаток, а не обрезают список", () => {
    const second = ttsPickerReducer(ready(11), { kind: "page", delta: 1 });
    expect(ttsRowViews(second).map((r) => r.voiceId)).toEqual(["v5", "v6", "v7", "v8", "v9"]);
    const third = ttsPickerReducer(second, { kind: "page", delta: 1 });
    expect(ttsRowViews(third).map((r) => r.voiceId)).toEqual(["v10"]);
  });

  it("каждый голос достижим хотя бы на одной странице", () => {
    let s = ready(11);
    const seen = new Set<string>();
    for (let i = 0; i < pageCount(11); i++) {
      for (const r of ttsRowViews(s)) seen.add(r.voiceId);
      s = ttsPickerReducer(s, { kind: "page", delta: 1 });
    }
    expect(seen.size).toBe(11);
  });

  it("меню открывается на странице с голосом, которым робот говорит сейчас", () => {
    // На странице пять строк: голос робота мог бы оказаться за листанием, и оператор не видел бы отметку «СЕЙЧАС».
    const opened = [
      { kind: "open" } as TtsPickerAction,
      { kind: "voice_list", voices: many(11), activeVoice: "v7" } as TtsPickerAction
    ].reduce(ttsPickerReducer, INITIAL_TTS_PICKER_STATE);
    expect(opened.page).toBe(1);
    expect(ttsRowViews(opened).find((row) => row.current)?.voiceId).toBe("v7");
    expect(pageOfVoice(many(11), "v10")).toBe(2);
    expect(pageOfVoice(many(11), "v0")).toBe(0);
  });

  it("голоса робота в списке нет или он неизвестен — первая страница", () => {
    expect(pageOfVoice(many(11), "ghost")).toBe(0);
    expect(pageOfVoice(many(11), null)).toBe(0);
    const opened = [
      { kind: "open" } as TtsPickerAction,
      { kind: "voice_list", voices: many(11), activeVoice: "ghost" } as TtsPickerAction
    ].reduce(ttsPickerReducer, INITIAL_TTS_PICKER_STATE);
    expect(opened.page).toBe(0);
  });

  it("список обновился, пока оператор листает, — его страница остаётся", () => {
    const paged = ttsPickerReducer(ready(11), { kind: "page", delta: 1 });
    expect(paged.page).toBe(1);
    const refreshed = ttsPickerReducer(paged, { kind: "voice_list", voices: many(11), activeVoice: "v0" });
    expect(refreshed.page).toBe(1);
  });

  it("закрыли на третьей странице и открыли снова — опять страница голоса робота, а не последняя просмотренная", () => {
    let s = [
      { kind: "open" } as TtsPickerAction,
      { kind: "voice_list", voices: many(11), activeVoice: "v1" } as TtsPickerAction
    ].reduce(ttsPickerReducer, INITIAL_TTS_PICKER_STATE);
    s = ttsPickerReducer(ttsPickerReducer(s, { kind: "page", delta: 1 }), { kind: "page", delta: 1 });
    expect(s.page).toBe(2);
    s = ttsPickerReducer(s, { kind: "close" });
    s = ttsPickerReducer(s, { kind: "open" });
    s = ttsPickerReducer(s, { kind: "voice_list", voices: many(11), activeVoice: "v1" });
    expect(s.page).toBe(0);
  });

  it("список, спрошенный при подключении, меню не открывает и открытие не съедает: меню — на странице голоса робота", () => {
    // Консоль площадки 16.12 (#5827): шлем спрашивает список при подключении для пульта «ГОЛОС». Закрытое меню
    // получало от него фазу ready, «open» после этого ничего не делал, и меню открывалось на первой странице.
    let s = ttsPickerReducer(INITIAL_TTS_PICKER_STATE, {
      kind: "voice_list",
      voices: many(15),
      activeVoice: "v12",
      operatorVoice: "v0"
    });
    expect(s.phase).toBe("closed");
    expect(isInteractive(s)).toBe(false);
    expect(ttsRowViews(s)).toEqual([]);
    // Знание из списка не теряется: имя голоса для пульта и голос ТАРС уже известны.
    expect(s.currentVoiceId).toBe("v12");
    expect(s.voices).toHaveLength(15);
    expect(s.operatorVoiceId).toBe("v0");
    s = ttsPickerReducer(s, { kind: "open" });
    expect(s.phase).toBe("loading");
    s = ttsPickerReducer(s, { kind: "voice_list", voices: many(15), activeVoice: "v12", operatorVoice: "v0" });
    expect(s.phase).toBe("ready");
    expect(s.page).toBe(2);
    expect(ttsRowViews(s).find((row) => row.current)?.voiceId).toBe("v12");
  });

  it("за границы списка не уходит", () => {
    const first = ready(11);
    expect(ttsPickerReducer(first, { kind: "page", delta: -1 })).toBe(first);
    let last = first;
    for (let step = 1; step < pageCount(11); step += 1) last = ttsPickerReducer(last, { kind: "page", delta: 1 });
    expect(last.page).toBe(pageCount(11) - 1);
    expect(ttsPickerReducer(last, { kind: "page", delta: 1 })).toBe(last);
  });

  it("короткий список — одна страница, стрелки не нужны", () => {
    const info = ttsPageInfo(ready(5));
    expect(info.pages).toBe(1);
    expect(info.hasPrev).toBe(false);
    expect(info.hasNext).toBe(false);
  });

  it("укоротившийся список не оставляет страницу за своим концом", () => {
    const s = ttsPickerReducer(ready(11), { kind: "page", delta: 1 });
    expect(s.page).toBe(1);
    const shrunk = ttsPickerReducer(s, { kind: "voice_list", voices: many(3) });
    expect(shrunk.page).toBe(0);
    expect(ttsRowViews(shrunk)).toHaveLength(3);
  });

  it("во время apply листать нельзя — UI залочен", () => {
    const locked = ttsPickerReducer(ready(11), { kind: "apply_sent", voiceId: "v0" });
    expect(ttsPickerReducer(locked, { kind: "page", delta: 1 })).toBe(locked);
  });

  it("id стрелок разбираются в действие листания", () => {
    expect(parseTtsTargetId(PREV_PAGE_TARGET_ID)).toEqual({ kind: "page", delta: -1 });
    expect(parseTtsTargetId(NEXT_PAGE_TARGET_ID)).toEqual({ kind: "page", delta: 1 });
  });

  it("футер сообщает, что список длиннее страницы", () => {
    const text = ttsFooterText(ready(11)).text;
    expect(text).toBe("голоса 1–5 из 11 · ◀ ▶ листать");
  });

  it("на странице один голос — «11 из 11», а не «11–11 из 11»", () => {
    let s = ready(11);
    for (let step = 1; step < pageCount(11); step += 1) s = ttsPickerReducer(s, { kind: "page", delta: 1 });
    expect(ttsPageRangeText(ttsPageInfo(s))).toBe("11 из 11");
    expect(ttsFooterText(s).text).toBe("голоса 11 из 11 · ◀ ▶ листать");
    expect(ttsPageRangeText(ttsPageInfo(ready(11)))).toBe("1–5 из 11");
  });
});

// ---------------------------------------------------------------------------
// Слова меню — по-русски (issue #5827). Меню выбора голоса было единственным
// местом мостика на английском: «TTS VOICES · now:», «PREVIEW», «APPLY».
// ---------------------------------------------------------------------------

describe("слова меню: по-русски, кроме имён", () => {
  const voices: VoiceInfo[] = [
    { voice_id: "alena", display_name: "Алёна", language: "ru", gender: "female", provider: "yandex" },
    { voice_id: "filipp", display_name: "Филипп", language: "ru", gender: "male", provider: "yandex" }
  ];
  const ready = run([{ kind: "open" }, { kind: "voice_list", voices, activeVoice: "alena", activeProvider: "yandex" }]);
  /** Имена, которые в текстах остаются как есть: провайдер, id голоса, язык. */
  const NAMES = /\b(yandex|alena|filipp|ghost|ru)\b/g;

  const states: Array<[string, TtsPickerState]> = [
    ["загрузка", run([{ kind: "open" }])],
    ["пустой список", run([{ kind: "open" }, { kind: "voice_list", voices: [] }])],
    ["список", ready],
    ["выбран голос", ttsPickerReducer(ready, { kind: "select", voiceId: "filipp" })],
    ["голос применяется", ttsPickerReducer(ready, { kind: "apply_sent", voiceId: "filipp" })],
    ["играет", run([{ kind: "preview_sent", requestId: "r", voiceId: "alena" }, { kind: "preview_audio", requestId: "r", seq: 0, total: 4 }], ready)],
    ["прослушан", run([{ kind: "preview_sent", requestId: "r", voiceId: "alena" }, { kind: "preview_done", requestId: "r" }], ready)],
    ["отказ: голос недоступен", run([{ kind: "apply_sent", voiceId: "ghost" }, { kind: "voice_set_nack", voiceId: "ghost", reason: "voice_unavailable" }], ready)],
    ["отказ: синтез недоступен", run([{ kind: "preview_sent", requestId: "r", voiceId: "alena" }, { kind: "preview_error", requestId: "r", reason: "tts_unreachable" }], ready)],
    ["нет связи", run([{ kind: "preview_error", requestId: "", reason: "not connected" }], ready)]
  ];

  it.each(states)("%s: в заголовке, подвале и строках нет латиницы, кроме имён", (_name, state) => {
    const texts = [ttsHeaderText(state), ttsFooterText(state).text];
    for (const row of ttsRowViews(state)) texts.push(row.title, row.subtitle);
    for (const text of texts) {
      expect(text.replace(NAMES, ""), text).not.toMatch(/[A-Za-z]/);
    }
  });

  it("известные причины отказа названы словами оператора, неизвестные показаны как пришли", () => {
    expect(ttsErrorText("voice_unavailable")).toBe("ОШИБКА: голос недоступен");
    expect(ttsErrorText("tts_unreachable")).toBe("ОШИБКА: синтез речи недоступен");
    expect(ttsErrorText("timeout")).toBe("ОШИБКА: робот не ответил");
    expect(ttsErrorText("rate_limited")).toBe("ОШИБКА: слишком часто, подождите");
    expect(ttsErrorText("too_many")).toBe("ОШИБКА: уже играет другой голос");
    expect(ttsErrorText("too_many_concurrent_previews")).toBe("ОШИБКА: уже играет другой голос");
    expect(ttsErrorText("not connected")).toBe("ОШИБКА: нет связи с консолью");
    expect(ttsErrorText("something_new")).toBe("ОШИБКА: something_new");
  });
});
