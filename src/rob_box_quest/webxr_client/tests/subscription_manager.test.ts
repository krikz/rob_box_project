import { describe, it, expect } from "vitest";
import {
  SubscriptionManager,
  SUBSCRIPTIONS_STORAGE_KEY,
  SILENT_PLACEHOLDER_AFTER_MS,
  clockText,
  nextRate,
  parsePersisted,
  videoPlaceholderLines,
  profileConfig,
  type SubscriptionStorage,
  type SubscriptionTransport
} from "../src/state/subscription_manager";

const TOPICS = [
  "camera_rear",
  "camera_ceiling",
  "camera_oak_depth",
  "lidar_2d",
  "map_2d",
  "robot_status",
  "voice_state"
];

class FakeTransport implements SubscriptionTransport {
  calls: string[] = [];
  subscribe(topic: string, maxHz: number | null): void {
    this.calls.push(`sub ${topic} ${maxHz ?? "-"}`);
  }
  unsubscribe(topic: string): void {
    this.calls.push(`unsub ${topic}`);
  }
}

class MemStorage implements SubscriptionStorage {
  data = new Map<string, string>();
  getItem(k: string): string | null {
    return this.data.get(k) ?? null;
  }
  setItem(k: string, v: string): void {
    this.data.set(k, v);
  }
}

function make(storage: SubscriptionStorage | null = null): SubscriptionManager {
  return new SubscriptionManager({ topics: TOPICS, mainVideoTopic: "camera_rear", storage });
}

describe("profiles", () => {
  it("LAN: everything on, no limit", () => {
    for (const t of TOPICS) expect(profileConfig("lan", t, "camera_rear")).toEqual({ enabled: true, maxHz: null });
  });

  it("Интернет: main camera 5 Hz, other cameras off, lidar 5 Hz", () => {
    const m = make();
    m.applyProfile("internet");
    expect(m.config("camera_rear")).toEqual({ enabled: true, maxHz: 5 });
    expect(m.config("camera_ceiling")?.enabled).toBe(false);
    expect(m.config("camera_oak_depth")?.enabled).toBe(false);
    expect(m.config("lidar_2d")).toEqual({ enabled: true, maxHz: 5 });
    for (const t of ["map_2d", "robot_status", "voice_state"]) {
      expect(m.config(t)).toEqual({ enabled: true, maxHz: null });
    }
  });

  it("Минимум: no video, lidar 2 Hz", () => {
    const m = make();
    m.applyProfile("minimum");
    for (const t of TOPICS.filter((x) => x.startsWith("camera_"))) expect(m.config(t)?.enabled).toBe(false);
    expect(m.config("lidar_2d")).toEqual({ enabled: true, maxHz: 2 });
    expect(m.config("robot_status")?.enabled).toBe(true);
    expect(m.config("voice_state")?.enabled).toBe(true);
    expect(m.config("map_2d")?.enabled).toBe(true);
  });

  it("manual edit switches to «Свой»", () => {
    const m = make();
    m.applyProfile("internet");
    m.toggle("camera_ceiling");
    expect(m.profile()).toBe("custom");
    expect(m.config("camera_ceiling")?.enabled).toBe(true);
  });
});

describe("transport sync", () => {
  it("attach subscribes all enabled streams with their rate", () => {
    const m = make();
    m.applyProfile("minimum");
    const t = new FakeTransport();
    m.attach(t);
    expect(t.calls).toEqual(["sub lidar_2d 2", "sub map_2d -", "sub robot_status -", "sub voice_state -"]);
  });

  it("profile switch sends only the diff (unsub, resub with new rate)", () => {
    const m = make();
    const t = new FakeTransport();
    m.attach(t);
    t.calls = [];
    m.applyProfile("internet");
    expect(t.calls).toEqual([
      "unsub camera_ceiling",
      "unsub camera_oak_depth",
      "sub camera_rear 5",
      "sub lidar_2d 5"
    ]);
    t.calls = [];
    m.applyProfile("internet");
    expect(t.calls).toEqual([]);
  });

  it("cycleRate resubscribes with the next step", () => {
    const m = make();
    const t = new FakeTransport();
    m.attach(t);
    t.calls = [];
    m.cycleRate("camera_rear");
    expect(t.calls).toEqual(["sub camera_rear 15"]);
    expect(m.profile()).toBe("custom");
  });

  it("detach + attach (reconnect) resubscribes everything", () => {
    const m = make();
    m.applyProfile("minimum");
    const t1 = new FakeTransport();
    m.attach(t1);
    m.detach();
    m.toggle("camera_rear"); // без транспорта — ничего не шлём
    const t2 = new FakeTransport();
    m.attach(t2);
    expect(t2.calls).toContain("sub camera_rear -");
    expect(t2.calls).toHaveLength(5);
  });

});

describe("layout reset (R) — setVideoTopics", () => {
  it("new panel topics get subscribed, dropped video topics unsubscribed; non-video untouched", () => {
    // Сцена показывала camera_front на боковой панели, сброс раскладки вернул camera_oak_depth.
    const m = new SubscriptionManager({
      topics: TOPICS.map((topic) => (topic === "camera_oak_depth" ? "camera_front" : topic)),
      mainVideoTopic: "camera_rear",
      storage: null
    });
    const t = new FakeTransport();
    m.attach(t);
    t.calls = [];
    m.setVideoTopics(["camera_rear", "camera_ceiling", "camera_oak_depth"]);
    expect(t.calls).toEqual(["unsub camera_front", "sub camera_oak_depth -"]);
    expect(m.topics()).toEqual(["camera_rear", "camera_ceiling", "camera_oak_depth", "lidar_2d", "map_2d", "robot_status", "voice_state"]);
  });

  it("same set → no traffic, no emit", () => {
    const m = make();
    const t = new FakeTransport();
    m.attach(t);
    t.calls = [];
    let emits = 0;
    m.onChange(() => (emits += 1));
    m.setVideoTopics(["camera_rear", "camera_ceiling", "camera_oak_depth"]);
    expect(t.calls).toEqual([]);
    expect(emits).toBe(0);
  });

  it("new topic takes the current profile config (Интернет: extra camera off)", () => {
    const m = make();
    m.applyProfile("internet");
    const t = new FakeTransport();
    m.attach(t);
    t.calls = [];
    m.setVideoTopics(["camera_rear", "camera_ceiling", "camera_front"]);
    expect(m.config("camera_front")).toEqual({ enabled: false, maxHz: null });
    expect(t.calls).toEqual([]); // oak_depth и так был выключен профилем
  });
});

describe("videoPlaceholderLines", () => {
  it("covers the last frame immediately on link loss, preserving disabled labels", () => {
    const m = make();
    m.applyProfile("lan");
    expect(videoPlaceholderLines(m.view(), "camera_rear", true)?.[0]).toBe("СВЯЗЬ ПОТЕРЯНА");
    expect(videoPlaceholderLines(m.view(), "camera_rear", false)).toBeNull();
    m.applyProfile("minimum");
    expect(videoPlaceholderLines(m.view(), "camera_rear", true)?.[0]).toBe("ПОТОК ВЫКЛЮЧЕН");
  });

  it("only for disabled video streams; names the profile and the stream in the operator's words (#5837)", () => {
    const m = make();
    m.applyProfile("minimum");
    const lines = videoPlaceholderLines(m.view(), "camera_rear")!;
    expect(lines[0]).toBe("ПОТОК ВЫКЛЮЧЕН");
    expect(lines.join(" ")).toContain("Минимум");
    expect(lines).toContain("цветная камера");
    // Имени из каталога на экране нет.
    expect(lines.join(" ")).not.toContain("camera_rear");
    m.applyProfile("lan");
    expect(videoPlaceholderLines(m.view(), "camera_rear")).toBeNull();
    expect(videoPlaceholderLines(m.view(), "lidar_2d")).toBeNull();
    expect(videoPlaceholderLines(m.view(), "camera_unknown")).toBeNull();
  });
});

describe("тишина потока: «НЕТ КАДРОВ» (issue #5889)", () => {
  /** Тики раз в секунду от `fromMs` до `toMs` включительно. */
  function ticks(m: SubscriptionManager, fromMs: number, toMs: number): void {
    for (let t = fromMs; t <= toMs; t += 1000) m.tick(t);
  }

  function attached(): SubscriptionManager {
    const m = make();
    m.attach(new FakeTransport());
    return m;
  }

  it("подписанный видеопоток молчит 5 с — заглушка с потоком словами оператора и временем начала тишины", () => {
    const m = attached();
    ticks(m, 1000, 5000);
    // 4 с тишины — ещё не беда: камера могла на миг задуматься.
    expect(videoPlaceholderLines(m.view(), "camera_rear")).toBeNull();
    m.tick(6000);
    const lines = videoPlaceholderLines(m.view(), "camera_rear")!;
    expect(lines[0]).toBe("НЕТ КАДРОВ");
    expect(lines).toContain("цветная камера");
    expect(lines).toContain(`молчит с ${clockText(1000)}`);
    expect(lines.join(" ")).not.toContain("camera_rear");
    const cam = m.view().streams.find((s) => s.topic === "camera_rear")!;
    expect(cam.silentMs).toBe(SILENT_PLACEHOLDER_AFTER_MS);
    expect(cam.silentSinceMs).toBe(1000);
    // Текст не меняется каждую секунду: на экране время начала, а не счётчик.
    m.tick(7000);
    expect(videoPlaceholderLines(m.view(), "camera_rear")).toEqual(lines);
  });

  it("живой поток не молчит, даже на самой редкой частоте пульта (1 Гц)", () => {
    const m = attached();
    m.setMaxHz("camera_rear", 1);
    for (let t = 0; t <= 20_000; t += 1000) {
      m.recordFrame("camera_rear", 30_000);
      m.tick(t);
    }
    expect(videoPlaceholderLines(m.view(), "camera_rear")).toBeNull();
    expect(m.view().streams.find((s) => s.topic === "camera_rear")!.silentMs).toBe(0);
  });

  it("первый кадр после тишины снимает заглушку сразу и один раз извещает сцену", () => {
    const m = attached();
    ticks(m, 0, 6000);
    expect(videoPlaceholderLines(m.view(), "camera_rear")).not.toBeNull();
    let notified = 0;
    m.onChange(() => (notified += 1));
    m.recordFrame("camera_rear", 30_000);
    expect(notified).toBe(1);
    expect(videoPlaceholderLines(m.view(), "camera_rear")).toBeNull();
    // Дальше кадры идут как обычно — без лишних перерисовок до тика.
    m.recordFrame("camera_rear", 30_000);
    expect(notified).toBe(1);
  });

  it("кадр до порога заглушки сцену не дёргает", () => {
    const m = attached();
    ticks(m, 0, 3000);
    let notified = 0;
    m.onChange(() => (notified += 1));
    m.recordFrame("camera_rear", 30_000);
    expect(notified).toBe(0);
    expect(m.view().streams.find((s) => s.topic === "camera_rear")!.silentMs).toBe(0);
  });

  it("выключенный поток — «ПОТОК ВЫКЛЮЧЕН», а не «НЕТ КАДРОВ»", () => {
    const m = attached();
    ticks(m, 0, 6000);
    m.setEnabled("camera_ceiling", false);
    expect(videoPlaceholderLines(m.view(), "camera_ceiling")![0]).toBe("ПОТОК ВЫКЛЮЧЕН");
    ticks(m, 7000, 12_000);
    expect(videoPlaceholderLines(m.view(), "camera_ceiling")![0]).toBe("ПОТОК ВЫКЛЮЧЕН");
  });

  it("ожидание и разрыв связи тишиной не считаются; после возврата счёт с нуля", () => {
    const m = attached();
    ticks(m, 0, 6000);
    expect(videoPlaceholderLines(m.view(), "camera_rear")![0]).toBe("НЕТ КАДРОВ");
    m.setStandby(true);
    expect(videoPlaceholderLines(m.view(), "camera_rear")).toBeNull();
    ticks(m, 7000, 20_000);
    expect(videoPlaceholderLines(m.view(), "camera_rear")).toBeNull();
    m.setStandby(false);
    // Подписка встала заново сразу после тика 20 000 — тишина считается с него.
    ticks(m, 21_000, 24_000);
    expect(videoPlaceholderLines(m.view(), "camera_rear")).toBeNull();
    m.tick(25_000);
    expect(videoPlaceholderLines(m.view(), "camera_rear")![0]).toBe("НЕТ КАДРОВ");
    expect(m.view().streams.find((s) => s.topic === "camera_rear")!.silentSinceMs).toBe(20_000);
    m.detach();
    expect(videoPlaceholderLines(m.view(), "camera_rear")).toBeNull();
    ticks(m, 26_000, 40_000);
    expect(videoPlaceholderLines(m.view(), "camera_rear")).toBeNull();
  });

  it("без транспорта (страница ещё не вошла) тишины нет", () => {
    const m = make();
    ticks(m, 0, 10_000);
    expect(videoPlaceholderLines(m.view(), "camera_rear")).toBeNull();
  });

  it("смена ширины кадра (#5788) тишину не сбрасывает; новая подписка после выключения — сбрасывает", () => {
    const m = attached();
    ticks(m, 0, 3000);
    m.setMaxWidth("camera_rear", 640);
    ticks(m, 4000, 5000);
    expect(videoPlaceholderLines(m.view(), "camera_rear")![0]).toBe("НЕТ КАДРОВ");
    m.setEnabled("camera_rear", false);
    m.setEnabled("camera_rear", true);
    expect(videoPlaceholderLines(m.view(), "camera_rear")).toBeNull();
    ticks(m, 6000, 9000);
    expect(videoPlaceholderLines(m.view(), "camera_rear")).toBeNull();
    m.tick(10_000);
    expect(videoPlaceholderLines(m.view(), "camera_rear")![0]).toBe("НЕТ КАДРОВ");
  });

  it("молчащий невидеопоток заглушки не получает", () => {
    const m = attached();
    ticks(m, 0, 10_000);
    expect(m.view().streams.find((s) => s.topic === "lidar_2d")!.silentMs).toBe(10_000);
    expect(videoPlaceholderLines(m.view(), "lidar_2d")).toBeNull();
  });

  it("clockText — ЧЧ:ММ:СС по часам страницы", () => {
    const at = new Date(2026, 11, 15, 8, 5, 9).getTime();
    expect(clockText(at)).toBe("08:05:09");
  });
});

describe("bandwidth meter", () => {
  it("computes kbit/s and fps with EMA, total sums streams", () => {
    const m = make();
    m.tick(0);
    for (let i = 0; i < 10; i++) m.recordFrame("camera_rear", 12_500); // 10 × 100 кбит
    m.recordFrame("lidar_2d", 1_250);
    m.tick(1000);
    let v = m.view();
    const cam = v.streams.find((s) => s.topic === "camera_rear")!;
    // alpha 0.5: 0.5 × 1000 kbit/s
    expect(cam.kbps).toBeCloseTo(500);
    expect(cam.fps).toBeCloseTo(5);
    expect(v.totalKbps).toBeCloseTo(505);
    // тишина — EMA затухает
    m.tick(2000);
    v = m.view();
    expect(v.streams.find((s) => s.topic === "camera_rear")!.kbps).toBeCloseTo(250);
  });

  it("ignores unknown topics and non-advancing clock", () => {
    const m = make();
    m.recordFrame("nope", 100);
    m.tick(1000);
    m.tick(1000);
    expect(m.view().totalKbps).toBe(0);
  });

  it("notifies listeners on tick and on edits", () => {
    const m = make();
    let n = 0;
    m.onChange(() => (n += 1));
    m.tick(0);
    m.tick(500);
    m.toggle("map_2d");
    expect(n).toBe(2);
  });
});

describe("persistence", () => {
  it("profile survives restart", () => {
    const s = new MemStorage();
    make(s).applyProfile("minimum");
    const m2 = make(s);
    expect(m2.profile()).toBe("minimum");
    expect(m2.config("camera_rear")?.enabled).toBe(false);
  });

  it("custom configs survive restart", () => {
    const s = new MemStorage();
    const m = make(s);
    m.setMaxHz("camera_rear", 10);
    m.setEnabled("camera_ceiling", false);
    const m2 = make(s);
    expect(m2.profile()).toBe("custom");
    expect(m2.config("camera_rear")).toEqual({ enabled: true, maxHz: 10 });
    expect(m2.config("camera_ceiling")?.enabled).toBe(false);
  });

  it("garbage or throwing storage falls back to LAN", () => {
    const s = new MemStorage();
    s.setItem(SUBSCRIPTIONS_STORAGE_KEY, "{not json");
    expect(make(s).profile()).toBe("lan");
    const throwing: SubscriptionStorage = {
      getItem: () => {
        throw new Error("denied");
      },
      setItem: () => {
        throw new Error("quota");
      }
    };
    const m = make(throwing);
    expect(m.profile()).toBe("lan");
    expect(() => m.applyProfile("internet")).not.toThrow();
  });

  it("parsePersisted sanitizes bad entries", () => {
    const p = parsePersisted(
      JSON.stringify({ profile: "custom", custom: { a: { enabled: true, maxHz: -1 }, b: { enabled: "x" } } })
    );
    expect(p).toEqual({ profile: "custom", custom: { a: { enabled: true, maxHz: null } } });
    expect(parsePersisted(JSON.stringify({ profile: "wat" }))).toBeNull();
  });
});

describe("nextRate", () => {
  it("cycles through steps", () => {
    expect(nextRate(null)).toBe(15);
    expect(nextRate(1)).toBe(null);
    expect(nextRate(7)).toBe(null);
  });
});

// ── issue #5660: служебные потоки и слои местной навигации ───────────────

describe("service streams (issue #5660)", () => {
  const BRIDGE_TOPICS = [...TOPICS, "nav_path", "nav_local_path", "costmap_local"];
  const SERVICE = ["robot_status", "voice_state"];

  function makeBridge(storage: SubscriptionStorage | null = null): SubscriptionManager {
    return new SubscriptionManager({
      topics: BRIDGE_TOPICS,
      mainVideoTopic: "camera_rear",
      serviceTopics: SERVICE,
      storage
    });
  }

  it("have no row on the console: eight rows with three cameras and five layers", () => {
    const rows = makeBridge()
      .view()
      .streams.map((s) => s.topic);
    expect(rows).toEqual([
      "camera_rear",
      "camera_ceiling",
      "camera_oak_depth",
      "lidar_2d",
      "map_2d",
      "nav_path",
      "nav_local_path",
      "costmap_local"
    ]);
  });

  it("are subscribed in every profile, without a rate limit", () => {
    for (const profile of ["lan", "internet", "minimum"] as const) {
      const m = makeBridge();
      m.applyProfile(profile);
      const t = new FakeTransport();
      m.attach(t);
      expect(t.calls, profile).toContain("sub robot_status -");
      expect(t.calls, profile).toContain("sub voice_state -");
    }
  });

  it("cannot be switched off or slowed down by hand", () => {
    const m = makeBridge();
    const t = new FakeTransport();
    m.attach(t);
    t.calls = [];
    m.toggle("robot_status");
    m.cycleRate("voice_state");
    m.setEnabled("voice_state", false);
    expect(t.calls).toEqual([]);
    expect(m.profile()).toBe("lan");
    expect(m.config("robot_status")).toEqual({ enabled: true, maxHz: null });
    expect(m.config("voice_state")).toEqual({ enabled: true, maxHz: null });
  });

  it("a setting saved while they still had buttons does not keep them off", () => {
    const storage = new MemStorage();
    storage.setItem(
      SUBSCRIPTIONS_STORAGE_KEY,
      JSON.stringify({
        profile: "custom",
        custom: {
          robot_status: { enabled: false, maxHz: null },
          voice_state: { enabled: true, maxHz: 1 },
          lidar_2d: { enabled: false, maxHz: null }
        }
      })
    );
    const m = makeBridge(storage);
    expect(m.config("robot_status")).toEqual({ enabled: true, maxHz: null });
    expect(m.config("voice_state")).toEqual({ enabled: true, maxHz: null });
    // Остальное из сохранённого — как было.
    expect(m.config("lidar_2d")?.enabled).toBe(false);
  });

  it("their traffic is still in the total", () => {
    const m = makeBridge();
    m.tick(0);
    m.recordFrame("robot_status", 1000);
    m.recordFrame("lidar_2d", 3000);
    m.tick(1000);
    const view = m.view();
    const rowsKbps = view.streams.reduce((sum, s) => sum + s.kbps, 0);
    expect(view.streams.find((s) => s.topic === "robot_status")).toBeUndefined();
    expect(view.totalKbps).toBeGreaterThan(rowsKbps);
  });
});

describe("local navigation layers in profiles (issue #5660)", () => {
  it("LAN: both on at the server's own rate", () => {
    expect(profileConfig("lan", "nav_local_path", "camera_rear")).toEqual({ enabled: true, maxHz: null });
    expect(profileConfig("lan", "costmap_local", "camera_rear")).toEqual({ enabled: true, maxHz: null });
  });

  it("Интернет: both on, the trajectory at 2 Hz", () => {
    expect(profileConfig("internet", "nav_local_path", "camera_rear")).toEqual({ enabled: true, maxHz: 2 });
    expect(profileConfig("internet", "costmap_local", "camera_rear")).toEqual({ enabled: true, maxHz: null });
  });

  it("Минимум: both off, the global path stays", () => {
    expect(profileConfig("minimum", "nav_local_path", "camera_rear").enabled).toBe(false);
    expect(profileConfig("minimum", "costmap_local", "camera_rear").enabled).toBe(false);
    expect(profileConfig("minimum", "nav_path", "camera_rear").enabled).toBe(true);
  });
});

describe("ожидание: оператор не смотрит (issue #5718)", () => {
  const BRIDGE_TOPICS = [...TOPICS, "nav_path", "nav_local_path", "costmap_local"];
  const SERVICE = ["robot_status", "voice_state"];
  const EYES_ONLY = BRIDGE_TOPICS.filter((topic) => !SERVICE.includes(topic));

  function makeBridge(storage: SubscriptionStorage | null = null): SubscriptionManager {
    return new SubscriptionManager({ topics: BRIDGE_TOPICS, mainVideoTopic: "camera_rear", serviceTopics: SERVICE, storage });
  }

  it("отписывает всё, что нужно только глазам; служебные потоки остаются", () => {
    const m = makeBridge();
    const tr = new FakeTransport();
    m.attach(tr);
    tr.calls = [];

    m.setStandby(true);

    expect(tr.calls.sort()).toEqual(EYES_ONLY.map((topic) => `unsub ${topic}`).sort());
    expect(m.isStandby()).toBe(true);
  });

  it("возврат подписывает заново с теми же частотами, что стояли на пульте", () => {
    const m = makeBridge();
    const tr = new FakeTransport();
    m.attach(tr);
    m.setMaxHz("camera_rear", 5);
    m.setEnabled("camera_oak_depth", false);
    m.setStandby(true);
    tr.calls = [];

    m.setStandby(false);

    expect(tr.calls).toContain("sub camera_rear 5");
    expect(tr.calls).toContain("sub camera_ceiling -");
    expect(tr.calls).toContain("sub lidar_2d -");
    expect(tr.calls).toContain("sub map_2d -");
    // Выключенный руками поток ожидание не включает.
    expect(tr.calls.some((call) => call.includes("camera_oak_depth"))).toBe(false);
    // Служебные не трогались ни при уходе, ни при возврате.
    expect(tr.calls.some((call) => call.includes("robot_status") || call.includes("voice_state"))).toBe(false);
  });

  it("настройки пульта и сохранённый профиль ожидание не меняет", () => {
    const storage = new MemStorage();
    const m = makeBridge(storage);
    m.applyProfile("internet");
    const saved = storage.data.get(SUBSCRIPTIONS_STORAGE_KEY);
    const before = m.view();

    m.setStandby(true);

    expect(storage.data.get(SUBSCRIPTIONS_STORAGE_KEY)).toBe(saved);
    expect(m.profile()).toBe("internet");
    expect(m.view().streams.map((s) => [s.topic, s.enabled, s.maxHz])).toEqual(
      before.streams.map((s) => [s.topic, s.enabled, s.maxHz])
    );
    // Заглушку «ПОТОК ВЫКЛЮЧЕН» ожидание не ставит: поток включён, просто на него никто не смотрит.
    expect(videoPlaceholderLines(m.view(), "camera_rear")).toBeNull();
  });

  it("вход заново во время ожидания подписывает только служебные потоки", () => {
    const m = makeBridge();
    const first = new FakeTransport();
    m.attach(first);
    m.setStandby(true);
    m.detach();
    const second = new FakeTransport();

    m.attach(second);

    expect(second.calls.sort()).toEqual(["sub robot_status -", "sub voice_state -"]);
  });

  it("смена профиля во время ожидания запоминается и применяется при возврате", () => {
    const m = makeBridge();
    const tr = new FakeTransport();
    m.attach(tr);
    m.setStandby(true);
    tr.calls = [];

    m.applyProfile("minimum");
    expect(tr.calls).toEqual([]);

    m.setStandby(false);
    expect(tr.calls).toContain("sub lidar_2d 2");
    expect(tr.calls.some((call) => call.startsWith("sub camera_"))).toBe(false);
  });

  it("повторный вызов с тем же значением ничего не шлёт и слушателей не будит", () => {
    const m = makeBridge();
    const tr = new FakeTransport();
    m.attach(tr);
    let notified = 0;
    m.onChange(() => (notified += 1));
    tr.calls = [];

    m.setStandby(false);
    expect(tr.calls).toEqual([]);
    expect(notified).toBe(0);

    m.setStandby(true);
    m.setStandby(true);
    expect(notified).toBe(1);
  });
});

// ────────────────────────── ширина кадра (#5788) ──────────────────────────

class WidthTransport implements SubscriptionTransport {
  calls: string[] = [];
  subscribe(topic: string, maxHz: number | null, maxWidth: number | null): void {
    this.calls.push(`sub ${topic} hz=${maxHz ?? "-"} w=${maxWidth ?? "-"}`);
  }
  unsubscribe(topic: string): void {
    this.calls.push(`unsub ${topic}`);
  }
}

describe("stream width (#5788)", () => {
  it("the first SUBSCRIBE carries the width chosen before the socket came up", () => {
    const m = make();
    m.setMaxWidth("camera_rear", 800);
    const t = new WidthTransport();
    m.attach(t);
    expect(t.calls).toContain("sub camera_rear hz=- w=800");
    expect(t.calls).toContain("sub camera_ceiling hz=- w=-");
    expect(t.calls).toContain("sub lidar_2d hz=- w=-");
  });

  it("a new width re-subscribes that topic only and keeps its rate", () => {
    const m = make();
    m.setMaxHz("camera_rear", 5);
    const t = new WidthTransport();
    m.attach(t);
    t.calls = [];
    m.setMaxWidth("camera_rear", 800);
    expect(t.calls).toEqual(["sub camera_rear hz=5 w=800"]);
    t.calls = [];
    m.setMaxWidth("camera_rear", 1280);
    expect(t.calls).toEqual(["sub camera_rear hz=5 w=1280"]);
    expect(m.maxWidth("camera_rear")).toBe(1280);
  });

  it("the same width again sends nothing", () => {
    const m = make();
    const t = new WidthTransport();
    m.attach(t);
    m.setMaxWidth("camera_rear", 800);
    t.calls = [];
    m.setMaxWidth("camera_rear", 800);
    m.setMaxWidth("camera_rear", 800.4);
    expect(t.calls).toEqual([]);
  });

  it("null lifts the width: the frame comes as is", () => {
    const m = make();
    const t = new WidthTransport();
    m.attach(t);
    m.setMaxWidth("camera_rear", 800);
    t.calls = [];
    m.setMaxWidth("camera_rear", null);
    expect(t.calls).toEqual(["sub camera_rear hz=- w=-"]);
    expect(m.maxWidth("camera_rear")).toBeNull();
  });

  it("garbage means the frame as is", () => {
    const m = make();
    m.setMaxWidth("camera_rear", 800);
    for (const bad of [0, -640, Number.NaN, Number.POSITIVE_INFINITY]) {
      m.setMaxWidth("camera_rear", 800);
      m.setMaxWidth("camera_rear", bad);
      expect(m.maxWidth("camera_rear")).toBeNull();
    }
  });

  it("streams without pictures have no width", () => {
    const m = make();
    const t = new WidthTransport();
    m.attach(t);
    t.calls = [];
    m.setMaxWidth("lidar_2d", 800);
    m.setMaxWidth("map_2d", 800);
    expect(t.calls).toEqual([]);
    expect(m.maxWidth("lidar_2d")).toBeNull();
  });

  it("is not an operator setting: the profile stays, nothing is saved, the panel is not redrawn", () => {
    const storage = new MemStorage();
    const m = make(storage);
    m.applyProfile("internet");
    const saved = storage.data.get(SUBSCRIPTIONS_STORAGE_KEY);
    let redraws = 0;
    m.onChange(() => {
      redraws += 1;
    });
    m.setMaxWidth("camera_rear", 800);
    expect(m.profile()).toBe("internet");
    expect(storage.data.get(SUBSCRIPTIONS_STORAGE_KEY)).toBe(saved);
    expect(redraws).toBe(0);
  });

  it("a rate change keeps the width", () => {
    const m = make();
    const t = new WidthTransport();
    m.attach(t);
    m.setMaxWidth("camera_rear", 800);
    t.calls = [];
    m.cycleRate("camera_rear");
    expect(t.calls).toEqual(["sub camera_rear hz=15 w=800"]);
  });

  it("standby drops the stream, the return brings it back with the same width", () => {
    const m = new SubscriptionManager({
      topics: TOPICS,
      mainVideoTopic: "camera_rear",
      serviceTopics: ["robot_status", "voice_state"],
      storage: null
    });
    const t = new WidthTransport();
    m.attach(t);
    m.setMaxWidth("camera_rear", 800);
    t.calls = [];
    m.setStandby(true);
    expect(t.calls).toContain("unsub camera_rear");
    t.calls = [];
    m.setStandby(false);
    expect(t.calls).toContain("sub camera_rear hz=- w=800");
  });

  it("a width chosen in standby goes out with the return", () => {
    const m = new SubscriptionManager({
      topics: TOPICS,
      mainVideoTopic: "camera_rear",
      serviceTopics: ["robot_status", "voice_state"],
      storage: null
    });
    const t = new WidthTransport();
    m.attach(t);
    m.setStandby(true);
    t.calls = [];
    m.setMaxWidth("camera_rear", 640);
    expect(t.calls).toEqual([]);
    m.setStandby(false);
    expect(t.calls).toContain("sub camera_rear hz=- w=640");
  });

  it("a new socket gets the width again", () => {
    const m = make();
    m.attach(new WidthTransport());
    m.setMaxWidth("camera_rear", 800);
    m.detach();
    const t = new WidthTransport();
    m.attach(t);
    expect(t.calls).toContain("sub camera_rear hz=- w=800");
  });

  it("a switched-off stream is not subscribed because of a width", () => {
    const m = make();
    const t = new WidthTransport();
    m.attach(t);
    m.setEnabled("camera_rear", false);
    t.calls = [];
    m.setMaxWidth("camera_rear", 800);
    expect(t.calls).toEqual([]);
    m.setEnabled("camera_rear", true);
    expect(t.calls).toEqual(["sub camera_rear hz=- w=800"]);
  });
});

describe("нет источника: «НЕТ ИСТОЧНИКА» (issue #5752)", () => {
  it("отказ консоли — заглушка вместо «НЕТ КАДРОВ», повторной подписки нет до нового соединения", () => {
    const m = make();
    const transport = new FakeTransport();
    m.attach(transport);
    m.markNoSource("camera_oak_depth");
    const cam = m.view().streams.find((s) => s.topic === "camera_oak_depth")!;
    expect(cam.noSource).toBe(true);
    for (let t = 1000; t <= 20_000; t += 1000) m.tick(t);
    const lines = videoPlaceholderLines(m.view(), "camera_oak_depth")!;
    expect(lines[0]).toBe("НЕТ ИСТОЧНИКА");
    expect(lines.join(" ")).not.toContain("camera_oak_depth");
    // Новая ширина кадра (поворот головы) не шлёт второй SUBSCRIBE на поток без источника.
    const before = transport.calls.length;
    m.setMaxWidth("camera_oak_depth", 320);
    expect(transport.calls.length).toBe(before);
    // Новое соединение: консоль могла получить источник — подписываемся заново, заглушки нет.
    const next = new FakeTransport();
    m.attach(next);
    expect(next.calls.some((call) => call.startsWith("sub camera_oak_depth"))).toBe(true);
    expect(videoPlaceholderLines(m.view(), "camera_oak_depth")).toBeNull();
  });

  it("выключенный поток важнее: «ПОТОК ВЫКЛЮЧЕН»; незнакомый поток — без следствий", () => {
    const m = make();
    m.attach(new FakeTransport());
    m.markNoSource("camera_ceiling");
    m.setEnabled("camera_ceiling", false);
    expect(videoPlaceholderLines(m.view(), "camera_ceiling")![0]).toBe("ПОТОК ВЫКЛЮЧЕН");
    m.markNoSource("нет такого");
    expect(m.view().streams.every((s) => s.topic !== "нет такого")).toBe(true);
  });
});

describe("слой: глубина только поверх экрана-стены, своей панели нет (#5785)", () => {
  function makeLayered(storage: SubscriptionStorage | null = null): SubscriptionManager {
    return new SubscriptionManager({
      topics: TOPICS,
      mainVideoTopic: "camera_rear",
      layerTopics: ["camera_oak_depth"],
      storage
    });
  }

  it("в любом профиле слой выключен — с робота не тянется, пока галочка снята", () => {
    const m = makeLayered();
    for (const profile of ["lan", "internet", "minimum"] as const) {
      m.applyProfile(profile);
      expect(m.config("camera_oak_depth")?.enabled).toBe(false);
    }
    m.applyProfile("lan");
    expect(m.config("camera_rear")?.enabled).toBe(true);
    const t = new FakeTransport();
    m.attach(t);
    expect(t.calls.some((call) => call.includes("camera_oak_depth"))).toBe(false);
  });

  it("галочка «ГЛУБИНА» — подписка; снята — отписка; строка пульта знает, что поток нужен слою", () => {
    const m = makeLayered();
    const t = new FakeTransport();
    m.attach(t);
    t.calls = [];
    m.setRequired("camera_oak_depth", true);
    expect(t.calls).toEqual(["sub camera_oak_depth -"]);
    expect(m.view().streams.find((s) => s.topic === "camera_oak_depth")).toMatchObject({ enabled: false, required: true });
    m.setRequired("camera_oak_depth", false);
    expect(t.calls).toEqual(["sub camera_oak_depth -", "unsub camera_oak_depth"]);
    expect(m.view().streams.find((s) => s.topic === "camera_oak_depth")?.required).toBe(false);
  });

  it("сохранённый «Свой» профиль слой не включает: до #5785 у глубины была панель и «включено»", () => {
    const storage = new MemStorage();
    const before = make(storage);
    before.setEnabled("camera_ceiling", false); // «Свой»: глубина в нём сохранилась включённой
    expect(before.config("camera_oak_depth")?.enabled).toBe(true);
    const after = makeLayered(storage);
    expect(after.profile()).toBe("custom");
    expect(after.config("camera_ceiling")?.enabled).toBe(false);
    expect(after.config("camera_oak_depth")?.enabled).toBe(false);
  });
});
