// Панели мостика перерисовываются по изменению, а не по каждому вызову
// (issue #5539). Каждая перерисовка canvas — заливка текстуры на GPU:
// таблица статуса — 1,5 МБ, панели «ПОТОКИ» и «РЕЖИМЫ» — по 1,3 МБ.
//
// Замер симулятора 12.12.2026: таблица статуса заливалась 8 раз в секунду
// на простаивающем мостике (каждый setFps / setRtt / setStatus и тогдашний
// счётчик трафика рисовали её заново, даже без изменений на экране).

import { describe, it, expect, beforeAll, beforeEach, afterEach, vi } from "vitest";
import * as THREE from "three";
import { createStatusHud, STATUS_HUD_MIN_REDRAW_MS, type RobotStatus } from "../src/scene/status_hud";
import { createStreamsPanel } from "../src/scene/streams_panel";
import { createSupervisorPanel, type SupervisorState } from "../src/scene/supervisor_panel";
import type { SubscriptionsView } from "../src/state/subscription_manager";
import { parseSupervisorState } from "../src/state/supervisor_state";

beforeAll(() => {
  const stubContext = {
    fillStyle: "",
    strokeStyle: "",
    lineWidth: 1,
    font: "",
    textAlign: "",
    textBaseline: "",
    fillRect: () => {},
    fillText: () => {},
    clearRect: () => {},
    strokeRect: () => {},
    measureText: (text: string) => ({ width: text.length * 7 })
  } as unknown as CanvasRenderingContext2D;
  HTMLCanvasElement.prototype.getContext = function () {
    return stubContext;
  } as unknown as typeof HTMLCanvasElement.prototype.getContext;
});

const status = (over: Partial<RobotStatus> = {}): RobotStatus => ({
  battery_pct: 80,
  battery_v: null,
  wifi_rssi: -50,
  mode: "idle",
  vel_linear: 0,
  vel_angular: 0,
  ts_ms: 1_700_000_000_000,
  robot_age_ms: 40,
  supervisor_service: "ok",
  ...over
});

describe("status HUD: перерисовка по изменению и по темпу (#5539)", () => {
  beforeEach(() => {
    vi.useFakeTimers({ toFake: ["setTimeout", "clearTimeout", "performance"] });
  });

  afterEach(() => {
    vi.useRealTimers();
  });

  it("то же значение — без перерисовки", () => {
    const hud = createStatusHud();
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    hud.setFps(72);
    const after = hud.redrawCount();

    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    hud.setFps(72);
    hud.setRtt(null);

    expect(hud.redrawCount()).toBe(after);
    hud.dispose();
  });

  it("робот на связи: возраст его одометрии и отметка времени гуляют от кадра к кадру — таблица не перерисовывается", () => {
    // robot_status приходит раз в секунду, и robot_age_ms в нём каждый раз другой (#5768). Пока робот на связи,
    // ячейка «РОБОТ» говорит одно и то же: заливки текстуры 1,5 МБ раз в секунду ради неё быть не должно.
    const hud = createStatusHud();
    hud.setStatus(status());
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    const start = hud.redrawCount();

    for (let second = 1; second <= 30; second += 1) {
      hud.setStatus(status({ robot_age_ms: 20 + ((second * 37) % 900), ts_ms: 1_700_000_000_000 + second * 1000 }));
      vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    }
    expect(hud.redrawCount()).toBe(start);

    // Замолчал — счёт секунд идёт: по перерисовке на каждый robot_status, не чаще.
    for (let second = 1; second <= 5; second += 1) {
      hud.setStatus(status({ robot_age_ms: second * 1000 + 50 }));
      vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    }
    expect(hud.redrawCount()).toBe(start + 5);
    hud.dispose();
  });

  it("плавные показатели: не чаще раза в секунду, последнее значение дорисовывается", () => {
    const hud = createStatusHud();
    hud.setStatus(status()); // первый кадр статуса задаёт режим — он рисуется сразу
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    const start = hud.redrawCount();

    // Секунда мостика: кадры дважды, задержка дважды, robot_status — всё разное.
    hud.setFps(71);
    vi.advanceTimersByTime(200);
    hud.setRtt(12);
    vi.advanceTimersByTime(200);
    hud.setRtt(14);
    vi.advanceTimersByTime(200);
    hud.setStatus(status({ battery_pct: 79 }));
    vi.advanceTimersByTime(200);
    hud.setFps(69);

    // Первое изменение рисуется сразу, остальные ждут конца секунды.
    expect(hud.redrawCount()).toBe(start + 1);

    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    expect(hud.redrawCount()).toBe(start + 2);
    hud.dispose();
  });

  it("за 10 секунд частых обновлений — не больше 11 перерисовок (было 80)", () => {
    const hud = createStatusHud();
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    const start = hud.redrawCount();

    for (let i = 0; i < 80; i += 1) {
      hud.setFps(60 + (i % 7));
      hud.setRtt(10 + (i % 5));
      vi.advanceTimersByTime(125);
    }

    expect(hud.redrawCount() - start).toBeLessThanOrEqual(11);
    expect(hud.redrawCount() - start).toBeGreaterThanOrEqual(9);
    hud.dispose();
  });

  it("срочное рисуется сразу: тревога, руль, навигация, смена режима робота", () => {
    const hud = createStatusHud();
    hud.setStatus(status());
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    hud.setFps(72); // только что перерисовали — следующая плавная ждала бы секунду
    let count = hud.redrawCount();

    hud.setNav({ label: "NAV", value: "active 2.4 m", level: "ok" });
    expect(hud.redrawCount()).toBe(count + 1);
    count = hud.redrawCount();

    // Тревога встаёт плашкой на место второго ряда — поэтому после навигации, а не до неё.
    hud.setAlert({ text: "BATTERY LOW", level: "error" });
    expect(hud.redrawCount()).toBe(count + 1);
    count = hud.redrawCount();

    hud.setSupervisor(null, null, { degraded: true });
    expect(hud.redrawCount()).toBe(count + 1);
    count = hud.redrawCount();

    hud.setStatus(status({ mode: "emergency" }));
    expect(hud.redrawCount()).toBe(count + 1);
    hud.dispose();
  });

  it("навигация: остаток пути — по темпу, смена уровня — сразу", () => {
    const hud = createStatusHud();
    hud.setNav({ label: "NAV", value: "active 3.0 m", level: "ok" });
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    hud.setRtt(15); // шестую ячейку занимает цель, кадры не видны — «только что перерисовали» делает задержка
    const count = hud.redrawCount();

    hud.setNav({ label: "NAV", value: "active 2.6 m", level: "ok" });
    hud.setNav({ label: "NAV", value: "active 2.2 m", level: "ok" });
    expect(hud.redrawCount()).toBe(count);

    hud.setNav({ label: "NAV", value: "aborted", level: "bad" });
    expect(hud.redrawCount()).toBe(count + 1);
    hud.dispose();
  });

  /** Снимок арбитра: руль у сеанса `holder` (или свободен). */
  const arbiter = (holder: string | null, sinceMs = 1) =>
    parseSupervisorState({
      mode: "avatar_present",
      teleop_floor: holder === null ? null : { client_id: holder, since_ms: sinceMs },
      voice_floor: null,
      since_ms: sinceMs
    })!;

  it("снимок арбитра без перемены руля плавные показатели не торопит (#5782)", () => {
    // Снимок приходит раз в секунду и почти всегда тот же. Раньше он рисовал таблицу сразу — вместе с цифрами,
    // ждавшими своей секунды: вместо одной заливки в секунду выходило две (замер на настоящей консоли: 58 за 30 с).
    const hud = createStatusHud();
    hud.setSupervisor(arbiter("quest:me"), "quest:me");
    hud.setStatus(status());
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    hud.setFps(72); // рисуется сразу: секунда с прошлой перерисовки прошла
    const start = hud.redrawCount();

    vi.advanceTimersByTime(300);
    hud.setFps(60); // ждёт своей секунды
    vi.advanceTimersByTime(200);
    hud.setSupervisor(arbiter("quest:me", 2), "quest:me"); // тот же руль, другая отметка времени
    expect(hud.redrawCount()).toBe(start);

    vi.advanceTimersByTime(500);
    expect(hud.redrawCount()).toBe(start + 1);
    hud.dispose();
  });

  it("руль сменился — таблица рисуется сразу, отложенные цифры вместе с ней (#5782)", () => {
    const hud = createStatusHud();
    hud.setSupervisor(arbiter("quest:me"), "quest:me");
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    hud.setFps(72);
    const start = hud.redrawCount();

    hud.setSupervisor(arbiter("quest:other"), "quest:me");
    expect(hud.redrawCount()).toBe(start + 1);
    hud.setSupervisor(arbiter(null), "quest:me");
    expect(hud.redrawCount()).toBe(start + 2);
    hud.setSupervisor(null, null);
    expect(hud.redrawCount()).toBe(start + 3);
    hud.setSupervisor(null, null, { degraded: true });
    expect(hud.redrawCount()).toBe(start + 4);
    hud.dispose();
  });

  it("«тревоги нет» поверх «тревоги нет» и та же «страница устарела» — не срочное (#5782)", () => {
    const hud = createStatusHud();
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    hud.setFps(72);
    vi.advanceTimersByTime(300);
    hud.setFps(60); // ждёт своей секунды
    const start = hud.redrawCount();

    hud.setAlert(null);
    hud.setPageStale(false);
    expect(hud.redrawCount()).toBe(start);

    hud.setPageStale(true);
    expect(hud.redrawCount()).toBe(start + 1);
    hud.setPageStale(true);
    expect(hud.redrawCount()).toBe(start + 1);
    hud.dispose();
  });

  it("робот замолчал — ячейка «РОБОТ» меняется сразу, не дожидаясь секунды (#5782)", () => {
    const hud = createStatusHud();
    hud.setStatus(status());
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    hud.setFps(72);
    const start = hud.redrawCount();

    hud.setStatus(status({ robot_age_ms: 1400 }));
    expect(hud.redrawCount()).toBe(start + 1);
    // Счёт секунд внутри того же уровня — по темпу.
    hud.setStatus(status({ robot_age_ms: 2400 }));
    expect(hud.redrawCount()).toBe(start + 1);
    hud.setStatus(status({ robot_age_ms: 3400 }));
    expect(hud.redrawCount()).toBe(start + 2);
    hud.setStatus(status({ robot_age_ms: 30 }));
    expect(hud.redrawCount()).toBe(start + 3);
    hud.dispose();
  });

  it("минута стоящего мостика: показатели дрожат в последней цифре — таблица не перерисовывается (#5782)", () => {
    // Как в шлеме 14.12: кадры 89 ↔ 90, задержка 5–7 мс пять раз в секунду, ход около нуля, снимок арбитра и
    // robot_status раз в секунду. До правки — около 120 заливок по 1,5 МБ за минуту.
    const hud = createStatusHud();
    hud.setSupervisor(arbiter(null), "quest:me");
    hud.setStatus(status());
    hud.setRtt(6);
    hud.setFps(90);
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    const start = hud.redrawCount();

    for (let tick = 0; tick < 300; tick += 1) {
      hud.setRtt(5 + (tick % 3));
      if (tick % 5 === 0) {
        const second = tick / 5;
        hud.setFps(89 + (second % 2));
        hud.setStatus(
          status({ vel_linear: ((second % 5) - 2) * 0.01, robot_age_ms: 10 + ((second * 7) % 40), ts_ms: 1_700_000_000_000 + second * 1000 })
        );
        hud.setSupervisor(arbiter(null, second + 2), "quest:me");
        hud.setAlert(null);
      }
      vi.advanceTimersByTime(200);
    }
    expect(hud.redrawCount()).toBe(start);
    hud.dispose();
  });

  it("настоящая перемена видна: кадры упали, связь выросла, робот поехал — по перерисовке в секунду (#5782)", () => {
    const hud = createStatusHud();
    hud.setStatus(status());
    hud.setRtt(6);
    hud.setFps(90);
    // Первая секунда — отложенная перерисовка с задержкой и кадрами, вторая — чтобы следующая перемена шла сразу.
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS * 2);
    const start = hud.redrawCount();

    hud.setFps(87);
    expect(hud.redrawCount()).toBe(start + 1);
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    hud.setRtt(9);
    expect(hud.redrawCount()).toBe(start + 2);
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    hud.setStatus(status({ vel_linear: 0.15 }));
    expect(hud.redrawCount()).toBe(start + 3);
    hud.dispose();
  });

  it("после dispose отложенная перерисовка не срабатывает", () => {
    const hud = createStatusHud();
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS);
    hud.setFps(70);
    hud.setFps(71); // ждёт таймера
    const count = hud.redrawCount();

    hud.dispose();
    vi.advanceTimersByTime(STATUS_HUD_MIN_REDRAW_MS * 2);

    expect(hud.redrawCount()).toBe(count);
  });
});

function streamsView(kbps: number): SubscriptionsView {
  return {
    profile: "lan",
    totalKbps: kbps,
    streams: [
      { topic: "camera_rear", video: true, enabled: true, maxHz: null, kbps, fps: 9.1 },
      { topic: "lidar_2d", video: false, enabled: true, maxHz: null, kbps: 200, fps: 10 }
    ]
  };
}

function panelTexture(panel: ReturnType<typeof createStreamsPanel>): THREE.Texture {
  let found: THREE.Texture | null = null;
  panel.object.traverse((object) => {
    const map = ((object as THREE.Mesh).material as THREE.MeshBasicMaterial | undefined)?.map;
    if (map && found === null) found = map;
  });
  if (!found) throw new Error("streams panel has no texture");
  return found;
}

describe("панель «ПОТОКИ»: скрытая не перерисовывается (#5539)", () => {
  it("видимая: те же цифры — без перерисовки, новые — перерисовка", () => {
    const panel = createStreamsPanel();
    panel.setVisible(true);
    panel.render(streamsView(900));
    const texture = panelTexture(panel);
    const version = texture.version;

    panel.render(streamsView(900));
    expect(texture.version).toBe(version);

    panel.render(streamsView(1200));
    expect(texture.version).toBe(version + 1);
    panel.dispose();
  });

  it("скрытая: счётчики идут, canvas не трогается; открыли — свежие цифры", () => {
    const panel = createStreamsPanel();
    panel.setVisible(true);
    panel.render(streamsView(900));
    const texture = panelTexture(panel);

    panel.setVisible(false);
    const hiddenVersion = texture.version;
    panel.render(streamsView(1000));
    panel.render(streamsView(1100));
    panel.render(streamsView(1200));
    expect(texture.version).toBe(hiddenVersion);

    panel.setVisible(true);
    expect(texture.version).toBe(hiddenVersion + 1);
    panel.dispose();
  });
});

function supervisorState(over: Partial<SupervisorState> = {}, updatedMs = 1_700_000_000_000): SupervisorState {
  return {
    mode: "avatar_present",
    teleop_floor: { held_by: null, last_event: null },
    voice_floor: { held_by: null, last_event: null },
    last_event: "STATE_UPDATE",
    last_event_ts_ms: updatedMs,
    ...over
  };
}

describe("панель «РЕЖИМЫ»: видна всегда, но рисуется только по изменению (#5550, #5539)", () => {
  beforeEach(() => {
    vi.useFakeTimers({ toFake: ["setTimeout", "clearTimeout", "performance", "Date"] });
  });

  afterEach(() => {
    vi.useRealTimers();
  });

  it("видна сразу: в шлеме её нечем открыть", () => {
    const panel = createSupervisorPanel();
    expect(panel.isVisible()).toBe(true);
    panel.dispose();
  });

  it("ежесекундное состояние супервизора без изменений — без перерисовки", () => {
    const panel = createSupervisorPanel();
    panel.setState(supervisorState());
    const start = panel.redrawCount();

    // Минута работы: супервизор шлёт то же состояние раз в секунду, меняется только метка времени.
    for (let second = 1; second <= 60; second += 1) {
      vi.advanceTimersByTime(1000);
      panel.setState(supervisorState({}, 1_700_000_000_000 + second * 1000));
    }
    expect(panel.redrawCount()).toBe(start);
    panel.dispose();
  });

  it("смена режима, владельца руля или тумблера диалога — по одной перерисовке", () => {
    const panel = createSupervisorPanel();
    panel.setState(supervisorState());
    let count = panel.redrawCount();

    panel.setState(supervisorState({ mode: "mixed" }));
    expect(panel.redrawCount()).toBe(count + 1);
    count = panel.redrawCount();

    panel.setState(
      supervisorState({ mode: "mixed", teleop_floor: { held_by: { client_id: "quest", since_ms: 5 }, last_event: null } })
    );
    expect(panel.redrawCount()).toBe(count + 1);
    count = panel.redrawCount();

    panel.setVoiceOff(true);
    expect(panel.redrawCount()).toBe(count + 1);
    count = panel.redrawCount();

    panel.setVoiceOff(true);
    expect(panel.redrawCount()).toBe(count);
    panel.dispose();
  });

  it("баннер отказа висит свои 2,5 с при повторах состояния и гаснет сам", () => {
    const panel = createSupervisorPanel();
    panel.setState(supervisorState());
    const start = panel.redrawCount();

    panel.showToast("руль занят", "bad");
    expect(panel.redrawCount()).toBe(start + 1);

    // Раньше первое же ежесекундное состояние стирало баннер — он жил меньше секунды.
    vi.advanceTimersByTime(1000);
    panel.setState(supervisorState({}, 1_700_000_001_000));
    vi.advanceTimersByTime(1000);
    panel.setState(supervisorState({}, 1_700_000_002_000));
    expect(panel.redrawCount()).toBe(start + 1);

    vi.advanceTimersByTime(600);
    expect(panel.redrawCount()).toBe(start + 2);
    panel.dispose();
  });

  it("настоящая смена состояния стирает баннер сразу", () => {
    const panel = createSupervisorPanel();
    panel.setState(supervisorState());
    panel.showToast("руль занят", "bad");
    const withToast = panel.redrawCount();

    panel.setState(supervisorState({ mode: "mixed" }));
    expect(panel.redrawCount()).toBe(withToast + 1);

    // Таймер баннера снят: через 2,5 с лишней перерисовки нет.
    vi.advanceTimersByTime(3000);
    expect(panel.redrawCount()).toBe(withToast + 1);
    panel.dispose();
  });
});
