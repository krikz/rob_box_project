import { describe, expect, it, vi } from "vitest";
import { DEFAULT_STREAMS, MockRobot } from "../src/dev/mock_robot";
import { simCameraLayout } from "../src/dev/sim_camera";
import { encodeMap2d } from "../src/dev/sim_encoders";
import { stampJpeg } from "../src/state/frame_stamp";
import { createDesk } from "../src/desk";
import { parseFaceList } from "../src/state/faces";
import { bindHold, projectGrid, mayDrive } from "../src/desk/controls";

function pointer(type: string, id = 1, button = 0) {
  return Object.assign(new Event(type), { pointerId: id, button, isPrimary: true });
}

describe("пульт на странице", () => {
  it.each(["pointerup", "pointercancel", "lostpointercapture", "pointerleave", "blur", "pagehide"])(
    "завершает удержание ровно один раз при %s", event => {
      const key = document.createElement("button");
      const start = vi.fn(() => true);
      const stop = vi.fn();
      const destroy = bindHold(key, start, stop);
      key.dispatchEvent(pointer("pointerdown", 1, 2));
      key.dispatchEvent(pointer("pointerdown"));
      key.dispatchEvent(pointer("pointerdown", 2));
      key.dispatchEvent(pointer("pointerup", 2));
      expect(start).toHaveBeenCalledOnce();
      expect(stop).not.toHaveBeenCalled();
      if (event === "blur" || event === "pagehide") window.dispatchEvent(new Event(event));
      else key.dispatchEvent(pointer(event));
      expect(stop).toHaveBeenCalledOnce();
      key.dispatchEvent(pointer("pointerup"));
      destroy();
      expect(stop).toHaveBeenCalledOnce();
    }
  );
  it("не даёт команд без подтверждённого руля, при стопе, скрытой вкладке или обрыве", () => {
    const ready = { connected: true, floor: "my", stop: false, blocked: false };
    expect(mayDrive(ready)).toBe(true);
    for (const change of [{ connected: false }, { floor: "free" }, { floor: "other" }, { floor: "unknown" }, { stop: true }, { blocked: true }]) {
      expect(mayDrive({ ...ready, ...change })).toBe(false);
    }
  });
  it("переводит касание в мировую точку с учётом полей и оси Y, отклоняет касание вне карты", () => {
    const map = projectGrid({ width: 120, height: 60, resolution: 0.1, originX: -4, originY: -2 }, 600, 500);
    expect(map.xy(2, 1)).toEqual([300, 250]);
    expect(map.world(150, 175)).toEqual({ x: -1, y: 2.5 });
    expect(map.world(100, 50)).toBeNull();
    expect(map.world(0, 100)).toBeNull();
    expect(map.world(0, 400)).toEqual({ x: -4, y: -2 });
  });
});
describe("одностраничное представление", () => {
  function mount() {
    // The test only needs DOM semantics. Allow the shared navigation and
    // faces models to allocate their internal 2D text labels.
    const context = new Proxy({ measureText: () => ({ width: 10 }), drawImage: vi.fn(), fillText: vi.fn() }, {
      get: (target, key) => Reflect.get(target, key) ?? (() => {})
    });
    vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockImplementation(
      (() => context) as unknown as typeof HTMLCanvasElement.prototype.getContext
    );
    document.body.innerHTML = '<div id="hud"><span id="status"></span></div>';
    const state = { connected: true, floor: "my", stop: false, blocked: false, mic: false, wake: false };
    const drive = vi.fn(() => true);
    const release = vi.fn();
    const onNavCommand = vi.fn(() => true);
    const desk = createDesk({ canvas: document.createElement("canvas"), onNavCommand }, {
      state: () => state, drive, release, floor: vi.fn(), microphone: async () => {}, wake: vi.fn(), talk: () => true
    });
    return { desk, state, drive, release, onNavCommand, drawImage: context.drawImage, fillText: context.fillText };
  }

  it("samples both desk sensors at the same pose even when the robot is turning", async () => {
    let now = 1001;
    const poses: number[] = [];
    const robot = new MockRobot({
      now: () => now, alignDepth: true,
      cameraRenderer: async frame => { poses.push(frame.robot.yaw); return null; }
    });
    function capture(topic: string) {
      return DEFAULT_STREAMS[topic].produce!(robot, {
        topic, streamId: 1, quality: "med", request: {}, maxHz: null, maxWidth: null,
        nextDueMs: 0, busy: false, memo: {}
      });
    }
    robot.state.yaw = 0.1;
    await capture("camera_rear");
    now += 60;
    robot.state.yaw = 0.16;
    await capture("camera_oak_depth");
    now += 50;
    await capture("camera_oak_depth");
    robot.state.yaw = 0.21;
    await capture("camera_rear");
    expect(poses).toEqual([0.1, 0.1, 0.16, 0.16]);
    expect(robot.state.yaw).toBe(0.21);
  });

  it("aligns simulated depth with the main camera without a second clock or robot status", () => {
    const color = simCameraLayout("color", true);
    const depth = simCameraLayout("depth", true);
    expect(depth.size).toEqual(color.size);
    expect(depth.hfov).toBe(color.hfov);
    expect(depth.watermarkOnly).toBe(true);
    expect(color.watermarkOnly).toBe(false);
    expect(simCameraLayout("depth").watermarkOnly).toBe(false);
  });

  it("keeps a late depth pair for one 5 Hz frame and drops stale or mismatched depth", async () => {
    const { desk } = mount();
    let now = 100;
    vi.spyOn(performance, "now").mockImplementation(() => now);
    vi.stubGlobal("createImageBitmap", async () => ({ width: 640, height: 360, close: vi.fn() }));
    async function frame(topic: string, time: number) {
      desk.ingestPanelFrame(topic, stampJpeg(new Uint8Array([255, 216, 255, 217]), time));
      await Promise.resolve();
      desk.draw();
    }
    const note = () => document.getElementById("d-depth-note")!.textContent;
    try {
      desk.depthOverlay.setEnabled(true);
      await frame("camera_rear", 10);
      await frame("camera_oak_depth", 9);
      expect(note()).toBe("Жду парный кадр");
      await frame("camera_oak_depth", 10);
      expect(note()).toBe("");
      await frame("camera_rear", 10.2);
      expect(note()).toBe("");
      await frame("camera_rear", 10.4);
      expect(note()).toBe("Жду парный кадр");
      await frame("camera_oak_depth", 10.4);
      expect(note()).toBe("");
      now += 1600;
      desk.draw();
      expect(note()).toBe("Жду парный кадр");
    } finally { desk.dispose(); vi.unstubAllGlobals(); vi.restoreAllMocks(); }
  });

  it("mixes depth with its matching camera frame during a turn, then returns to live video", async () => {
    const { desk, drawImage } = mount();
    const images = Array.from({ length: 4 }, () => ({ width: 640, height: 360, close: vi.fn() }));
    let index = 0;
    vi.stubGlobal("createImageBitmap", async () => images[index++]);
    async function frame(topic: string, time: number) {
      desk.ingestPanelFrame(topic, stampJpeg(new Uint8Array([255, 216, 255, 217]), time));
      await Promise.resolve();
      drawImage.mockClear();
      desk.draw();
    }
    try {
      desk.depthOverlay.setEnabled(true);
      await frame("camera_rear", 10);
      await frame("camera_oak_depth", 10);
      await frame("camera_rear", 10.1);
      expect(drawImage.mock.calls[0][0]).toBe(images[0]);
      expect(drawImage.mock.calls[1][0]).toBe(images[1]);
      expect(images[0].close).not.toHaveBeenCalled();
      await frame("camera_oak_depth", 10.1);
      expect(drawImage.mock.calls[0][0]).toBe(images[2]);
      expect(drawImage.mock.calls[1][0]).toBe(images[3]);
      expect(images[0].close).toHaveBeenCalledOnce();
      desk.depthOverlay.setEnabled(false);
      drawImage.mockClear();
      desk.draw();
      expect(drawImage).toHaveBeenCalledExactlyOnceWith(images[2], 0, 0);
    } finally { desk.dispose(); vi.unstubAllGlobals(); vi.restoreAllMocks(); }
    for (const image of images) expect(image.close).toHaveBeenCalledOnce();
  });

  it("keeps the desk header free of music controls and leaves operator audio available", () => {
    const { desk } = mount();
    try {
      expect(document.querySelector("#hud .d-audio, #hud .bridge-sound")).toBeNull();
      expect(document.querySelector("#hud #d-theme")).toBeTruthy();
      for (const id of ["d-mic", "d-radio", "d-robot", "d-wake"]) {
        expect(document.getElementById(id)).toBeInstanceOf(HTMLButtonElement);
      }
    } finally { desk.dispose(); vi.restoreAllMocks(); }
  });

  it("uses the bridge figure and its current activity on the TARS panel", () => {
    const { desk } = mount();
    try {
      const bars = document.querySelectorAll("#d-figure rect");
      expect(bars).toHaveLength(4);
      for (const [phase, label] of [["listening", "СЛУШАЕТ"], ["thinking", "ДУМАЕТ"], ["speaking", "ГОВОРИТ"]] as const) {
        desk.tars1Panel.setActivity(phase);
        expect(document.getElementById("d-activity")!.textContent).toBe(label);
        expect(document.getElementById("d-figure")!.dataset.activity).toBe(phase);
      }
      desk.resetRoom();
      expect(document.getElementById("d-activity")!.textContent).toBe("ЖДЁТ");
    } finally { desk.dispose(); vi.restoreAllMocks(); }
  });

  it("switches the desk theme without resetting the current panel or teleoperation", () => {
    const { desk, drive, release } = mount();
    try {
      desk.wing.open("mind");
      document.getElementById("d-theme")!.click();
      expect(document.body.dataset.deskTheme).toBe("light");
      expect(document.getElementById("d-mind")!.hidden).toBe(false);
      expect(drive).not.toHaveBeenCalled();
      expect(release).not.toHaveBeenCalled();
      desk.resetRoom();
      expect(document.body.dataset.deskTheme).toBe("light");
      document.getElementById("d-theme")!.click();
      expect(document.body.dataset.deskTheme).toBe("dark");
    } finally { desk.dispose(); vi.restoreAllMocks(); }
  });

  it("keeps depth only as an adjustable overlay and retains the depth subscription", () => {
    const { desk } = mount();
    try {
      const tabs = Array.from(document.querySelectorAll(".d-cameras button[id^=d-cam-]"));
      expect(tabs.map(tab => tab.textContent)).toEqual(["Камера", "Потолок", "План"]);
      expect(desk.videoTopics()).toContain("camera_oak_depth");
      const change = vi.fn();
      desk.depthOverlay.onChange(change);
      document.getElementById("d-overlay")!.click();
      const slider = document.getElementById("d-opacity") as HTMLInputElement;
      expect(slider.hidden).toBe(false);
      slider.value = "100";
      slider.dispatchEvent(new Event("input"));
      expect(change).toHaveBeenLastCalledWith(true, 1);
      expect(document.getElementById("d-depth-value")!.textContent).toBe("100%");
      (tabs[1] as HTMLElement).click();
      expect(slider.hidden).toBe(true);
      (tabs[0] as HTMLElement).click();
      expect(slider.hidden).toBe(false);
      document.getElementById("d-overlay")!.click();
      expect(change).toHaveBeenLastCalledWith(false, 1);
    } finally { desk.dispose(); vi.restoreAllMocks(); }
  });

  it("uses the bridge inputs, shows one tab, and requires a separate navigation action", () => {
    const { desk, state, drive, release, onNavCommand } = mount();
    try {
      const key = document.getElementById("d-dir-0") as HTMLButtonElement;
      desk.setArmState("disarmed");
      key.dispatchEvent(pointer("pointerdown"));
      expect(drive).toHaveBeenCalledWith(1, 0);
      key.dispatchEvent(pointer("pointercancel"));
      expect(release).toHaveBeenCalledOnce();
      state.stop = true;
      desk.setArmState("disarmed", "СТОП");
      expect(key.disabled).toBe(true);
      desk.wing.open("mind");
      expect(document.querySelectorAll(".d-content section:not([hidden])")).toHaveLength(1);
      expect(document.getElementById("d-mind")!.hidden).toBe(false);
      desk.wallPlan.setOpen(true);
      document.getElementById("d-map")!.click();
      document.getElementById("d-go")!.click();
      expect(onNavCommand).not.toHaveBeenCalled();
      desk.nav.cancel();
      expect(onNavCommand).toHaveBeenCalledWith(expect.objectContaining({ cmd: "nav_cancel" }));
    } finally { desk.dispose(); vi.restoreAllMocks(); }
  });

  it("names remembered furniture on the plan until the operator hides it", async () => {
    const { desk, fillText } = mount();
    vi.stubGlobal("createImageBitmap", async () => ({ close: vi.fn() }));
    const canvas = document.getElementById("d-map")!;
    Object.defineProperties(canvas, { clientWidth: { value: 900 }, clientHeight: { value: 400 } });
    const robot = new MockRobot();
    function names() {
      fillText.mockClear();
      desk.draw();
      return fillText.mock.calls.map(([text]) => text);
    }
    try {
      desk.wallPlan.setOpen(true);
      desk.ingestMapFrame(encodeMap2d({ grid: robot.grid, robot: robot.state, tsMs: 1, png: new Uint8Array([1]) }));
      await Promise.resolve();
      expect(names()).not.toContain("обеденный стол");
      desk.nav.handleEvent(robot.mapItemsEvent(1));
      expect(names()).toEqual(expect.arrayContaining(["обеденный стол", "стул Гоша", "скамейка Рыжик"]));
      document.getElementById("d-items")!.click();
      expect(names()).not.toContain("обеденный стол");
    } finally { desk.dispose(); vi.unstubAllGlobals(); vi.restoreAllMocks(); }
  });

  it("room reset removes private data, pending merges, and the previous task", () => {
    const { desk } = mount();
    try {
      desk.tars1Panel.append("<script>operator</script>");
      expect(document.querySelector("#d-log script")).toBeNull();
      desk.taskDraft.show({ task: "Старая цель", outcome: "asked", chars: 11, reason: "", said: "", amend: false });
      const people = [1, 2].map(n => ({
        id: "abcdef0" + n, name: "Оператор " + n, encounters: 1, has_snapshot: true, last_encounter_ts: 1000
      }));
      desk.faces.present(parseFaceList({ type: "face_list", ok: true, filter: "today", people, total: 2, shown: 2 })!);
      desk.faces.select("faces:cell:0");
      desk.faces.select("faces:cell:1");
      desk.faces.select("faces:merge");
      expect(desk.faces.view().confirming).toBe(true);
      expect(desk.faces.pagePhotos()).toHaveLength(2);
      desk.resetRoom();
      expect(desk.faces.pagePhotos()).toEqual([]);
      expect(desk.faces.view().confirming).toBe(false);
      expect(document.getElementById("d-log")!.textContent).toBe("");
      expect(document.getElementById("d-task")!.textContent).not.toContain("Старая цель");
    } finally { desk.dispose(); vi.restoreAllMocks(); }
  });
});
