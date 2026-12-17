import { describe, expect, it, vi } from "vitest";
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
    const context = new Proxy({ measureText: () => ({ width: 10 }) }, {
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
    return { desk, state, drive, release, onNavCommand };
  }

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
