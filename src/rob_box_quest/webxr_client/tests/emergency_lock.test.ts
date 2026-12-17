import { describe, expect, it } from "vitest";
import { EmergencyLock } from "../src/state/emergency_lock";

describe("operator emergency lock", () => {
  const active = { type: "emergency_lock", active: true, stop_id: "s1", owner: "quest:a" };
  it("only the author or actual driver gets the reset button", () => {
    const lock = new EmergencyLock();
    expect(lock.receive(active)).toBe(true);
    expect(lock.action("quest:a", "other")).toBe("reset");
    expect(lock.action("quest:b", "my")).toBe("reset");
    expect(lock.action("quest:c", "other")).toBeNull();
    expect(lock.action("quest:c", "unknown")).toBeNull();
    expect(lock.action("quest:c", "free")).toBe("acquire");
    expect(lock.action(null, "my")).toBeNull();
  });
  it("sends a versioned press without clearing early, refuses stale and malformed events", () => {
    const lock = new EmergencyLock();
    lock.receive(active);
    expect(lock.command("quest:c", "other")).toBeNull();
    expect(lock.command("quest:a", "other")).toMatchObject({
      cmd: "reset_emergency", stop_id: "s1"
    });
    expect(lock.active).toBe(true);
    expect(lock.receive({ type: "other" })).toBe(false);
    expect(lock.receive({ type: "emergency_lock" })).toBe(false);
    expect(lock.active).toBe(true);
    lock.receive({ ...active, stop_id: "s2", reason: "stale" });
    expect(lock.command("quest:a", "other")).toMatchObject({ stop_id: "s2" });
    lock.receive({ ...active, active: false, stop_id: "", owner: "" });
    expect(lock.active).toBe(false);
    expect(lock.command("quest:a", "my")).toBeNull();
  });
});
