import type { FloorLabel } from "./supervisor_state";
import type { JsonCmd } from "../wire/messages";

export type StopAction = "reset" | "acquire";

/** Сервер остаётся владельцем блокировки. Ни отправка команды, ни смена руля её не снимают. */
export class EmergencyLock {
  private id: string | null = null;
  private owner: string | null = null;

  get active(): boolean {
    return this.id !== null;
  }

  receive(event: unknown): boolean {
    if (!event || typeof event !== "object") return false;
    const { type, active, stop_id, owner } = event as Record<string, unknown>;
    if (type !== "emergency_lock") return false;
    if (active === false && stop_id === "" && owner === "") {
      this.id = this.owner = null;
    } else if (active === true && typeof stop_id === "string" && stop_id && typeof owner === "string" && owner) {
      this.id = stop_id;
      this.owner = owner;
    } else return false;
    return true;
  }

  action(client: string | null, claim: FloorLabel): StopAction | null {
    if (!this.active || !client) return null;
    if (client === this.owner || claim === "my") return "reset";
    return claim === "free" ? "acquire" : null;
  }

  command(client: string | null, claim: FloorLabel): JsonCmd | null {
    switch (this.action(client, claim)) {
      case "reset":
        return { cmd: "reset_emergency", stop_id: this.id!, ts_ms: Date.now() };
      case "acquire":
        return { cmd: "avatar_acquire_floor", kind: "teleop", ts_ms: Date.now() };
      default:
        return null;
    }
  }
}
