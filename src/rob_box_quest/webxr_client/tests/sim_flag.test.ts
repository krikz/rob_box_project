import { describe, it, expect } from "vitest";
import { isSimRequested, isSimServiceMissingRequested, simLatencyMs } from "../src/dev/sim_flag";

describe("sim flag (#3149)", () => {
  it("is off without ?sim — production path unaffected", () => {
    expect(isSimRequested("")).toBe(false);
    expect(isSimRequested("?pin=123456")).toBe(false);
    expect(isSimRequested("?sim=0")).toBe(false);
    expect(isSimRequested("?sim=no")).toBe(false);
  });

  it("is on for ?sim, ?sim=1, ?sim=true", () => {
    expect(isSimRequested("?sim")).toBe(true);
    expect(isSimRequested("?sim=1")).toBe(true);
    expect(isSimRequested("?x=2&sim=TRUE")).toBe(true);
  });

  it("latency is clamped and defaults to 0", () => {
    expect(simLatencyMs("?sim=1")).toBe(0);
    expect(simLatencyMs("?sim_latency=40")).toBe(40);
    expect(simLatencyMs("?sim_latency=-5")).toBe(0);
    expect(simLatencyMs("?sim_latency=99999")).toBe(2000);
    expect(simLatencyMs("?sim_latency=abc")).toBe(0);
  });

  it("?sim_service=missing — the mock console does not see the robot's service (#5817); anything else leaves it visible", () => {
    expect(isSimServiceMissingRequested("?sim=1&sim_service=missing")).toBe(true);
    expect(isSimServiceMissingRequested("?sim=1&sim_service=MISSING")).toBe(true);
    expect(isSimServiceMissingRequested("?sim=1")).toBe(false);
    expect(isSimServiceMissingRequested("?sim=1&sim_service=ok")).toBe(false);
    expect(isSimServiceMissingRequested("?sim=1&sim_service=1")).toBe(false);
    expect(isSimServiceMissingRequested("?sim=1&sim_service")).toBe(false);
  });
});
