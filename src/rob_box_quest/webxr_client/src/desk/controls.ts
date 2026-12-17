export interface DriveState {
  connected: boolean;
  floor: string;
  stop: boolean;
  blocked: boolean;
}

export function mayDrive(state: DriveState): boolean {
  return state.connected && state.floor === "my" && !state.stop && !state.blocked;
}

// Pointer capture keeps a touch stream alive outside its button. Treat that
// boundary as a release too, even if the pointer later comes back inside.
export function bindHold(el: HTMLElement, begin: () => boolean, end: () => void): () => void {
  const events = new AbortController();
  const options = { signal: events.signal };
  let id: number | null = null;
  function release() {
    if (id === null) return;
    const captured = id;
    id = null;
    el.classList.remove("held");
    end();
    if (el.hasPointerCapture?.(captured)) el.releasePointerCapture(captured);
  }
  el.addEventListener("pointerdown", e => {
    if (!e.isPrimary || e.button !== 0 || id !== null) return;
    e.preventDefault();
    if (!begin()) return;
    id = e.pointerId;
    el.classList.add("held");
    try { el.setPointerCapture?.(id); } catch { release(); }
  }, options);
  el.addEventListener("pointermove", e => {
    if (e.pointerId !== id) return;
    const rect = el.getBoundingClientRect();
    if (e.clientX < rect.left || e.clientX > rect.right || e.clientY < rect.top || e.clientY > rect.bottom) release();
  }, options);
  for (const type of ["pointerup", "pointercancel", "pointerleave", "lostpointercapture"] as const) {
    el.addEventListener(type, e => { if (id === e.pointerId) release(); }, options);
  }
  window.addEventListener("blur", release, options);
  window.addEventListener("pagehide", release, options);
  document.addEventListener("visibilitychange", release, options);
  el.addEventListener("contextmenu", e => e.preventDefault(), options);
  return () => { release(); events.abort(); };
}

interface Grid { width: number; height: number; resolution: number; originX: number; originY: number }

export function projectGrid(grid: Grid, w: number, h: number, zoom = 1) {
  const { width, height, resolution, originX, originY } = grid;
  const scale = Math.min(w / width, h / height) * zoom;
  const left = (w - width * scale) / 2;
  const bottom = (h + height * scale) / 2;
  const pixels = scale / resolution;
  return {
    left, top: h - bottom, scale, pixels,
    xy(x: number, y: number): [number, number] {
      return [left + (x - originX) * pixels, bottom - (y - originY) * pixels];
    },
    world(u: number, v: number) {
      const col = (u - left) / scale;
      const row = (bottom - v) / scale;
      if (!(col >= 0 && col < width && row >= 0 && row < height)) return null;
      return { x: originX + col * resolution, y: originY + row * resolution };
    }
  };
}

export interface DeskInput {
  state(): DriveState & { mic: boolean; wake: boolean };
  floor(): void;
  drive(linear: number, angular: number): boolean;
  release(): void;
  microphone(): Promise<void>;
  wake(): void;
  talk(channel: "radio" | "robot" | null): boolean;
}
