/** Поворот всей машины по позам map_2d. Вращение головы и нажатие стика не дают сигнала. */
export class TurnCue {
  private last: { yaw: number; ms: number } | null = null;
  private running = 0;
  private until = 0;

  reset() {
    this.last = null;
    this.running = this.until = 0;
  }
  sample(yaw: number, ms: number) {
    if (!Number.isFinite(yaw)) return this.reset();
    const prev = this.last;
    this.last = { yaw, ms };
    if (!prev) return;
    const dt = ms - prev.ms;
    const d = yaw - prev.yaw;
    const rate = Math.abs(Math.atan2(Math.sin(d), Math.cos(d))) * 1000 / dt;
    if (dt <= 0 || dt > 1200 || rate < 0.42 || rate > 3.5) {
      this.running = 0;
      return;
    }
    this.running += dt;
    if (this.running >= 350 && this.running > dt) this.until = ms + 1350;
  }
  active(ms: number) { return ms < this.until; }
}

type Track = "background" | "turn";

/** Свой медленный органный аккорд и ритмическая партия. Оба канала можно заменить локальными файлами. */
export function createBridgeMusic() {
  const cue = new TurnCue();
  let context: AudioContext | null = null;
  let master: GainNode;
  let timer: ReturnType<typeof setInterval> | undefined;
  let enabled = false;
  let blocked = true;
  let speaking = false;
  let turning = false;
  const inputs = new Map<Track, AudioBuffer>();
  const playing = new Map<Track, AudioBufferSourceNode>();
  let next = 0;
  let beat = 0;

  function ramp(node: GainNode, level: number, time: number) {
    const now = context!.currentTime;
    node.gain.cancelScheduledValues(now);
    node.gain.setTargetAtTime(level, now, time);
  }
  function volume() {
    if (context) ramp(master, !enabled || blocked ? 0 : speaking ? 0.024 : 0.18, 0.045);
  }
  function note(bus: GainNode, hz: number, start: number, duration: number, level: number) {
    const ctx = context!;
    const wave = ctx.createOscillator();
    const env = ctx.createGain();
    wave.frequency.value = hz;
    wave.type = "triangle";
    env.gain.setValueAtTime(0, start);
    env.gain.linearRampToValueAtTime(level, start + duration * 0.16);
    env.gain.exponentialRampToValueAtTime(0.0001, start + duration);
    wave.connect(env).connect(bus);
    wave.start(start);
    wave.stop(start + duration);
  }
  function mix() {
    if (!context || !enabled) return;
    const active = !blocked && cue.active(performance.now());
    if (active !== turning) {
      turning = active;
      ramp(channels.background, active ? 0.24 : 0.7, 0.38);
      ramp(channels.turn, active ? 0.86 : 0, active ? 0.22 : 0.5);
      if (active) playFile("turn");
    }
    const now = context.currentTime;
    if (next < now) next = now + 0.025;
    if (next > now + 0.14) return;
    const base = [73.416, 87.307, 65.406, 82.407][Math.floor(beat / 16) % 4];
    if (!inputs.has("background") && beat % 16 === 0) {
      for (const ratio of [1, 2, 3, 4.5]) note(channels.background, base * ratio, next, 7.5, 0.12);
    }
    if (active && !inputs.has("turn")) {
      const ratio = [2, 3, 6, 4.5, 3, 8, 6, 3][beat % 8];
      note(channels.turn, base * ratio, next, 0.6, 0.15);
      if (beat % 4 === 0) note(channels.turn, base * 0.5, next, 1.15, 0.23);
    }
    beat++;
    next += 0.28;
  }
  const channels = {} as Record<Track, GainNode>;
  function init() {
    if (context) return context;
    const ctx = new AudioContext();
    master = ctx.createGain();
    master.gain.value = 0;
    master.connect(ctx.destination);
    for (const k of ["background", "turn"] as const) {
      channels[k] = ctx.createGain();
      channels[k].gain.value = k === "background" ? 0.7 : 0;
      channels[k].connect(master);
    }
    context = ctx;
    return ctx;
  }
  function playFile(track: Track) {
    const buffer = inputs.get(track);
    if (!buffer || !context) return;
    playing.get(track)?.stop();
    const source = context.createBufferSource();
    source.buffer = buffer;
    source.loop = true;
    source.connect(channels[track]);
    source.start();
    playing.set(track, source);
  }
  return {
    cue,
    status: () => !enabled ? "МУЗЫКА" : turning ? "МАНЁВР" : "ФОН",
    async toggle() {
      const ctx = init();
      enabled = !enabled;
      volume();
      if (enabled) {
        try {
          await ctx.resume();
          if (enabled && timer === undefined) {
            mix();
            timer = setInterval(mix, 80);
          }
        } catch (e) {
          enabled = false;
          throw e;
        }
      } else {
        clearInterval(timer);
        timer = undefined;
        turning = false;
        ramp(channels.turn, 0, 0.08);
        ramp(channels.background, 0.7, 0.08);
        beat = next = 0;
        await ctx.suspend();
      }
    },
    async load(track: Track, file: File) {
      const ctx = init();
      const buffer = await ctx.decodeAudioData(await file.arrayBuffer());
      if (context !== ctx) return;
      inputs.set(track, buffer);
      playFile(track);
    },
    guard(mute: boolean, duck: boolean) {
      if (blocked === mute && speaking === duck) return;
      if (mute) cue.reset();
      blocked = mute;
      speaking = duck;
      volume();
    },
    dispose() {
      clearInterval(timer);
      for (const source of playing.values()) source.stop();
      inputs.clear();
      playing.clear();
      if (context) void context.close();
      context = null;
    }
  };
}
