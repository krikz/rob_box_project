// Отклик контроллера на события руля (#5550).
//
// Плитка TELEOP висит над экраном-стеной, выше удобной зоны взгляда, а оператор, который ведёт робота, смотрит на
// видео. Руль у него снимают без спроса несколько раз за сеанс: сторож арбитра ждёт heartbeat 0,5 с, а выход робота
// в сеть глохнет на сравнимое время (#5579). Узнавал он об этом по тому, что робот перестал слушаться. Теперь рука,
// которая щёлкает стиком, получает короткий толчок — глаза от видео отрывать не нужно:
//
//   armed   — руль подтверждён, twist пошёл: короткий толчок;
//   lost    — взвод снят не оператором (руль снят, связь прервалась, робот не ответил на заявку): долгий сильный;
//             им же отмечается разрыв связи с консолью, когда стик не взведён (#5672) — в шлеме о разрыве
//             говорит только строка на полосе статуса, а оператор смотрит на видео;
//   blocked — клик стика отклонён, взвода нет (руль у другого или неизвестен): средний слабый.
//
// Оператор сам снял взвод кликом — отклика нет: он это и так знает.
//
// Модуль ничего не знает о руле: что произошло, решает main.ts; здесь — рисунки толчков и вызов привода контроллера.
// Привода нет (эмулятор, старый браузер, контроллер не в руке) — вызов молча ничего не делает.

import type { ArmHudState } from "../state/supervisor_state";

export type HapticCue = "armed" | "lost" | "blocked";

/** Один толчок: сила 0..1 и длительность, мс. */
export interface HapticPulse {
  intensity: number;
  durationMs: number;
}

/**
 * Толчки. Каждый отклик — один вызов привода, без таймеров: в эмуляторе шлема второй толчок двойного рисунка,
 * отложенный таймером на 0,21 с, после потери руля приходил через 0,50–0,53 с (два прогона; причину опоздания не
 * разбирал). Различаются длительностью и силой: короткий — «есть», долгий сильный — «потерял», средний слабый —
 * «нельзя».
 */
export const HAPTIC_PATTERNS: Readonly<Record<HapticCue, HapticPulse>> = {
  armed: { intensity: 0.6, durationMs: 60 },
  lost: { intensity: 1.0, durationMs: 380 },
  blocked: { intensity: 0.35, durationMs: 200 }
};

/**
 * Плитка TELEOP перешла в ``ARM`` — руль подтверждён арбитром, команды стика пошли роботу.
 *
 * Только сам переход: пока плитка держит ``ARM``, толчков нет. ``ЖДУ РУЛЬ`` откликом не сопровождается — это ещё
 * не ответ, а его ожидание.
 */
export function armedCue(previous: ArmHudState, next: ArmHudState): HapticCue | null {
  return next === "armed" && previous !== "armed" ? "armed" : null;
}

/**
 * Взвод снят или клик отклонён с пояснением на плитке: какой отклик дать.
 *
 * ``wasArmed`` — стик был взведён (руль наш или заявка ждала ответа): его сняли без оператора — ``lost``.
 * Взвода не было — оператору отказано на клик: ``blocked``.
 */
export function refusalCue(wasArmed: boolean): HapticCue {
  return wasArmed ? "lost" : "blocked";
}

/** Привод контроллера, каким его отдают браузеры шлема (``pulse``) и настольный Chrome (``playEffect``). */
interface HapticActuatorLike {
  pulse?: (intensity: number, durationMs: number) => Promise<unknown> | unknown;
  playEffect?: (type: string, params: Record<string, number>) => Promise<unknown> | unknown;
}

interface HapticGamepadLike {
  hapticActuators?: ReadonlyArray<HapticActuatorLike | null | undefined>;
  vibrationActuator?: HapticActuatorLike | null;
}

/** Источник ввода в той части, которая нужна для отклика (``XRInputSource`` ей удовлетворяет). */
export interface HapticSource {
  handedness: string;
  gamepad?: unknown;
}

function actuatorOf(source: HapticSource): HapticActuatorLike | null {
  const gamepad = source.gamepad as HapticGamepadLike | null | undefined;
  if (!gamepad) return null;
  const first = gamepad.hapticActuators?.[0];
  if (first && (typeof first.pulse === "function" || typeof first.playEffect === "function")) return first;
  const vibration = gamepad.vibrationActuator;
  if (vibration && (typeof vibration.pulse === "function" || typeof vibration.playEffect === "function")) {
    return vibration;
  }
  return null;
}

function fire(actuator: HapticActuatorLike, pulse: HapticPulse): void {
  try {
    const started =
      typeof actuator.pulse === "function"
        ? actuator.pulse(pulse.intensity, pulse.durationMs)
        : actuator.playEffect?.("dual-rumble", {
            duration: pulse.durationMs,
            strongMagnitude: pulse.intensity,
            weakMagnitude: pulse.intensity
          });
    // Привод может отказать (контроллер уснул, страница не в фокусе): отклик — подсказка, а не команда.
    if (started && typeof (started as Promise<unknown>).catch === "function") {
      void (started as Promise<unknown>).catch(() => undefined);
    }
  } catch {
    // То же: молча.
  }
}

/**
 * Дать отклик на контроллер руки ``hand``. Возвращает число приводов, которым отправлен толчок: 0 — отклика нет
 * (привода нет, контроллер не найден).
 */
export function playHaptic(sources: readonly HapticSource[], cue: HapticCue, hand: string): number {
  const pulse = HAPTIC_PATTERNS[cue];
  let sent = 0;
  for (const source of sources) {
    if (source.handedness !== hand) continue;
    const actuator = actuatorOf(source);
    if (!actuator) continue;
    fire(actuator, pulse);
    sent += 1;
  }
  return sent;
}
