// «НЕТ КАРТЫ» (issue #5379): сторож локализации робота закрыл поездки — робот потерял, где он на карте.
//
// Источник — событие узла консоли `localization_guard` (quest_node: /navigation/localization_guard,
// core/localization_guard.py): состояние целиком при перемене и раз в 5 с, `age_s` — сколько секунд сторож в нём.
// Здесь событие разбирается и превращается в тревогу `robot_alert` с кодом LOCALIZATION_LOST: всплывающее сообщение
// при потере и плашка тревоги в HUD, пока карта не вернулась (scene/alert_toast.ts — тот же путь, что у тревог робота).
// Повтор того же состояния тревогу не поднимает заново.
//
// Правило ADR-0018: пока сторож ничего не прислал — про карту ничего не говорим.

import type { RobotAlert } from "../scene/alert_toast";

export const LOCALIZATION_LOST_CODE = "LOCALIZATION_LOST";

export interface LocalizationGuard {
  lost: boolean;
  /** Почему сторож закрыт (`start`, `odom`, `localization_pose` …); у открытого — пусто. */
  reason: string;
  /** Сколько секунд сторож в этом состоянии (на момент отправки консолью). */
  ageS: number;
}

/** Причины закрытого сторожа словами оператора; незнакомая — кодом. */
export const GUARD_REASON_WORDS: Readonly<Record<string, string>> = {
  start: "навигация запускается",
  odom: "нет одометрии",
  localization_pose: "нет позы на карте"
};

const isRecord = (value: unknown): value is Record<string, unknown> => typeof value === "object" && value !== null;

/** Событие `localization_guard` → состояние; чужое/битое → null. */
export function parseLocalizationGuard(raw: unknown): LocalizationGuard | null {
  if (!isRecord(raw) || raw.type !== "localization_guard") return null;
  if (raw.state !== "lost" && raw.state !== "alive") return null;
  const ageS = typeof raw.age_s === "number" && Number.isFinite(raw.age_s) && raw.age_s >= 0 ? raw.age_s : 0;
  return { lost: raw.state === "lost", reason: typeof raw.reason === "string" ? raw.reason : "", ageS };
}

/**
 * Текст тревоги: что случилось, почему и с какого времени (часы шлема). Коротко: плашка тревоги HUD — в ширину
 * таблицы, и длинная строка теряла время («… нет одометрии · с…», консоль площадки 16.12 02:41Z).
 */
export function localizationLostText(args: Record<string, unknown>): string {
  const reason = typeof args.reason === "string" && args.reason ? GUARD_REASON_WORDS[args.reason] ?? args.reason : "";
  const since = typeof args.since_ms === "number" ? ` · с ${clockOf(args.since_ms)}` : "";
  return `НЕТ КАРТЫ — ${reason || "робот не знает, где он"}${since}`;
}

function clockOf(ms: number): string {
  const d = new Date(ms);
  const p = (n: number): string => String(n).padStart(2, "0");
  return `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
}

/** Переходы сторожа → тревоги для `alertToast.ingest`: подъём при потере карты, снятие при возврате. */
export class LocalizationGuardTracker {
  private lost: boolean | null = null;
  private reason = "";

  /** Новое состояние; вернуть тревогу к показу (или снятию), если оно поменялось, иначе null. */
  apply(guard: LocalizationGuard, nowMs: number): RobotAlert | null {
    const changed = guard.lost !== this.lost || (guard.lost && guard.reason !== this.reason);
    if (!changed) return null;
    const wasLost = this.lost === true;
    this.lost = guard.lost;
    this.reason = guard.reason;
    if (!guard.lost && !wasLost) return null; // карта была — снимать нечего
    return {
      code: LOCALIZATION_LOST_CODE,
      active: guard.lost,
      level: guard.lost ? "error" : "info",
      args: guard.lost ? { reason: guard.reason, since_ms: nowMs - guard.ageS * 1000 } : {},
      ts_ms: nowMs
    };
  }

  /** Связь с консолью пропала: что со сторожем — не факт, следующее событие поднимет тревогу заново. */
  reset(): void {
    this.lost = null;
    this.reason = "";
  }
}
