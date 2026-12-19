// Карточка «кто перед роботом» (#5767): кого из узнанных лиц в кадре показать, когда карточку убрать, что в ней
// писать и когда спросить снимок и сводку.
//
// Слово владельца 14.12.2026: «лицо показано, которое он распознал, имя, кличка и какие-то данные, когда он говорит с
// ним»; 17.12.2026 20:14Z: «на счёт карточки кто перед роботом — это интересно». Источник — кадры рамок
// (`person_detections`, ≤5 Гц, `state/detections.ts`): лицо с `personId` — человек из базы лиц. Показываем самого
// крупного в кадре — он ближе всех и чаще всего тот, с кем робот говорит; чтобы карточка не прыгала между двумя
// людьми, прежний остаётся, пока его лицо не меньше `FRONT_KEEP_RATIO` самого крупного. Узнанного лица нет дольше
// `FRONT_LINGER_MS` — карточка уходит (честно: робот его больше не видит), а не держит последнего увиденного.
//
// Сводку (имя, кличка, сколько встреч) карточка берёт из строк списка лиц (`FaceRow`: ответы `face_list` экрана «ЛИЦА»
// и свои, итог тула `people_list`), снимок — `face_photo` полным id из детектора; команды те же, что у экрана «ЛИЦА»,
// новых в протоколе нет. Расстояния на карточке нет: оно меняется каждый кадр рамок (холст перерисовывался бы пять раз
// в секунду), а подпись рамки его уже показывает. Чистая логика без three.js и сокета: спрашивает и рисует main.ts.
//
// Адресат (запись шлема 18.12.2026, разбор bridgeqa): во время доклада Петру Сергеевичу его лицо ушло выше кадра,
// мимо прошёл Максим — и карточка «перед роботом» показала Максима. Адресат — к кому робот едет или с кем говорит по
// заданию: имя из шага встречи с человеком в веренице (`MindFeed.addressee`, «ГОЛОВА»). Адресат в кадре — карточка
// его, даже если рядом лицо крупнее (шапка «АДРЕСАТ»); моргнул детектор — держится `FRONT_ADDRESSEE_HOLD_MS`. В кадре
// другой — карточка его, шапка «В КАДРЕ · НЕ АДРЕСАТ», а нижняя строка (крупнее шапки, читается в шлеме) называет
// адресата: «адресат — Пётр Сергеевич».

import type { Detection } from "./detections";
import type { FaceList, FaceRow } from "./faces";

/** Прежний человек остаётся на карточке, пока его лицо не меньше этой доли самого крупного в кадре. */
export const FRONT_KEEP_RATIO = 0.6;
/** Узнанного лица нет дольше, мс, — карточка уходит (кадры рамок идут 5 раз в секунду, детектор может моргнуть). */
export const FRONT_LINGER_MS = 3000;
/** Снимков в памяти карточки не больше: люди перед роботом меняются редко, снимок — 256 px. */
export const FRONT_PHOTOS_KEPT = 8;
/** Список «сегодня» карточка спрашивает не чаще, мс. */
export const FRONT_LIST_GAP_MS = 15000;
/** Сколько раз спросить сводку о человеке, которого нет в списке (новое лицо: встреча ещё не записана). */
export const FRONT_LIST_TRIES = 3;
/** Адресат держится на карточке, пока его лица нет в кадре не дольше, мс: детектор моргает, а рядом кто-то крупнее. */
export const FRONT_ADDRESSEE_HOLD_MS = 1500;

/** Кто человек на карточке для робота: перед роботом (адресата нет), адресат, в кадре другой (адресат есть). */
export type FrontRole = "front" | "addressee" | "other";

/** Слова имени: строчные, «ё» как «е», без знаков. */
function nameWords(value: string): string[] {
  return value.toLowerCase().replace(/ё/g, "е").split(/[^\p{L}\p{N}]+/u).filter(Boolean);
}

/** Одно имя: без регистра, «ё» как «е»; или все слова короткого есть в длинном («Пётр» и «Пётр Сергеевич»). */
export function sameName(a: string | null, b: string | null): boolean {
  if (a === null || b === null) return false;
  const left = nameWords(a);
  const right = nameWords(b);
  if (left.length === 0 || right.length === 0) return false;
  const [short, long] = left.length <= right.length ? [left, right] : [right, left];
  return short.every((word) => long.includes(word));
}

/** Шапка карточки: кто это для робота сейчас. */
export function frontHeading(role: FrontRole): string {
  if (role === "addressee") return "АДРЕСАТ · ПЕРЕД РОБОТОМ";
  if (role === "other") return "В КАДРЕ · НЕ АДРЕСАТ";
  return "ПЕРЕД РОБОТОМ";
}

/** Узнанное лицо кадра. */
export interface FrontFace {
  personId: string;
  /** Имя из детектора; `null` — человек в базе есть, а имени нет. */
  name: string | null;
  /** Площадь рамки, доли кадра. */
  area: number;
}

/** Узнанные лица кадра рамок: только лица с id человека. */
export function recognizedFaces(detections: readonly Detection[]): FrontFace[] {
  const faces: FrontFace[] = [];
  for (const d of detections) {
    if (d.cls !== "face" || d.personId === null) continue;
    faces.push({ personId: d.personId, name: d.name, area: d.w * d.h });
  }
  return faces;
}

/** Кого показать: прежнего, если он в кадре и не мелочь рядом с самым крупным; иначе самого крупного; никого — `null`. */
export function pickFrontFace(faces: readonly FrontFace[], currentId: string | null): FrontFace | null {
  if (faces.length === 0) return null;
  let biggest = faces[0];
  for (const face of faces) if (face.area > biggest.area) biggest = face;
  const current = currentId === null ? undefined : faces.find((face) => face.personId === currentId);
  if (current !== undefined && current.area >= biggest.area * FRONT_KEEP_RATIO) return current;
  return biggest;
}

/** Кто на карточке сейчас: кадры рамок, адресат задания и время; сам ничего не рисует и не спрашивает. */
export class FrontPersonTracker {
  private current: FrontFace | null = null;
  private seenAtMs = Number.NEGATIVE_INFINITY;
  private addressee: string | null = null;
  private addresseeSeenAtMs = Number.NEGATIVE_INFINITY;

  /** Адресат задания (`null` — нет). Возвращает, сменился ли. */
  setAddressee(name: string | null): boolean {
    const next = name !== null && name.trim() ? name.trim() : null;
    if (next === this.addressee) return false;
    this.addressee = next;
    this.addresseeSeenAtMs = Number.NEGATIVE_INFINITY;
    return true;
  }

  addresseeName(): string | null {
    return this.addressee;
  }

  /** Кто человек на карточке для робота. */
  role(): FrontRole {
    if (this.current === null || this.addressee === null) return "front";
    return this.isAddressee(this.current) ? "addressee" : "other";
  }

  /** Кадр рамок. Возвращает, кто на карточке после него (`null` — никого). */
  update(detections: readonly Detection[], nowMs: number): FrontFace | null {
    const picked = this.pick(recognizedFaces(detections), nowMs);
    if (picked !== null) {
      this.current = picked;
      this.seenAtMs = nowMs;
    }
    return this.tick(nowMs);
  }

  private isAddressee(face: FrontFace): boolean {
    return sameName(face.name, this.addressee);
  }

  /** Адресат в кадре — он, даже мелкий; моргнул — держим его; иначе — как без адресата. `null` — карточку не менять. */
  private pick(faces: readonly FrontFace[], nowMs: number): FrontFace | null {
    const target = faces.find((face) => this.isAddressee(face));
    if (target !== undefined) {
      this.addresseeSeenAtMs = nowMs;
      return target;
    }
    const holding = this.current !== null && this.isAddressee(this.current);
    if (holding && nowMs - this.addresseeSeenAtMs <= FRONT_ADDRESSEE_HOLD_MS) return null;
    return pickFrontFace(faces, this.current?.personId ?? null);
  }

  /** Такт: узнанного лица давно нет — карточка уходит. */
  tick(nowMs: number): FrontFace | null {
    if (this.current !== null && nowMs - this.seenAtMs > FRONT_LINGER_MS) this.current = null;
    return this.current;
  }

  /** Рамки выключили или сменилась комната: карточка уходит сразу. */
  reset(): void {
    this.current = null;
    this.seenAtMs = Number.NEGATIVE_INFINITY;
  }
}

/** Строка списка лиц того же человека: id строки — начало id из детектора (у владельца — 8 знаков). */
export function rowForPerson(rows: Iterable<FaceRow>, personId: string): FaceRow | null {
  const id = personId.toLowerCase();
  for (const row of rows) if (row.id.length > 0 && id.startsWith(row.id.toLowerCase())) return row;
  return null;
}

function plural(n: number, one: string, few: string, many: string): string {
  const mod10 = n % 10;
  const mod100 = n % 100;
  if (mod10 === 1 && mod100 !== 11) return one;
  if (mod10 >= 2 && mod10 <= 4 && (mod100 < 12 || mod100 > 14)) return few;
  return many;
}

/** Что написано на карточке: имя крупно, кличка, сколько встреч, приметы. */
export interface FrontCardText {
  title: string;
  epithet: string | null;
  details: string;
  /** Приметы из базы лиц (`FaceRow.look`, #6256); нет — `null`. */
  look: string | null;
}

/** Тексты карточки; без имени — кличка или «незнакомец <id>», как в ячейке экрана «ЛИЦА». */
export function frontCardText(face: FrontFace, row: FaceRow | null): FrontCardText {
  const name = row?.name ?? face.name;
  const epithet = row?.epithet ?? null;
  const title = name ?? (epithet !== null ? `«${epithet}»` : `незнакомец ${face.personId.slice(0, 8)}`);
  const encounters = row?.encounters ?? 0;
  return {
    title,
    epithet: name !== null && epithet !== null ? `«${epithet}»` : null,
    details: encounters > 0 ? `${encounters} ${plural(encounters, "встреча", "встречи", "встреч")}` : "узнал по лицу",
    look: row?.look ?? null
  };
}

/** Что показать на карточке (`null` у `show` — карточки нет). */
export interface FrontPersonView {
  personId: string;
  /** Кто это для робота сейчас и шапка карточки по этому. */
  role: FrontRole;
  heading: string;
  title: string;
  epithet: string | null;
  details: string;
  /** Приметы из базы лиц (слово владельца 18.12.2026 18:13Z: «приметы, во что одет, усы, причёска»); нет — `null`. */
  look: string | null;
  /** Снимок из базы лиц; `null` — нет (или ещё не пришёл, см. `photoPending`). */
  photo: CanvasImageSource | null;
  /** Снимок спросили, ответа ещё нет. */
  photoPending: boolean;
}

/** Что карточка просит у main.ts. */
export interface FrontPersonHooks {
  /** Спросить снимок (`face_photo` полным id из детектора). `false` — не ушёл. */
  askPhoto(personId: string): boolean;
  /** Спросить список «сегодня» (`face_list`). `false` — не ушёл (нет связи, экран «ЛИЦА» открыт). */
  askRows(): boolean;
  /** Карточка изменилась: показать (`null` — убрать). */
  show(view: FrontPersonView | null): void;
}

/** Ответ на список карточка ждёт не дольше, мс (консоль отвечает за 8 с — сама или отказом «timeout»). */
export const FRONT_LIST_TIMEOUT_MS = 20000;

interface KeptPhoto {
  image: CanvasImageSource | null;
  /** Номер прихода: новый снимок того же человека — новая перерисовка. */
  serial: number;
}

function key(personId: string): string {
  return personId.trim().toLowerCase();
}

function closeImage(image: CanvasImageSource | null | undefined): void {
  if (image && "close" in image && typeof image.close === "function") image.close();
}

/**
 * Карточка целиком: кто перед роботом, его сводка и снимок, когда спросить и когда перерисовать. Перерисовка — только
 * когда меняется написанное или снимок, а не на каждый кадр рамок.
 */
export class FrontPersonModel {
  private readonly tracker = new FrontPersonTracker();
  private face: FrontFace | null = null;
  /** Строки списков лиц по id (8 знаков, строчными): последние, что приходили. */
  private readonly rows = new Map<string, FaceRow>();
  /** Снимки по полному id (строчными); порядок вставки — порядок вытеснения. */
  private readonly photos = new Map<string, KeptPhoto>();
  private photoSerial = 0;
  /** Снимки, которые карточка спросила и ждёт (полный id, строчными). */
  private readonly photosAsked = new Set<string>();
  private listPending = false;
  private listAskedMs = Number.NEGATIVE_INFINITY;
  /** Сколько раз спрашивали сводку о человеке (по полному id). */
  private readonly listTries = new Map<string, number>();
  private shownKey = "";

  constructor(private readonly hooks: FrontPersonHooks) {}

  /** Кадр рамок (рамки включены). */
  update(detections: readonly Detection[], nowMs: number): void {
    this.apply(this.tracker.update(detections, nowMs), nowMs);
  }

  /** Такт таймера: узнанного лица давно нет — карточка уходит; сводки нет — спросить снова. */
  tick(nowMs: number): void {
    this.apply(this.tracker.tick(nowMs), nowMs);
  }

  /** Адресат задания («ГОЛОВА», `MindFeed.addressee`); сменился — шапка карточки сразу, выбор лица — с кадром рамок. */
  setAddressee(name: string | null, nowMs: number): void {
    if (this.tracker.setAddressee(name)) this.apply(this.tracker.tick(nowMs), nowMs);
  }

  /**
   * Ответ `face_list`: строки — в сводку карточки. `true` — это ответ на просьбу карточки (filter «today», первая
   * страница): экрану «ЛИЦА» его не отдавать, он его не спрашивал.
   */
  takeList(list: FaceList, nowMs: number): boolean {
    const own = this.listPending && list.filter === "today" && list.offset === 0;
    if (own) this.listPending = false;
    if (list.ok) this.noteRows(list.people, nowMs);
    return own;
  }

  /** Строки списка лиц из другого источника (итог тула `people_list`). */
  noteRows(rows: readonly FaceRow[], nowMs: number): void {
    for (const row of rows) this.rows.set(key(row.id), row);
    this.apply(this.face, nowMs);
  }

  /** Снимок с этим id спрашивала карточка (тогда ответ — ей, экрану «ЛИЦА» не отдавать). */
  ownsPhoto(personId: string): boolean {
    return this.photosAsked.has(key(personId));
  }

  /** Снимок не пришёл из-за связи: спросить снова на следующем такте. */
  photoFailed(personId: string): void {
    this.photosAsked.delete(key(personId));
  }

  /** Снимок пришёл (`null` — у владельца снимка нет). */
  setPhoto(personId: string, image: CanvasImageSource | null, nowMs: number): void {
    const id = key(personId);
    this.photosAsked.delete(id);
    const previous = this.photos.get(id);
    if (previous !== undefined && previous.image !== image) closeImage(previous.image);
    this.photos.delete(id);
    this.photoSerial += 1;
    this.photos.set(id, { image, serial: this.photoSerial });
    const current = this.face === null ? null : key(this.face.personId);
    for (const [oldest, kept] of this.photos) {
      if (this.photos.size <= FRONT_PHOTOS_KEPT) break;
      if (oldest === current) continue; // снимок человека на карточке не вытесняем
      closeImage(kept.image);
      this.photos.delete(oldest);
    }
    this.apply(this.face, nowMs);
  }

  /** Новый сеанс: ответы в полёте ушли с прежним сокетом — спросить заново. */
  connectionReset(): void {
    this.photosAsked.clear();
    this.listPending = false;
    this.listAskedMs = Number.NEGATIVE_INFINITY;
  }

  /** Рамки выключили: карточка уходит сразу. Сводка и снимки остаются. */
  hide(): void {
    this.tracker.reset();
    this.apply(null, Number.NEGATIVE_INFINITY);
  }

  /** Другая комната симулятора: всё прежнее — чужое. */
  reset(): void {
    this.tracker.reset();
    this.tracker.setAddressee(null);
    this.rows.clear();
    for (const kept of this.photos.values()) closeImage(kept.image);
    this.photos.clear();
    this.listTries.clear();
    this.connectionReset();
    this.apply(null, Number.NEGATIVE_INFINITY);
  }

  /** Что на карточке (`null` — карточки нет); для рисунка, журнала и тестов. */
  view(): FrontPersonView | null {
    const face = this.face;
    if (face === null) return null;
    const id = key(face.personId);
    const kept = this.photos.get(id);
    const role = this.tracker.role();
    const text = frontCardText(face, rowForPerson(this.rows.values(), id));
    const addressee = this.tracker.addresseeName();
    return {
      personId: face.personId,
      role,
      heading: frontHeading(role),
      ...text,
      // В кадре не адресат — нижняя строка называет адресата вместо числа встреч.
      details: role === "other" && addressee !== null ? `адресат — ${addressee}` : text.details,
      photo: kept?.image ?? null,
      photoPending: kept === undefined && this.photosAsked.has(id)
    };
  }

  private apply(face: FrontFace | null, nowMs: number): void {
    this.face = face;
    if (face !== null) this.ask(face, nowMs);
    const view = this.view();
    const shownKey = view === null ? "" : this.keyOf(view);
    if (shownKey === this.shownKey) return;
    this.shownKey = shownKey;
    this.hooks.show(view);
  }

  private keyOf(view: FrontPersonView): string {
    const kept = this.photos.get(key(view.personId));
    const photo = kept !== undefined ? `снимок ${kept.serial}` : view.photoPending ? "ждём" : "—";
    return [view.personId, view.heading, view.title, view.epithet ?? "", view.details, view.look ?? "", photo].join("|");
  }

  private ask(face: FrontFace, nowMs: number): void {
    const id = key(face.personId);
    if (!this.photos.has(id) && !this.photosAsked.has(id)) {
      // Отметка — до просьбы: отказ отправки приходит изнутри неё (`photoFailed`).
      this.photosAsked.add(id);
      if (!this.hooks.askPhoto(face.personId)) this.photosAsked.delete(id);
    }
    if (this.listPending && nowMs - this.listAskedMs > FRONT_LIST_TIMEOUT_MS) this.listPending = false;
    if (this.listPending || rowForPerson(this.rows.values(), id) !== null) return;
    const tries = this.listTries.get(id) ?? 0;
    if (tries >= FRONT_LIST_TRIES || nowMs - this.listAskedMs < FRONT_LIST_GAP_MS) return;
    if (!this.hooks.askRows()) return;
    this.listPending = true;
    this.listAskedMs = nowMs;
    this.listTries.set(id, tries + 1);
  }
}
