// Отпечаток сборки клиента (issue #5721) — имя, по которому страница и узел узнают, одна ли у них сборка.
//
// Считается при `vite build` (плагин в vite.config.ts) по содержимому всех файлов сборки: чанки и ассеты бандла,
// файлы `public/`, сам `index.html`. Время, git и окружение в него не входят: тот же клиент, собранный заново в
// другом образе, получает то же имя — иначе после замены консоли без правок клиента страница зря считала бы себя
// устаревшей.

import { createHash } from "node:crypto";
import { type Dirent, readdirSync, readFileSync } from "node:fs";
import path from "node:path";

// Те же имена, что в `src/diag/page_build.ts`; равенство сверяет тест. Оттуда их не берём: этот файл грузит Node
// вместе с vite.config.ts, а странице незачем тянуть за константой модуль с `node:crypto`.
/** Имя мета-тега с отпечатком сборки в `index.html`. */
export const BUILD_META_NAME = "rob-box-build";
/** Имя «сборки» в режиме разработки. */
export const DEV_BUILD = "dev";
const BUILD_NAME_PATTERN = /^[0-9A-Za-z._-]{1,32}$/;

/** Файл сборки: путь относительно корня статики (через `/`) и отпечаток его содержимого. */
export interface FingerprintEntry {
  path: string;
  digest: string;
}

/** Знаков в имени сборки: 48 бит sha256 — случайно совпасть двум сборкам негде. */
export const FINGERPRINT_LENGTH = 12;

/** sha256 содержимого, hex. */
export function digestOf(content: string | Uint8Array): string {
  return createHash("sha256").update(content).digest("hex");
}

/** Имя сборки по её файлам. От порядка файлов не зависит. */
export function buildFingerprint(entries: readonly FingerprintEntry[]): string {
  const sorted = [...entries].sort((a, b) => (a.path < b.path ? -1 : a.path > b.path ? 1 : 0));
  const hash = createHash("sha256");
  for (const entry of sorted) {
    hash.update(`${entry.path}\0${entry.digest}\n`);
  }
  return hash.digest("hex").slice(0, FINGERPRINT_LENGTH);
}

/** Все файлы каталога (рекурсивно) с отпечатками. Каталога нет — пусто. */
export function directoryEntries(root: string, prefix = ""): FingerprintEntry[] {
  let items: Dirent[];
  try {
    items = readdirSync(root, { withFileTypes: true });
  } catch {
    return [];
  }
  const entries: FingerprintEntry[] = [];
  for (const item of items) {
    const full = path.join(root, item.name);
    const relative = prefix === "" ? item.name : `${prefix}/${item.name}`;
    if (item.isDirectory()) {
      entries.push(...directoryEntries(full, relative));
    } else if (item.isFile()) {
      entries.push({ path: relative, digest: digestOf(readFileSync(full)) });
    }
  }
  return entries;
}

/**
 * Записать имя сборки в конец `<head>`: `<meta name="rob-box-build" content="…">`. Прежний тег заменяется.
 *
 * Бросает, если имя не годится или `</head>` нет: сборка без имени должна упасть, а не уехать молча.
 */
export function injectBuildMeta(html: string, build: string): string {
  if (!BUILD_NAME_PATTERN.test(build)) {
    throw new Error(`build_fingerprint: "${build}" не годится в имя сборки`);
  }
  const tag = `<meta name="${BUILD_META_NAME}" content="${build}" />`;
  const existing = new RegExp(`<meta\\s+name="${BUILD_META_NAME}"[^>]*>`, "i");
  if (existing.test(html)) return html.replace(existing, tag);
  // В конец <head>: первой в нём должна остаться кодировка.
  const headEnd = /[ \t]*<\/head>/i.exec(html);
  if (headEnd === null) {
    throw new Error("build_fingerprint: в index.html нет </head> — имя сборки записать некуда");
  }
  return `${html.slice(0, headEnd.index)}    ${tag}\n${html.slice(headEnd.index)}`;
}
