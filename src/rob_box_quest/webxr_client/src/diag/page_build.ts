// Имя сборки страницы (issue #5721).
//
// Страница мостика в шлеме живёт сутками, консоль за это время меняют. Чтобы было видно, что открыто в шлеме,
// у каждой сборки клиента есть имя — отпечаток её файлов. Vite кладёт его в `index.html`
// (`<meta name="rob-box-build" content="…">`, см. `scripts/build_fingerprint.ts`). Страница читает имя из своего
// документа и называет его в `HELLO.build`; узел читает имя из `index.html`, который отдаёт, и называет его в
// `WELCOME.client_build`. Имена разные — страница устарела.
//
// Модуль без DOM и без Node: его читают и страница, и сборка (vite.config.ts).

/** Имя мета-тега с отпечатком сборки в `index.html`. */
export const BUILD_META_NAME = "rob-box-build";
/** Имя «сборки» в режиме разработки (vite dev): её ни с чем не сравнивают. */
export const DEV_BUILD = "dev";
/** Наибольшая длина имени сборки; столько же принимает узел (`server/static_build.py`). */
export const BUILD_MAX_LENGTH = 32;

const BUILD_PATTERN = new RegExp(`^[0-9A-Za-z._-]{1,${BUILD_MAX_LENGTH}}$`);

/** Имя сборки, если значение на него похоже; иначе `null`. */
export function normalizeBuild(value: unknown): string | null {
  if (typeof value !== "string") return null;
  const trimmed = value.trim();
  return BUILD_PATTERN.test(trimmed) ? trimmed : null;
}

/** Имя сборки из документа страницы; `null` — мета-тега нет или в нём не имя. */
export function readPageBuild(doc: Pick<Document, "querySelector">): string | null {
  const meta = doc.querySelector(`meta[name="${BUILD_META_NAME}"]`);
  return normalizeBuild(meta?.getAttribute("content"));
}

/**
 * Имя сборки из текста `index.html` — того, что консоль отдаёт прямо сейчас (issue #5735: страница запрашивает
 * свой адрес и смотрит, на что перезагрузится). `null` — мета-тега нет или в нём не имя.
 */
export function readBuildFromHtml(html: string): string | null {
  const match = new RegExp(`<meta\\s+name="${BUILD_META_NAME}"\\s+content="([^"]*)"`, "i").exec(html);
  return match === null ? null : normalizeBuild(match[1]);
}

/**
 * Страница устарела: обе сборки известны, ни одна не `dev`, и они разные.
 *
 * Не с чем сравнить — не устарела: старый узел сборку не называет, а в режиме разработки её нет.
 */
export function isPageStale(pageBuild: string | null, consoleBuild: string | null): boolean {
  if (pageBuild === null || consoleBuild === null) return false;
  if (pageBuild === DEV_BUILD || consoleBuild === DEV_BUILD) return false;
  return pageBuild !== consoleBuild;
}
