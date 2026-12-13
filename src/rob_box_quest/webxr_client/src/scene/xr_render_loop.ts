// Кто рисует кадр в сеансе XR (issue #5539).
//
// В шлеме кадр обязан рисовать один цикл — цикл XR (`session.requestAnimationFrame`):
// только в его вызове буфер кадра шлема действителен. У `WebGLRenderer` из
// three.js циклов два: оконный (`window.requestAnimationFrame`) и XR.
// `setAnimationLoop(callback)` запускает оконный всегда, а останавливает его
// только событие начала сеанса XR. Поэтому порядок вызовов важен:
//
//   setAnimationLoop(кадр) → setSession(сеанс)   оконный цикл остановлен началом сеанса;
//   setSession(сеанс) → setAnimationLoop(кадр)   оконный цикл запущен заново и
//                                                 весь сеанс рисует в буфер шлема
//                                                 второй раз, вне кадра XR.
//
// Мостик делал второе. Нашла сводка `client_report`: в эмуляторе шлема на
// каждый кадр XR приходился ещё один вызов отрисовки (568 и 568 за 10 с).
//
// Чистая логика без Three.js: тесты — tests/xr_render_loop.test.ts.

/** Кадр отрисовки: цикл XR зовёт его с кадром XR, оконный цикл — без. */
export type RenderFrame = (time?: number, xrFrame?: unknown) => void;

/** Что нужно от `THREE.WebGLRenderer`, чтобы отдать отрисовку циклу XR. */
export interface XrLoopRenderer {
  setAnimationLoop(callback: RenderFrame | null): void;
  xr: {
    enabled: boolean;
    setSession(session: XRSession | null): Promise<void>;
  };
}

/** Свой десктопный цикл мостика (`requestAnimationFrame` вне VR). */
export interface DesktopLoop {
  start(): void;
  stop(): void;
}

/**
 * Отрисовку в сеансе XR позвали вне кадра XR: рисовать нельзя. Оконный цикл
 * не знает о кадре XR и зовёт без него; цикл XR кадр передаёт всегда.
 */
export function isStrayRender(presenting: boolean, xrFrame: unknown): boolean {
  return presenting && (xrFrame === undefined || xrFrame === null);
}

/**
 * Отдать отрисовку циклу XR и дождаться начала сеанса.
 *
 * Цикл рендерера назначается ДО `setSession`: начало сеанса само остановит
 * оконный цикл three.js. Пока сеанс поднимается, сцену на странице рисует
 * он же — свой десктопный цикл мостика к этому моменту остановлен, двух
 * отрисовок на кадр нет. Сеанс не поднялся — всё возвращается как было.
 */
export async function handRenderLoopToXr(
  renderer: XrLoopRenderer,
  session: XRSession,
  renderFrame: RenderFrame,
  desktopLoop: DesktopLoop
): Promise<void> {
  // XR-режим рендерера включается до setSession: без этого three.js не
  // подменяет камеру на камеру XR и не привязывает буфер кадра шлема.
  renderer.xr.enabled = true;
  desktopLoop.stop();
  renderer.setAnimationLoop(renderFrame);
  try {
    await renderer.xr.setSession(session);
  } catch (error) {
    renderer.setAnimationLoop(null);
    renderer.xr.enabled = false;
    desktopLoop.start();
    throw error;
  }
}

/** Сеанс XR кончился: отрисовку забирает десктопный цикл мостика. */
export function takeRenderLoopFromXr(renderer: XrLoopRenderer, desktopLoop: DesktopLoop): void {
  // Конец сеанса запускает оконный цикл three.js с прежним кадром — снимаем
  // его: на странице рисует свой цикл мостика.
  renderer.setAnimationLoop(null);
  renderer.xr.enabled = false;
  desktopLoop.start();
}
