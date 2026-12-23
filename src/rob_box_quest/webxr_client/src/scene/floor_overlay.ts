// Пол мостика: SLAM-карта под ногами + логотип поверх неё в центре.
//
// Что где лежит по высоте (снизу вверх):
//   y ≤ 0.025  bridge_floor.glb — декоративный пол мостика. Это НЕ ноль:
//              у плит есть толщина, мировой bbox пола — y ∈ [−0.025, 0.025];
//   y = 0.05   карта (map_2d, 0x1103) — реальная решётка занятости;
//   y = 0.06   локальный костмап Nav2 (costmap_overlay.ts, issue #5660);
//   y = 0.07   логотип — эмблема на палубе, всегда поверх карты;
//   y = 0.5619 плоскость луча лидара (lidar_overlay.ts).
//
// Зазор до пола выбран по верхней грани GLB, а не «чуть больше нуля»:
// с включённым depth-тестом карта на 0.02 была не видна вообще — плиты
// палубы проходили НАД ней. Сейчас depth-тест выключен (см. ниже) и
// зазор уже не решает, но пусть остаётся честным: обратно включить
// depth-тест не должно значить «и снова всё пропало».
//
// Почему карта рисуется поверх геометрии комнаты (`depthTest: false`) —
// ровно как лидар и по той же причине (см. шапку lidar_overlay.ts).
// Решётка rtabmap — 47×37 м, комната мостика — 7×8. С включённым
// depth-тестом стены обрезают карту по границе комнаты, а лидар
// продолжает рисоваться поверх них: получается, что точки скана висят
// над стеной, а карта, которой они соответствуют, там же обрывается.
// Два слоя об одном и том же не должны спорить друг с другом, поэтому
// карта живёт в том же слое, что и скан, только под ним по renderOrder.
//
// Цена решения та же, что у лидара: смотришь на стену — видишь на её
// нижней части кусок пола, лежащего за ней. Поэтому карта смешивается
// АДДИТИВНО: она только подсвечивает то, что под ней (unknown = alpha 0 —
// ничего, свободно — синеватый отсвет, препятствия — яркий holo), и никогда
// не затемняет. С обычным смешиванием «свободные» клетки (тёмно-синие,
// 105/255) притемняли низ экрана-стены и палубу — карта читалась как грязь,
// а не как голограмма.
//
// Крылья ТАРС из этого правила выведены (#5913): на них текст, и пол за
// крылом читать мешал. Они рисуются после слоёв пола и закрывают их
// (scene/wing_render_order.ts), так что порядок слоёв пола держать ниже 15.
//
// Логотип — декорация и живёт иначе: с depth-тестом (подиум и голо-
// проекторы его закрывают), полупрозрачный и позади подиума. Раньше он
// лежал под ногами поверх всего, 3.2 м шириной, и при взгляде вниз
// перекрывал подиум и забивал карту.
//
// Ориентация. Робот стоит в начале координат сцены и смотрит в −Z (туда же
// смотрит фронтальная камера на экране-стене). Карта доворачивается под
// курс робота — см. `mapPlaneTransform` в map_payload.ts.
//
// Шейдер. Материалы карты и эмблемы с первого кадра стоят в сцене с
// прозрачной заглушкой 1×1 вместо картинки (issue #5579). three.js собирает
// программу при первом показе материала с новым набором признаков — и ждёт
// её прямо в кадре. Без заглушки это приходилось на первую карту с робота,
// то есть на первые секунды сеанса: на ПК 0,2 с главного потока, в шлеме
// больше, а пауза дольше 0,5 с — это остановка робота под рулём, дольше
// 1,5 с — ещё и разрыв соединения (сторож сеанса). Теперь программа
// собирается вместе со всей сценой, до входа в консоль, а с приходом
// картинки у материала меняется только текстура. Оба материала рисуются
// в один проход (`forceSinglePass`):
// плоскость сама себя не перекрывает, а два прохода — это две программы.

import * as THREE from "three";
import { applyView, type WorldView } from "../nav/world_view";
import { parseMapFrame, mapPlaneTransform, type MapFrame } from "./map_payload";
import { markTextureDirty, requestTextureUpload } from "./texture_uploads";

/** Высота плоскости карты: выше верхней грани плит палубы (0.025). */
export const MAP_Y = 0.05;
/** Высота логотипа — над плитами палубы (0.025). */
export const LOGO_Y = 0.07;

/** Ширина логотипа на полу в метрах (высота считается из пропорций SVG). */
export const LOGO_WIDTH_M = 2.6;
/**
 * Где лежит логотип: позади подиума (подиум — диаметр 2 м вокруг (0, 0)),
 * на полпути к задней стене. Повёрнут так, что читается, когда оператор
 * разворачивается к корме. Спереди пол занят картой и путём Nav2.
 */
export const LOGO_CENTER_Z = 2.6;
/** Непрозрачность логотипа: эмблема, а не слой данных. */
export const LOGO_OPACITY = 0.35;
/** Растр SVG по ширине. 2048 px на 3.2 м ≈ 640 px/м — читаемо вблизи. */
const LOGO_RASTER_PX = 2048;

/**
 * Прозрачная точка 1×1 в том же цветовом пространстве, что карта и эмблема.
 * С ней материал сразу собран в варианте «с текстурой» (см. шапку модуля).
 */
export function transparentPixel(): THREE.DataTexture {
  const texture = new THREE.DataTexture(new Uint8Array([0, 0, 0, 0]), 1, 1, THREE.RGBAFormat);
  texture.name = "pixel";
  texture.colorSpace = THREE.SRGBColorSpace;
  // Заливка — в начале ближайшего кадра, до отрисовки (#5539).
  markTextureDirty(texture);
  return texture;
}

/**
 * Отпечаток PNG карты: длина и два независимых 32-битных хеша по байтам.
 *
 * Узел консоли шлёт PNG заново раз в несколько секунд, даже если карта не менялась, — так её получает новый
 * зритель. Одинаковый отпечаток — та же картинка: декодировать её и заливать на GPU второй раз незачем
 * (issue #5779). Одного 32-битного хеша мало: совпадение у двух разных карт оставило бы на полу старую.
 */
export function pngFingerprint(png: Uint8Array): string {
  let fnv = 0x811c9dc5;
  let djb = 5381;
  for (let index = 0; index < png.length; index += 1) {
    const byte = png[index];
    fnv = Math.imul(fnv ^ byte, 0x01000193);
    djb = (Math.imul(djb, 33) + byte) | 0;
  }
  return `${png.length}:${(fnv >>> 0).toString(16)}:${(djb >>> 0).toString(16)}`;
}

/** Решётка, которой принадлежит картинка карты: по ней панель «КАРТА» знает, где у картинки какой метр. */
export type MapTextureGrid = Pick<MapFrame, "resolution" | "width" | "height" | "originX" | "originY">;
export type MapTextureListener = (texture: THREE.Texture | null, grid: MapTextureGrid | null) => void;

export interface FloorOverlayHandle {
  /** Корень оверлея — добавляется в сцену. */
  object: THREE.Group;
  /**
   * Кадр map_2d (0x1103). Возвращает `false`, если payload битый или в нём
   * нет позы робота (карту тогда некуда класть — она остаётся скрытой).
   */
  ingestMapPayload(payload: Uint8Array): boolean;
  /** Последний разобранный кадр карты (для тестов и HUD). */
  lastMapFrame(): MapFrame | null;
  /** Виден ли сейчас слой карты. */
  isMapVisible(): boolean;
  /** Вид пола (issue #5796): карта увеличивается вместе с ним, эмблема на палубе остаётся как есть. */
  setView(view: WorldView): void;
  /**
   * Слушатель картинки карты — для панели «КАРТА» (issue #5766): она показывает ту же текстуру, что лежит на
   * полу, второй заливки на GPU нет. Зовётся в начале кадра, вместе с заливкой новой картинки; `grid` — решётка,
   * которой эта картинка принадлежит. `null` — карты нет. Возвращает отписку.
   */
  onMapTexture(listener: MapTextureListener): () => void;
  /**
   * Подгрузить логотип на пол. Ошибка загрузки не фатальна — мостик
   * работает и без эмблемы, поэтому промис резолвится в `false`.
   */
  loadLogo(url?: string): Promise<boolean>;
  dispose(): void;
}

export function createFloorOverlay(): FloorOverlayHandle {
  const object = new THREE.Group();

  // ── Карта ───────────────────────────────────────────────────────────
  // Группа держит поворот под курс робота, плоскость внутри неё — сдвиг
  // центра решётки относительно робота. Разделение не косметическое:
  // поворот и сдвиг заданы в разных кадрах (см. mapPlaneTransform).
  const mapGroup = new THREE.Group();
  // До первой карты — прозрачная заглушка: аддитивно она не добавляет ничего.
  let mapTexture: THREE.Texture = transparentPixel();
  const mapMaterial = new THREE.MeshBasicMaterial({
    map: mapTexture,
    transparent: true,
    depthTest: false, // поверх геометрии комнаты — см. шапку модуля
    depthWrite: false,
    // Только подсветка, без затемнения — см. шапку модуля.
    blending: THREE.AdditiveBlending,
    fog: false, // туман сцены 6→16 м, карта достаёт дальше
    toneMapped: false,
    side: THREE.DoubleSide,
    forceSinglePass: true
  });
  const mapMesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), mapMaterial);
  mapMesh.rotation.x = -Math.PI / 2;
  mapMesh.renderOrder = 5;
  mapMesh.frustumCulled = false; // плоскость больше комнаты, центр уезжает
  mapGroup.add(mapMesh);
  object.add(mapGroup);

  /** Показана ли карта с робота (а не заглушка). */
  let mapShown = false;
  /** На материале картинка с робота: её можно показать снова, не заливая заново. */
  let mapLoaded = false;
  let disposed = false;
  let lastFrame: MapFrame | null = null;
  let pendingImageUrl: string | null = null;
  /** Отпечаток картинки, что лежит на полу, и той, что принята последней (декодируется или ждёт заливки). */
  let shownPrint: string | null = null;
  let requestedPrint: string | null = null;
  let mapGeomSize = { x: 0, z: 0 };
  const textureListeners = new Set<MapTextureListener>();
  /** Что сейчас лежит на полу: картинка с робота и её решётка. */
  let shownGrid: MapTextureGrid | null = null;

  function applyTransform(frame: MapFrame): boolean {
    const t = mapPlaneTransform(frame);
    if (!t) return false;
    mapGroup.rotation.y = t.groupYaw;
    mapMesh.position.set(t.planeX, MAP_Y, t.planeZ);
    if (t.sizeX !== mapGeomSize.x || t.sizeZ !== mapGeomSize.z) {
      mapMesh.geometry.dispose();
      mapMesh.geometry = new THREE.PlaneGeometry(t.sizeX, t.sizeZ);
      mapGeomSize = { x: t.sizeX, z: t.sizeZ };
    }
    return true;
  }

  function applyPng(png: Uint8Array, grid: MapTextureGrid): void {
    // Та же картинка, что уже на полу или на пути к нему: узел шлёт PNG заново раз в несколько секунд, и без
    // этой проверки неизменённая карта каждый раз декодировалась и заливалась целиком, с мипмапами (#5779).
    const print = pngFingerprint(png);
    if (print === requestedPrint) return;
    // Drop-oldest: пока предыдущий PNG декодируется, новый не начинаем.
    // Карта приходит раз в несколько секунд, очередь тут не нужна.
    if (pendingImageUrl !== null) return;
    requestedPrint = print;
    const blob = new Blob([png as BlobPart], { type: "image/png" });
    const url = URL.createObjectURL(blob);
    pendingImageUrl = url;
    const img = new Image();
    img.onload = () => {
      const tex = new THREE.Texture(img);
      tex.name = "floor-grid";
      tex.colorSpace = THREE.SRGBColorSpace;
      // Решётка — данные, а не фото: NearestFilter показывает клетки как
      // клетки, а не как размытое пятно на масштабе 5 см/клетку.
      tex.magFilter = THREE.NearestFilter;
      tex.minFilter = THREE.LinearMipmapLinearFilter;
      tex.generateMipmaps = true;
      // Карту у материала меняем в начале кадра, вместе с заливкой (#5539):
      // иначе кадр до заливки рисовался бы с пустой текстурой.
      requestTextureUpload(tex, img.width * img.height * 4, () => {
        if (disposed) {
          tex.dispose();
          return false;
        }
        // Меняется только картинка: шейдер у материала тот же, что с
        // заглушкой, пересобирать его не нужно (см. шапку модуля).
        mapTexture.dispose();
        mapTexture = tex;
        mapMaterial.map = tex;
        mapLoaded = true;
        shownPrint = print;
        shownGrid = grid;
        // Панель «КАРТА» берёт новую картинку в тот же миг: старая уже освобождена.
        for (const listener of textureListeners) listener(tex, grid);
        // Карту показываем, только если её есть куда класть: пока картинка декодировалась, мог прийти кадр без позы.
        const placed = lastFrame !== null && mapPlaneTransform(lastFrame) !== null;
        mapMaterial.visible = placed;
        mapShown = placed;
        return true;
      });
      URL.revokeObjectURL(url);
      pendingImageUrl = null;
    };
    img.onerror = () => {
      URL.revokeObjectURL(url);
      pendingImageUrl = null;
      // Картинка не декодировалась: тот же PNG со следующим кадром пробуем снова.
      if (requestedPrint === print) requestedPrint = shownPrint;
    };
    img.src = url;
  }

  function ingestMapPayload(payload: Uint8Array): boolean {
    const frame = parseMapFrame(payload);
    if (!frame) return false;
    lastFrame = frame;
    if (!applyTransform(frame)) {
      // Позы нет — карту показывать некуда.
      mapMaterial.visible = false;
      mapShown = false;
      return false;
    }
    // Поза есть: карта, что уже на GPU, снова на полу. Ждать ради этого следующий PNG нельзя — тот же PNG
    // теперь не заливается (#5779).
    if (mapLoaded) {
      mapMaterial.visible = true;
      mapShown = true;
    }
    if (frame.png) {
      applyPng(frame.png, {
        resolution: frame.resolution,
        width: frame.width,
        height: frame.height,
        originX: frame.originX,
        originY: frame.originY
      });
    }
    return true;
  }

  // ── Логотип ─────────────────────────────────────────────────────────
  // До загрузки эмблемы — та же прозрачная заглушка, что у карты.
  let logoTexture: THREE.Texture = transparentPixel();
  const logoMaterial = new THREE.MeshBasicMaterial({
    map: logoTexture,
    transparent: true,
    opacity: LOGO_OPACITY,
    // С depth-тестом: подиум и голо-проекторы закрывают эмблему, она не
    // просвечивает сквозь них (над плитами палубы она всё равно выше).
    depthTest: true,
    depthWrite: false,
    fog: false,
    toneMapped: false,
    side: THREE.DoubleSide,
    forceSinglePass: true
  });
  const logoMesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), logoMaterial);
  // Лицом вверх и «низом» к корме: читается, когда оператор развернулся назад.
  logoMesh.rotation.set(-Math.PI / 2, 0, Math.PI);
  logoMesh.position.set(0, LOGO_Y, LOGO_CENTER_Z);
  // После карты (renderOrder 5): карта аддитивная и depthWrite не пишет,
  // так что эмблема ложится на палубу, а не под подсветку карты.
  logoMesh.renderOrder = 6;
  object.add(logoMesh);

  async function loadLogo(url = "logo.svg"): Promise<boolean> {
    try {
      // SVG нельзя отдать в текстуру напрямую — растеризуем через canvas.
      // У logo.svg заданы width/height, поэтому <img> получает его
      // собственные размеры, и drawImage работает без хаков.
      const img = await loadImage(url);
      const aspect = img.height > 0 ? img.width / img.height : 1;
      const canvas = document.createElement("canvas");
      canvas.width = LOGO_RASTER_PX;
      canvas.height = Math.max(1, Math.round(LOGO_RASTER_PX / aspect));
      const ctx = canvas.getContext("2d");
      if (!ctx) return false;
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      ctx.drawImage(img, 0, 0, canvas.width, canvas.height);
      const tex = new THREE.CanvasTexture(canvas);
      tex.name = "floor-map";
      tex.colorSpace = THREE.SRGBColorSpace;
      tex.minFilter = THREE.LinearMipmapLinearFilter;
      tex.magFilter = THREE.LinearFilter;
      logoTexture.dispose();
      logoTexture = tex;
      logoMesh.geometry.dispose();
      logoMesh.geometry = new THREE.PlaneGeometry(LOGO_WIDTH_M, LOGO_WIDTH_M / aspect);
      // Шейдер тот же, что с заглушкой: меняется только картинка.
      logoMaterial.map = tex;
      // Заливка — в начале ближайшего кадра (#5539).
      markTextureDirty(tex);
      return true;
    } catch {
      // Логотип — декорация: мостик обязан подняться и без него.
      // eslint-disable-next-line no-console
      console.warn(`[floor_overlay] logo load failed: ${url}`);
      return false;
    }
  }

  function dispose(): void {
    disposed = true;
    // Текстура карты освобождается ниже: панель «КАРТА» перестаёт на неё ссылаться.
    for (const listener of textureListeners) listener(null, null);
    textureListeners.clear();
    mapMesh.geometry.dispose();
    mapMaterial.dispose();
    mapTexture.dispose();
    logoMesh.geometry.dispose();
    logoMaterial.dispose();
    logoTexture.dispose();
    if (pendingImageUrl) URL.revokeObjectURL(pendingImageUrl);
  }

  return {
    object,
    ingestMapPayload,
    lastMapFrame: () => lastFrame,
    isMapVisible: () => mapShown && mapMaterial.visible,
    setView: (view) => applyView(mapGroup, view),
    onMapTexture(listener) {
      textureListeners.add(listener);
      // Карта уже на полу — новый слушатель получает её сразу.
      if (mapLoaded && shownGrid) listener(mapTexture, shownGrid);
      return () => textureListeners.delete(listener);
    },
    loadLogo,
    dispose
  };
}

function loadImage(url: string): Promise<HTMLImageElement> {
  return new Promise((resolve, reject) => {
    const img = new Image();
    img.onload = () => resolve(img);
    img.onerror = () => reject(new Error(`image load failed: ${url}`));
    img.src = url;
  });
}
