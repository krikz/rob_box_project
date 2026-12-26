// Слои плана этажа из четырёхугольников (issue #5766): у слоя один материал и одна геометрия, меняются только вершины.
//
// Материал у всех слоёв без текстуры одного варианта: новой программы шейдера слой не заводит (issue #5579).

import * as THREE from "three";
import { clipToPanel, type PanelPoint, type PanelSize } from "../nav/map_panel_view";

export function planMaterial(color: number, opacity = 1): THREE.MeshBasicMaterial {
  return new THREE.MeshBasicMaterial({
    color,
    transparent: true,
    opacity,
    depthTest: true,
    depthWrite: false,
    fog: false,
    toneMapped: false
  });
}

/** Геометрия из четырёхугольников: по четыре вершины, с UV или без. */
export function quadGeometry(quads: number, withUv: boolean): THREE.BufferGeometry {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(quads * 12), 3));
  if (withUv) geometry.setAttribute("uv", new THREE.BufferAttribute(new Float32Array(quads * 8), 2));
  const indices = new Uint16Array(quads * 6);
  for (let q = 0; q < quads; q += 1) indices.set([q * 4, q * 4 + 1, q * 4 + 2, q * 4, q * 4 + 2, q * 4 + 3], q * 6);
  geometry.setIndex(new THREE.BufferAttribute(indices, 1));
  geometry.setDrawRange(0, 0);
  return geometry;
}

export function setQuad(geometry: THREE.BufferGeometry, index: number, corners: readonly number[]): void {
  (geometry.attributes.position.array as Float32Array).set(corners, index * 12);
}

/**
 * Отрезок лентой, обрезанный краями области карты (clipToPanel). `false` — отрезок без длины или целиком за краем:
 * четырёхугольник `index` свободен.
 */
export function setRibbon(
  geometry: THREE.BufferGeometry,
  index: number,
  area: PanelSize,
  start: PanelPoint,
  end: PanelPoint,
  halfWidth: number
): boolean {
  const piece = clipToPanel(area, start, end);
  if (!piece) return false;
  const [from, to] = piece;
  const length = Math.hypot(to.u - from.u, to.v - from.v);
  if (length < 1e-9) return false;
  const nu = (-(to.v - from.v) / length) * halfWidth;
  const nv = ((to.u - from.u) / length) * halfWidth;
  setQuad(geometry, index, [
    from.u + nu, from.v + nv, 0,
    from.u - nu, from.v - nv, 0,
    to.u - nu, to.v - nv, 0,
    to.u + nu, to.v + nv, 0
  ]);
  return true;
}

/** Показать первые `quads` четырёхугольников слоя — только они уходят на GPU; ни одного — слой скрыт. */
export function showQuads(mesh: THREE.Mesh, quads: number): void {
  mesh.visible = quads > 0;
  mesh.geometry.setDrawRange(0, quads * 6);
  if (quads === 0) return;
  const vertices = mesh.geometry.attributes.position as THREE.BufferAttribute;
  vertices.clearUpdateRanges();
  vertices.addUpdateRange(0, quads * 12);
  vertices.needsUpdate = true;
}
