// Кнопка-надпись на экране-стене: тёмная плашка с кантом, включённая — зелёная.
//
// Одна на «ГЛУБИНУ» с её «◂ 40 % ▸» (depth_overlay.ts, #5785) и «ГЛАЗАМИ РОБОТА» (robot_eyes.ts, #5796). Надпись
// рисуется, только когда сменилась; заливает её планировщик в начале кадра (#5539).

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";

/** Точек холста на метр кнопки: на 0,9 м — 384. */
const CANVAS_PX_PER_M = 384 / 0.9;
/** Уже этого холст не бывает: у «◂» и «▸» надпись должна остаться чёткой. */
const CANVAS_MIN_W_PX = 64;

export interface CanvasButton {
  mesh: THREE.Mesh;
  /** Надпись и горит ли кнопка. */
  draw(label: string, lit: boolean): void;
  dispose(): void;
}

export function createCanvasButton(width: number, height: number, name: string): CanvasButton {
  const canvas = document.createElement("canvas");
  canvas.width = Math.max(CANVAS_MIN_W_PX, Math.round(CANVAS_PX_PER_M * width));
  canvas.height = Math.round((canvas.width * height) / width);
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = name;
  texture.generateMipmaps = false;
  texture.minFilter = THREE.LinearFilter;
  texture.colorSpace = THREE.SRGBColorSpace;
  const geometry = new THREE.PlaneGeometry(width, height);
  const material = new THREE.MeshBasicMaterial({
    map: texture,
    transparent: true,
    depthWrite: false,
    toneMapped: false
  });
  const mesh = new THREE.Mesh(geometry, material);
  mesh.name = name;
  let drawn = "";

  function draw(label: string, lit: boolean): void {
    const key = `${label}|${lit}`;
    const ctx = canvas.getContext("2d");
    if (key === drawn || !ctx) return;
    drawn = key;
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = "rgba(11, 20, 28, 0.85)";
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.strokeStyle = lit ? "#39ff88" : "#7ee8c8";
    ctx.lineWidth = 4;
    ctx.strokeRect(2, 2, canvas.width - 4, canvas.height - 4);
    ctx.fillStyle = lit ? "#39ff88" : "#f4fffb";
    ctx.font = `bold ${Math.round(canvas.height * 0.5)}px monospace`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(label, canvas.width / 2, canvas.height / 2 + 1, canvas.width - 12);
    markTextureDirty(texture);
  }

  return {
    mesh,
    draw,
    dispose() {
      geometry.dispose();
      material.dispose();
      texture.dispose();
    }
  };
}
