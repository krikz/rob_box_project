import * as THREE from "three";
import { TARS_PANEL_SIZE } from "./tars_wing_geometry";
import { markTextureDirty } from "./texture_uploads";
import { liftOverFloor } from "./wing_render_order";

export interface WingButton {
  id: string;
  label: string;
  active?: boolean;
  disabled?: boolean;
}

/** Плоские клавиши вне видеополя. Зазор у шарнира оставляет свободным ряд аварийных кнопок. */
export function createWingStrip(wing: THREE.Object3D, side: "left" | "right", items: WingButton[]) {
  const root = new THREE.Group();
  root.position.copy(wing.position);
  root.rotation.copy(wing.rotation);
  const gap = 0.035;
  const span = TARS_PANEL_SIZE.width - (side === "right" ? 0.78 : 1.65);
  const width = (span - gap * (items.length - 1)) / items.length;
  const height = 0.28;
  const x = side === "right" ? TARS_PANEL_SIZE.width / 2 - span : -TARS_PANEL_SIZE.width / 2;
  const buttons = items.map(({ id }, index) => {
    const canvas = document.createElement("canvas");
    canvas.height = 112;
    canvas.width = Math.round(canvas.height * width / height);
    const texture = new THREE.CanvasTexture(canvas);
    texture.name = id;
    texture.colorSpace = THREE.SRGBColorSpace;
    const mesh = new THREE.Mesh(
      new THREE.PlaneGeometry(width, height),
      new THREE.MeshBasicMaterial({ map: texture, depthWrite: false })
    );
    mesh.name = id;
    mesh.position.set(x + width / 2 + index * (width + gap), TARS_PANEL_SIZE.height / 2 + height / 2 + gap, 0.04);
    root.add(mesh);
    let last = "";
    function paint({ label, active, disabled }: WingButton) {
      const key = [label, active, disabled].join("|");
      if (key === last) return;
      last = key;
      const ctx = canvas.getContext("2d");
      if (!ctx) return;
      const w = canvas.width;
      const accent = active ? "#ffc56c" : disabled ? "#3d535e" : "#7bcace";
      ctx.fillStyle = active ? "#392a1b" : "#07191f";
      ctx.fillRect(0, 0, w, 112);
      ctx.strokeStyle = accent;
      ctx.lineWidth = 3;
      ctx.strokeRect(2, 2, w - 4, 108);
      ctx.fillStyle = accent;
      if (active) ctx.fillRect(0, 100, w, 12);
      ctx.fillStyle = disabled ? "#799198" : active ? "#ffe0a6" : "#d4f5ff";
      ctx.textAlign = "center";
      // Пять вкладок над крылом (#6158) — уже четырёх: длинную подпись («НАБЛЮДЕНИЕ») уменьшаем шрифтом, а не сплющиваем.
      ctx.font = "bold 54px Arial, sans-serif";
      const fit = Math.max(36, Math.min(54, Math.floor((54 * (w - 32)) / Math.max(1, ctx.measureText(label).width))));
      if (fit < 54) ctx.font = `bold ${fit}px Arial, sans-serif`;
      ctx.fillText(label, w / 2, 73, w - 32);
      markTextureDirty(texture);
    }
    function dispose() {
      texture.dispose();
      mesh.geometry.dispose();
      mesh.material.dispose();
    }
    paint(items[index]);
    return { id, object: mesh, paint, dispose };
  });
  liftOverFloor(root);
  return {
    root, buttons,
    dispose() {
      root.removeFromParent();
      for (const b of buttons) b.dispose();
    }
  };
}
