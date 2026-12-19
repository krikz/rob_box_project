import * as THREE from "three";
import { createWingStrip, type WingButton } from "./wing_strip";
import { TARS_PANEL_SIZE } from "./tars_wing_geometry";

export interface RoomControls {
  room(): 0 | 1 | null;
  switchRoom(index: 0 | 1): void;
  music(): string;
  toggleMusic(): void;
}

/** Проекция тессеракта. Два вложенных куба соединены по соответствующим вершинам. */
function tesseract() {
  const edges: THREE.Vector3[] = [];
  const corners = Array.from({ length: 16 }, (_, bits) => {
    const radius = bits & 8 ? 0.115 : 0.055;
    return new THREE.Vector3(bits & 1 ? 1 : -1, bits & 2 ? 1 : -1, bits & 4 ? 1 : -1).multiplyScalar(radius);
  });
  corners.forEach((corner, bits) => {
    for (const axis of [1, 2, 4, 8]) if (!(bits & axis)) edges.push(corner, corners[bits | axis]);
  });
  const cube = new THREE.LineSegments(
    new THREE.BufferGeometry().setFromPoints(edges),
    new THREE.LineBasicMaterial({ color: 0x80e8ec })
  );
  cube.name = "tesseract";
  cube.position.set(-TARS_PANEL_SIZE.width / 2 - 0.27, TARS_PANEL_SIZE.height / 2 + 0.18, 0.07);
  cube.rotation.set(0.39, -0.5, 0.08);
  return cube;
}

export function createRoomDock(wing: THREE.Object3D, controls: RoomControls) {
  const items: WingButton[] = controls.room() === null
    ? [{ id: "room:live", label: "РОБОТ", active: true }]
    : [{ id: "room:0", label: "SIM 01" }, { id: "room:1", label: "SIM 02" }];
  const sound = { id: "room:music", label: "МУЗЫКА" };
  items.push(sound);
  const strip = createWingStrip(wing, "left", items);
  const cube = tesseract();
  strip.root.add(cube);
  let current: number | null | undefined;
  let music = "";
  let start = 0;
  let from = cube.rotation.y;
  let target = from;
  function tick(now: number) {
    const index = controls.room();
    const label = controls.music();
    if (index !== current || label !== music) {
      if (current !== undefined && current !== index) {
        start = now;
        from = cube.rotation.y;
        target = index ? 1.15 : -0.5;
      }
      current = index;
      music = label;
      strip.buttons.forEach((button, i) => button.paint(button.id === sound.id
        ? { ...sound, label, active: label !== sound.label }
        : { ...items[i], active: index === null || i === index }));
      cube.material.color.setHex(index === 1 ? 0xffc56c : 0x80e8ec);
    }
    const progress = Math.min(1, (now - start) / 550);
    cube.rotation.y = target + (from - target) * (1 - progress) ** 3;
  }
  return {
    ...strip, tick,
    select(id: string) {
      if (id === sound.id) controls.toggleMusic();
      else if (id === "room:0" || id === "room:1") controls.switchRoom(id === "room:0" ? 0 : 1);
      else return false;
      return true;
    },
    dispose() {
      cube.geometry.dispose();
      cube.material.dispose();
      strip.dispose();
    }
  };
}
