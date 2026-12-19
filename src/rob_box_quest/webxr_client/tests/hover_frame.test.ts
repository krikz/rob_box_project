// Рамка наведения повторяет кнопку, как бы та ни была повёрнута (issue #5550).

import { describe, it, expect } from "vitest";
import * as THREE from "three";
import { createHoverFrame, planarTargetSize } from "../src/scene/hover_frame";
import { consolePose } from "../src/scene/console_layout";

/** Кнопка 0.30 × 0.08 м на панели в заданной позе. */
function buttonOn(panel: THREE.Group): THREE.Mesh {
  const button = new THREE.Mesh(new THREE.PlaneGeometry(0.3, 0.08), new THREE.MeshBasicMaterial());
  button.position.set(0.1, -0.2, 0.005);
  panel.add(button);
  panel.updateMatrixWorld(true);
  return button;
}

describe("planarTargetSize", () => {
  it("gives the button's own size on a console tilted to the eyes", () => {
    const pose = consolePose(38);
    const panel = new THREE.Group();
    panel.position.set(pose.position.x, pose.position.y, pose.position.z);
    panel.rotation.set(pose.pitchRad, pose.yawRad, 0, "YXZ");
    const size = new THREE.Vector2();
    expect(planarTargetSize(buttonOn(panel), size)).toBe(true);
    expect(size.x).toBeCloseTo(0.3, 6);
    expect(size.y).toBeCloseTo(0.08, 6);
  });

  it("gives the button's own size on a panel turned 80° (the world bbox gave a sliver)", () => {
    const panel = new THREE.Group();
    panel.rotation.y = (80 * Math.PI) / 180;
    const button = buttonOn(panel);
    const size = new THREE.Vector2();
    planarTargetSize(button, size);
    expect(size.x).toBeCloseTo(0.3, 6);
    // Для сравнения — то, чем рамку мерили раньше: мировой bbox вдоль оси X.
    const worldBox = new THREE.Box3().setFromObject(button, true).getSize(new THREE.Vector3());
    expect(worldBox.x).toBeLessThan(0.3 * 0.2);
  });

  it("follows the scale of a shrunk menu", () => {
    const menu = new THREE.Group();
    menu.scale.setScalar(0.44);
    const size = new THREE.Vector2();
    planarTargetSize(buttonOn(menu), size);
    expect(size.x).toBeCloseTo(0.3 * 0.44, 6);
    expect(size.y).toBeCloseTo(0.08 * 0.44, 6);
  });
});

describe("hover frame", () => {
  it("sits on the hovered button: same pose, slightly larger, a hair towards the operator", () => {
    const pose = consolePose(-38);
    const panel = new THREE.Group();
    panel.position.set(pose.position.x, pose.position.y, pose.position.z);
    panel.rotation.set(pose.pitchRad, pose.yawRad, 0, "YXZ");
    const button = buttonOn(panel);
    const frame = createHoverFrame();
    expect(frame.object.visible).toBe(false);

    frame.place(button);
    expect(frame.object.visible).toBe(true);
    expect(frame.object.scale.x).toBeCloseTo(0.3 * 1.04 + 0.012, 6);
    expect(frame.object.scale.y).toBeCloseTo(0.08 * 1.04 + 0.012, 6);
    const buttonWorld = button.getWorldPosition(new THREE.Vector3());
    expect(frame.object.position.distanceTo(buttonWorld)).toBeCloseTo(0.004, 6);
    const buttonQuaternion = button.getWorldQuaternion(new THREE.Quaternion());
    expect(frame.object.quaternion.angleTo(buttonQuaternion)).toBeCloseTo(0, 6);

    frame.place(null);
    expect(frame.object.visible).toBe(false);
    frame.dispose();
  });

  it("hides on a target without size", () => {
    const frame = createHoverFrame();
    frame.place(new THREE.Group());
    expect(frame.object.visible).toBe(false);
    frame.dispose();
  });
});
