import assert from "node:assert/strict";
import test from "node:test";
import { JSDOM } from "jsdom";
import * as THREE from "three";

import { jointEulerDegrees, parseJointDefs } from "../src/panels/jointStates.ts";

const URDF = [
  '<robot name="test">',
  '  <link name="base"/><link name="link1"/><link name="link2"/><link name="link3"/><link name="grip"/>',
  '  <joint name="base_fixed" type="fixed"><parent link="base"/><child link="link1"/></joint>',
  '  <joint name="joint1" type="revolute"><parent link="link1"/><child link="link2"/><axis xyz="0 0 1"/></joint>',
  '  <joint name="joint2" type="continuous"><parent link="link2"/><child link="link3"/><axis xyz="0 2 0"/></joint>',
  '  <joint name="gripper" type="prismatic"><parent link="link3"/><child link="grip"/><axis xyz="0 0 1"/></joint>',
  "</robot>",
].join("\n");

test("解析 URDF：只保留可动关节、子连杆与归一化轴，忽略 fixed", () => {
  const dom = new JSDOM("");
  const previous = globalThis.DOMParser;
  globalThis.DOMParser = dom.window.DOMParser;
  try {
    const joints = parseJointDefs(URDF);
    assert.deepEqual([...joints.keys()], ["joint1", "joint2", "gripper"]);
    assert.equal(joints.get("joint1").child, "link2");
    assert.equal(joints.get("joint1").type, "revolute");
    assert.deepEqual(joints.get("joint1").axis.toArray(), [0, 0, 1]);
    // 轴 (0,2,0) 归一化，避免转角被放大。
    assert.deepEqual(joints.get("joint2").axis.toArray(), [0, 1, 0]);
    assert.equal(joints.get("gripper").type, "prismatic");
    assert.equal(parseJointDefs("<robot></robot>").size, 0);
  } finally {
    globalThis.DOMParser = previous;
    dom.window.close();
  }
});

test("关节角转 XYZ 欧拉角：绕三轴 90° 与零位", () => {
  const close = (actual, expected) => {
    actual.forEach((value, index) => {
      assert.ok(Math.abs(value - expected[index]) < 1e-9, `${value} != ${expected[index]}`);
    });
  };
  close(jointEulerDegrees(new THREE.Vector3(0, 0, 1), Math.PI / 2), [0, 0, 90]);
  close(jointEulerDegrees(new THREE.Vector3(0, 1, 0), Math.PI / 2), [0, 90, 0]);
  close(jointEulerDegrees(new THREE.Vector3(1, 0, 0), Math.PI / 2), [90, 0, 0]);
  close(jointEulerDegrees(new THREE.Vector3(0, 0, 1), 0), [0, 0, 0]);
  close(jointEulerDegrees(new THREE.Vector3(0, 0, 1), -Math.PI / 2), [0, 0, -90]);
  // 四元数转欧拉角存在 ±180° 等价表示；这里核对旋转矩阵本身。
  const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI);
  const e = jointEulerDegrees(new THREE.Vector3(1, 0, 0), Math.PI);
  const rebuilt = new THREE.Quaternion().setFromEuler(
    new THREE.Euler(
      (e[0] * Math.PI) / 180,
      (e[1] * Math.PI) / 180,
      (e[2] * Math.PI) / 180,
    ),
  );
  assert.ok(Math.abs(rebuilt.angleTo(q)) < 1e-9);
});
