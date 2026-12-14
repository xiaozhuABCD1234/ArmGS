import * as THREE from "three";

import type {
  AnyRendererSubscription,
  IRenderer,
} from "@lichtblick/suite-base/panels/ThreeDeeRender/IRenderer";
import {
  SceneExtension,
  type PartialMessageEvent,
} from "@lichtblick/suite-base/panels/ThreeDeeRender/SceneExtension";

/**
 * 让 3D 里的 URDF 机械臂跟随 /joint_states 运动。
 *
 * Lichtblick v1.32.0 的 Urdfs 渲染器只把 joint_states 显示在设置面板里，
 * 不会把关节角写回变换树（#handleJointState 只更新 #jointStates map），
 * 所以 3D 中的机械臂一直停在 URDF 初始姿态。这里通过 SceneExtension 订阅
 * 机器人描述与关节状态，按 URDF 的 axis/type 计算每个关节的轴角，写入对应
 * frame 的 offsetEulerDegrees/offsetPosition（与 Urdfs 手动关节调节使用同一
 * 变换机制），无需修改 Lichtblick 子模块。
 */

type StringMessage = { data?: string };
type JointStateMessage = { name?: string[]; position?: number[] };

export type JointDef = {
  name: string;
  child: string;
  type: "revolute" | "continuous" | "prismatic";
  axis: THREE.Vector3;
};

const URDF_TOPIC = "/robot_description";
const JOINT_SCHEMA = "sensor_msgs/JointState";
const JOINT_TYPES = new Set(["revolute", "continuous", "prismatic"]);

/** 解析 URDF 中可动的关节（fixed 忽略），供关节状态驱动 3D 变换使用。 */
export function parseJointDefs(urdf: string): Map<string, JointDef> {
  const doc = new DOMParser().parseFromString(urdf, "application/xml");
  const joints = new Map<string, JointDef>();
  for (const element of Array.from(doc.querySelectorAll("joint"))) {
    const type = element.getAttribute("type") ?? "fixed";
    if (!JOINT_TYPES.has(type)) {
      continue;
    }
    const name = element.getAttribute("name");
    const child = element.querySelector("child")?.getAttribute("link");
    if (name == undefined || name === "" || child == undefined || child === "") {
      continue;
    }
    const xyz = (element.querySelector("axis")?.getAttribute("xyz") ?? "0 0 1")
      .trim()
      .split(/\s+/)
      .map(Number);
    const axis = new THREE.Vector3(xyz[0] ?? 0, xyz[1] ?? 0, xyz[2] ?? 1);
    if (axis.lengthSq() === 0 || !xyz.every(Number.isFinite)) {
      axis.set(0, 0, 1);
    }
    axis.normalize();
    joints.set(name, { name, child, type: type as JointDef["type"], axis });
  }
  return joints;
}

/**
 * 把绕关节轴的弧度转角转成 frame.offsetEulerDegrees（XYZ 欧拉角，度）。
 * 与 Urdfs 手动关节处理保持一致：q = q_origin * R_axis(angle)。
 */
export function jointEulerDegrees(
  axis: THREE.Vector3,
  positionRad: number,
): [number, number, number] {
  const quaternion = new THREE.Quaternion().setFromAxisAngle(axis, positionRad);
  const euler = new THREE.Euler().setFromQuaternion(quaternion);
  return [
    euler.x * THREE.MathUtils.RAD2DEG,
    euler.y * THREE.MathUtils.RAD2DEG,
    euler.z * THREE.MathUtils.RAD2DEG,
  ];
}

export class JointStateAnimator extends SceneExtension {
  public static extensionId = "armgs.JointStates";

  #joints = new Map<string, JointDef>();
  #lastStates: Array<{ name: string; position: number }> = [];

  public constructor(renderer: IRenderer) {
    super(JointStateAnimator.extensionId, renderer);
  }

  public override getSubscriptions(): readonly AnyRendererSubscription[] {
    return [
      {
        type: "topic",
        topicName: URDF_TOPIC,
        subscription: {
          shouldSubscribe: () => true,
          handler: this.#handleRobotDescription,
        },
      },
      {
        type: "schema",
        schemaNames: new Set([JOINT_SCHEMA]),
        subscription: {
          shouldSubscribe: () => true,
          handler: this.#handleJointState,
        },
      },
    ];
  }

  public override removeAllRenderables(): void {
    super.removeAllRenderables();
    this.#joints.clear();
    this.#lastStates = [];
  }

  #handleRobotDescription = (event: PartialMessageEvent<StringMessage>): void => {
    const text = event.message.data;
    if (typeof text !== "string" || text === "") {
      return;
    }
    try {
      this.#joints = parseJointDefs(text);
      // 关节状态通常比机器人描述先到；描述就绪后立即回放最近一帧。
      this.#apply(this.#lastStates);
    } catch {
      // 非法 URDF 仍由内置 Urdfs 报错；这里不重复抛异常。
    }
  };

  #handleJointState = (event: PartialMessageEvent<JointStateMessage>): void => {
    const names = event.message.name ?? [];
    const positions = event.message.position ?? [];
    const states: Array<{ name: string; position: number }> = [];
    for (let index = 0; index < names.length; index++) {
      const name = names[index];
      const position = positions[index];
      if (typeof name === "string" && typeof position === "number" && Number.isFinite(position)) {
        states.push({ name, position });
      }
    }
    this.#lastStates = states;
    this.#apply(states);
  };

  #apply(states: ReadonlyArray<{ name: string; position: number }>): void {
    for (const { name, position } of states) {
      const def = this.#joints.get(name);
      if (def == undefined) {
        continue;
      }
      const frame = this.renderer.transformTree.getOrCreateFrame(def.child);
      if (def.type === "prismatic") {
        frame.offsetPosition = [
          def.axis.x * position,
          def.axis.y * position,
          def.axis.z * position,
        ];
      } else {
        frame.offsetEulerDegrees = jointEulerDegrees(def.axis, position);
      }
    }
  }
}
