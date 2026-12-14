import { useEffect, useMemo, useRef, useState, type FormEvent } from "react";

import { requestPanel, takePendingTarget, type PendingTarget } from "../../app/targetBridge";
import {
  CAMERA_REFRESH_MS,
  CONNECT_ERROR_MESSAGE,
  DEFAULT_PLAN_PARAMS,
  MODE_LABELS,
  POLL_INTERVAL_MS,
  adoptEffectivePlanParams,
  autoStartFeedback,
  cacheBustedUrl,
  deriveApiBase,
  errorMessage,
  formatAngleDeg,
  formatMeters,
  formatParamNumber,
  formatResidualDeg,
  formatResidualMm,
  formsEqual,
  normalizePlanParams,
  paramsEqual,
  parsePlanForm,
  planFeedback,
  planParamsToForm,
  resolveAssetUrl,
  sendCommand,
  type CaptureView,
  type PlanForm,
  type PlanParams,
  type SimCommand,
  type SimMode,
  type SimpleCommandName,
} from "./api";
import { SIM_CSS } from "./simStyles";
import { useSimState } from "./useSimState";

const JOG_JOINT_COUNT = 6;

export type SimPanelProps = {
  config?: Record<string, unknown>;
  saveConfig?: (config: Record<string, unknown>) => void;
};

type Feedback = { kind: "ok" | "error"; text: string };
type PendingCommand = SimCommand["cmd"];
type AlertTone = "error" | "ok" | "info";

/**
 * 控制面板：轮询 /api/state、显示实时相机与已拍视角（仿真与真机后端共用），
 * 并通过 /api/command 规划轨迹、控制自动采集与手动摆位。
 */
export function SimPanel({ config, saveConfig }: SimPanelProps): React.JSX.Element {
  const apiBase = useMemo(() => deriveApiBase(), []);
  const { state, connection, pollError, refresh } = useSimState(apiBase);

  const configRef = useRef<Record<string, unknown>>(config ?? {});
  configRef.current = config ?? {};

  const savedParams = useMemo(() => normalizePlanParams(configRef.current.planParams), []);
  const [form, setForm] = useState<PlanForm>(() =>
    planParamsToForm(savedParams ?? DEFAULT_PLAN_PARAMS),
  );
  // 用户改过表单或本地保存过参数时，不让轮询结果覆盖输入；直到规划结果与表单一致。
  const [dirty, setDirty] = useState(savedParams != undefined);
  const plannedRef = useRef<PlanParams | undefined>(undefined);

  const [busy, setBusy] = useState<PendingCommand | undefined>(undefined);
  const [feedback, setFeedback] = useState<Feedback | undefined>(undefined);
  // 由「扫描目标」点选并带入的目标；等状态在线且空闲时自动合并到当前规划参数。
  const [pendingTarget, setPendingTarget] = useState<PendingTarget | undefined>(() =>
    takePendingTarget(),
  );
  const [jogForm, setJogForm] = useState<string[]>(() =>
    Array.from({ length: JOG_JOINT_COUNT }, () => "0"),
  );
  const [jogDirty, setJogDirty] = useState(false);

  // 服务端当前轨迹参数是默认数据源；规划成功后用 plannedRef 判断何时解除 dirty。
  useEffect(() => {
    const serverParams = state?.plan.params;
    if (!dirty) {
      // 表单已与后端一致，清除「刚规划完」标记；否则用户后续编辑表单时，
      // dirty 变化会让该标记误判为规划结果而把输入覆盖回服务端参数。
      plannedRef.current = undefined;
    }
    if (serverParams == undefined) {
      return;
    }
    if (dirty) {
      if (plannedRef.current != undefined && paramsEqual(plannedRef.current, serverParams)) {
        plannedRef.current = undefined;
        setDirty(false);
      }
      return;
    }
    setForm((previous) => {
      const next = planParamsToForm(serverParams);
      return formsEqual(previous, next) ? previous : next;
    });
  }, [state?.plan.params, dirty]);

  // 手动摆位输入在未编辑时跟随实际关节角，便于观察运动结果。
  useEffect(() => {
    if (jogDirty) {
      return;
    }
    const joints = state?.robot?.joints_rad;
    if (joints == undefined || joints.length === 0) {
      return;
    }
    setJogForm((previous) => {
      let changed = false;
      const next = Array.from({ length: JOG_JOINT_COUNT }, (_, index) => {
        const value = joints[index];
        if (value == undefined || !Number.isFinite(value)) {
          return previous[index] ?? "0";
        }
        const text = formatParamNumber(value);
        if (text !== previous[index]) {
          changed = true;
        }
        return text;
      });
      return changed ? next : previous;
    });
  }, [state?.robot?.joints_rad, jogDirty]);

  const mode: SimMode = state?.sim.mode ?? "unknown";
  const sim = state?.sim;
  const plan = state?.plan;
  const capture = state?.capture;
  const robot = state?.robot;
  const online = connection === "online";
  const active = busy != undefined;

  const progress = sim?.progress ?? { waypoint: 0, waypoints: 0, capture: 0, captures: 0 };
  const totalWaypoints =
    progress.waypoints > 0 ? progress.waypoints : (plan?.waypoint_count ?? 0);
  const totalCaptures =
    progress.captures > 0
      ? progress.captures
      : capture != undefined && capture.total > 0
        ? capture.total
        : (plan?.capture_count ?? 0);
  const capturedCount = Math.max(progress.capture, capture?.captured ?? 0);
  const waypointValue = Math.min(Math.max(progress.waypoint, 0), totalWaypoints);
  const captureValue = Math.min(Math.max(capturedCount, 0), totalCaptures);
  const views = capture?.views ?? [];
  const datasetDir = capture?.dataset_dir ?? "";
  const datasetTotal = capture != undefined && capture.total > 0 ? capture.total : totalCaptures;
  const savedCount = capture?.captured ?? capturedCount;
  const camera = state?.camera ?? { width: 848, height: 530, url: "/api/camera.jpg" };
  const robotJoints = robot?.joints_rad;
  const transformsUrl = `${apiBase}/api/dataset/transforms.json`;

  const idleLike = mode === "idle" || mode === "done" || mode === "error";
  const canPlan = online && !active && idleLike;
  const canStart = online && !active && idleLike;
  const canPause = online && !active && mode === "running";
  const canResume = online && !active && mode === "paused";
  const canStop = online && !active && (mode === "running" || mode === "paused");
  const canHome = online && !active && idleLike;
  const canReset = online && !active && idleLike;
  const canJog = online && !active && mode === "idle";

  const badgeLabel =
    state != undefined ? MODE_LABELS[mode] : connection === "offline" ? "离线" : "连接中";
  const stageText =
    sim?.stage !== undefined && sim.stage !== ""
      ? sim.stage
      : connection === "connecting"
        ? "正在连接控制后端…"
        : connection === "offline"
          ? "等待控制后端恢复"
          : "等待控制状态";

  const planChip: { label: string; tone: "ok" | "warn" | "err" | "muted" } =
    !online || plan == undefined
      ? { label: "等待规划", tone: "muted" }
      : !plan.valid
        ? { label: plan.error !== "" ? "规划无效" : "未规划", tone: plan.error !== "" ? "err" : "muted" }
        : !plan.reachable
          ? { label: "轨迹不可达", tone: "err" }
          : { label: "轨迹可达", tone: "ok" };
  const planSummary =
    plan == undefined
      ? "连接后显示当前轨迹"
      : plan.valid && plan.reachable
        ? `计划拍摄 ${plan.capture_count} 张 · 航点 ${plan.waypoint_count} 个`
        : plan.error !== ""
          ? plan.error
          : plan.valid
            ? "部分视角不可达"
            : "尚未规划，可直接开始或先规划";

  const controlsHint = active
    ? "命令执行中…"
    : !online
      ? connection === "connecting"
        ? "正在连接…"
        : "离线，命令不可用"
      : mode === "running"
        ? "采集进行中"
        : mode === "paused"
          ? "已暂停，可继续或停止"
          : mode === "planning"
            ? "规划中"
            : mode === "homing"
              ? "回零中"
              : mode === "done"
                ? "采集完成"
                : mode === "error"
                  ? "出现错误，可复位后重试"
                  : "空闲，可开始采集";

  const alerts: Array<{ key: string; tone: AlertTone; text: string }> = [];
  if (connection === "offline") {
    alerts.push({
      key: "offline",
      tone: "error",
      text:
        pollError === CONNECT_ERROR_MESSAGE || pollError === ""
          ? `无法连接控制后端 ${apiBase}，正在重试…`
          : `${pollError}（${apiBase}），正在重试…`,
    });
  }
  if (sim?.error !== undefined && sim.error !== "") {
    alerts.push({ key: "sim-error", tone: "error", text: `控制错误：${sim.error}` });
  }
  if (plan?.error !== undefined && plan.error !== "" && plan.error !== sim?.error) {
    alerts.push({ key: "plan-error", tone: "error", text: `规划：${plan.error}` });
  }
  if (feedback != undefined) {
    alerts.push({
      key: "feedback",
      tone: feedback.kind === "ok" ? "ok" : "error",
      text: feedback.text,
    });
  }
  const uniqueAlerts = alerts.filter(
    (item, index) => alerts.findIndex((other) => other.text === item.text) === index,
  );

  function saveParams(params: PlanParams): void {
    saveConfig?.({ ...configRef.current, planParams: params });
  }

  function touchForm(): void {
    setDirty(true);
    setFeedback((current) => (current?.kind === "error" ? undefined : current));
  }

  function updateField(
    key: "centerX" | "centerY" | "centerZ" | "radius" | "count" | "start" | "sweep" | "roll",
    value: string,
  ): void {
    setForm((previous) => ({ ...previous, [key]: value }));
    touchForm();
  }

  function updateElevation(index: number, value: string): void {
    setForm((previous) => ({
      ...previous,
      elevations: previous.elevations.map((item, i) => (i === index ? value : item)),
    }));
    touchForm();
  }

  function addElevation(): void {
    setForm((previous) => {
      const lastText = previous.elevations[previous.elevations.length - 1];
      const last = lastText != undefined ? Number(lastText) : Number.NaN;
      const nextValue = Number.isFinite(last)
        ? String(Math.min(90, Math.round((last + 15) * 10) / 10))
        : "30";
      return { ...previous, elevations: [...previous.elevations, nextValue] };
    });
    touchForm();
  }

  function removeElevation(index: number): void {
    setForm((previous) =>
      previous.elevations.length <= 1
        ? previous
        : { ...previous, elevations: previous.elevations.filter((_, i) => i !== index) },
    );
    touchForm();
  }

  function updateJog(index: number, value: string): void {
    setJogForm((previous) => previous.map((item, i) => (i === index ? value : item)));
    setJogDirty(true);
    setFeedback((current) => (current?.kind === "error" ? undefined : current));
  }

  function resetJogToCurrent(): void {
    setJogForm(
      Array.from({ length: JOG_JOINT_COUNT }, (_, index) => {
        const value = robot?.joints_rad?.[index];
        return value != undefined && Number.isFinite(value) ? formatParamNumber(value) : "0";
      }),
    );
    setJogDirty(false);
  }

  async function runPlan(params: PlanParams, autoStart: boolean): Promise<void> {
    setBusy(autoStart ? "start" : "plan");
    setFeedback(undefined);
    try {
      const result = await sendCommand(apiBase, { cmd: "plan", params });
      if (!result.ok) {
        setFeedback({
          kind: "error",
          text: `规划失败：${result.error || result.message || "未知错误"}`,
        });
        return;
      }
      const next = await refresh();
      if (next == undefined) {
        saveParams(params);
        if (autoStart) {
          setFeedback({ kind: "error", text: "已发送规划，但无法获取控制状态，未开始采集" });
          return;
        }
        setFeedback({ kind: "ok", text: result.message || "规划请求已发送" });
        return;
      }
      // 后端可能因半径/仰角不可达而自动回退；只要 /api/state 给出有效 plan.params，
      // 就以生效参数同步表单、plannedRef 与配置，避免表单仍显示请求值，
      // 导致「开始执行」按旧参数重新规划。
      const adopted = adoptEffectivePlanParams(params, next.plan);
      const effective = adopted.params;
      if (adopted.adopted) {
        plannedRef.current = effective;
        setForm(planParamsToForm(effective));
        saveParams(effective);
        setDirty(false);
      }
      if (!next.plan.valid || !next.plan.reachable) {
        if (!adopted.adopted) {
          saveParams(params);
        }
        setFeedback({ kind: "error", text: next.plan.error || "规划完成，但轨迹不可达" });
        return;
      }
      if (!adopted.adopted) {
        // 服务端未返回 plan.params 时保持旧行为：记录请求参数，不主动解除 dirty。
        plannedRef.current = params;
        saveParams(params);
      }
      if (!autoStart) {
        setFeedback({ kind: "ok", text: planFeedback(result.message, adopted.adjusted) });
        return;
      }
      const startResult = await sendCommand(apiBase, { cmd: "start" });
      if (!startResult.ok) {
        setFeedback({
          kind: "error",
          text: `开始失败：${startResult.error || startResult.message || "未知错误"}`,
        });
        await refresh();
        return;
      }
      setFeedback({
        kind: "ok",
        text: autoStartFeedback(startResult.message, result.message, adopted.adjusted),
      });
      await refresh();
    } catch (error) {
      setFeedback({ kind: "error", text: `规划/开始失败：${errorMessage(error)}` });
    } finally {
      setBusy(undefined);
    }
  }

  async function runSimple(cmd: SimpleCommandName, fallback: string): Promise<void> {
    setBusy(cmd);
    setFeedback(undefined);
    try {
      const command: SimCommand = { cmd };
      const result = await sendCommand(apiBase, command);
      if (!result.ok) {
        setFeedback({ kind: "error", text: result.error || result.message || `${fallback}失败` });
        return;
      }
      if (cmd === "home" || cmd === "reset") {
        // 回零/复位的进行中与完成状态由 state.stage/message 展示；不保留
        // “回零中”这类瞬时提示，避免完成后仍显示为正在回零。
        setFeedback(undefined);
      } else {
        setFeedback({ kind: "ok", text: result.message || fallback });
      }
      await refresh();
    } catch (error) {
      setFeedback({ kind: "error", text: errorMessage(error) });
    } finally {
      setBusy(undefined);
    }
  }

  // 点选目标带入后：保留当前半径/层数/扫掠等参数，只替换目标中心并立即规划，
  // 让「选点 → 轨迹 → 3D 机械臂运动」不需要手工抄坐标。
  useEffect(() => {
    if (
      pendingTarget == undefined ||
      !online ||
      state == undefined ||
      busy != undefined ||
      !idleLike
    ) {
      return;
    }
    const base = state.plan.params ?? DEFAULT_PLAN_PARAMS;
    const next: PlanParams = { ...base, center_m: pendingTarget.center_m };
    setPendingTarget(undefined);
    setForm(planParamsToForm(next));
    setDirty(true);
    plannedRef.current = next;
    setFeedback({
      kind: "ok",
      text: `已带入点选目标（${next.center_m.map((value) => value.toFixed(3)).join(", ")} m），正在按当前轨迹参数规划…`,
    });
    void runPlan(next, false);
    // runPlan 为组件内函数，不需要作为依赖；状态变化会由 pendingTarget 清空而终止。
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [pendingTarget, online, state, busy, idleLike]);

  function handlePlanSubmit(event: FormEvent<HTMLFormElement>): void {
    event.preventDefault();
    if (busy != undefined) {
      return;
    }
    if (!online) {
      setFeedback({ kind: "error", text: `未连接控制后端（${apiBase}），无法规划` });
      return;
    }
    if (!canPlan) {
      setFeedback({ kind: "error", text: `当前状态为「${MODE_LABELS[mode]}」，暂不可规划` });
      return;
    }
    const parsed = parsePlanForm(form);
    if (parsed.params == undefined) {
      setFeedback({ kind: "error", text: `参数有误：${parsed.errors.join("；")}` });
      return;
    }
    void runPlan(parsed.params, false);
  }

  function handleStart(): void {
    if (!canStart) {
      return;
    }
    const parsed = parsePlanForm(form);
    if (parsed.params == undefined) {
      setFeedback({ kind: "error", text: `参数有误：${parsed.errors.join("；")}` });
      return;
    }
    const params = parsed.params;
    const currentPlan = state?.plan;
    if (
      currentPlan?.valid === true &&
      currentPlan.reachable &&
      paramsEqual(params, currentPlan.params)
    ) {
      saveParams(params);
      void runSimple("start", "已开始自动采集");
      return;
    }
    // 表单与后端当前轨迹不一致（或尚未规划）时先规划再开始，避免开始的是旧参数。
    void runPlan(params, true);
  }

  async function handleJog(): Promise<void> {
    if (!canJog) {
      return;
    }
    const errors: string[] = [];
    const joints: number[] = [];
    jogForm.forEach((raw, index) => {
      const text = raw.trim();
      const value = Number(text);
      const name = robot?.joint_names?.[index] ?? `joint${index + 1}`;
      if (text === "" || !Number.isFinite(value)) {
        errors.push(`${name} 不是有效数字`);
        return;
      }
      const limits = robot?.joint_limits_rad?.[index];
      if (limits != undefined && (value < limits[0] || value > limits[1])) {
        errors.push(
          `${name} 超出范围 ${limits[0].toFixed(2)} ~ ${limits[1].toFixed(2)} rad`,
        );
        return;
      }
      joints.push(value);
    });
    if (errors.length > 0 || joints.length !== JOG_JOINT_COUNT) {
      setFeedback({
        kind: "error",
        text: `关节角有误：${errors.length > 0 ? errors.join("；") : "需要 6 个关节角"}`,
      });
      return;
    }
    setBusy("jog");
    setFeedback(undefined);
    try {
      const result = await sendCommand(apiBase, { cmd: "jog", joints_rad: joints });
      if (!result.ok) {
        setFeedback({
          kind: "error",
          text: `手动摆位失败：${result.error || result.message || "未知错误"}`,
        });
        return;
      }
      setFeedback({ kind: "ok", text: result.message || "已发送关节目标" });
      setJogDirty(false);
      await refresh();
    } catch (error) {
      setFeedback({ kind: "error", text: `手动摆位失败：${errorMessage(error)}` });
    } finally {
      setBusy(undefined);
    }
  }

  return (
    <div className="armgs-sim">
      <style>{SIM_CSS}</style>
      <div className="armgs-sim-body">
        <header className="armgs-sim-card">
          <div className="armgs-sim-title-row">
            <div className="armgs-sim-title-wrap">
              <h2 className="armgs-sim-title">轨迹规划测试</h2>
              <span className="armgs-sim-subtitle">
                控制后端
                {robot != undefined && robot.model !== "" ? ` · ${robot.model}` : ""}
                {" · "}点选目标 → 规划 → 执行
              </span>
            </div>
            <div className="armgs-sim-title-actions">
              <button
                type="button"
                className="armgs-sim-btn is-ghost armgs-sim-btn-sm"
                onClick={() => {
                  requestPanel("armgs");
                }}
                title="切换到扫描目标，用相机的 RGB-D 点选目标中心"
              >
                去点选目标
              </button>
              <span
                className={`armgs-sim-conn is-${connection}`}
                title={`控制 API：${apiBase}`}
              >
                <i aria-hidden="true" />
                {connection === "online" ? "在线" : connection === "connecting" ? "连接中" : "离线"}
              </span>
            </div>
          </div>

          <div className="armgs-sim-status-row">
            <span className={`armgs-sim-badge mode-${mode}`}>
              <i aria-hidden="true" />
              {badgeLabel}
            </span>
            <span className="armgs-sim-stage">{stageText}</span>
            {sim != undefined && (
              <span className="armgs-sim-time" title="运行时间">
                t {sim.sim_time_s.toFixed(2)} s
              </span>
            )}
          </div>
          {sim != undefined && sim.message !== "" && (
            <p className="armgs-sim-message">{sim.message}</p>
          )}
          {robot?.ee_xyz_m != undefined && (
            <div className="armgs-sim-ee">末端 {formatMeters(robot.ee_xyz_m)} m</div>
          )}
          {robotJoints != undefined && robotJoints.length > 0 && (
            <div className="armgs-sim-joints" title="机器人实际关节角（弧度），约 5 Hz 刷新">
              <span className="armgs-sim-joints-label">当前关节</span>
              {robotJoints.map((value, index) => (
                <span key={index} className="armgs-sim-joint">
                  <em>J{index + 1}</em>
                  {value.toFixed(2)}
                </span>
              ))}
            </div>
          )}

          <div className="armgs-sim-progress">
            <ProgressRow label="航点" value={waypointValue} total={totalWaypoints} tone="mint" />
            <ProgressRow label="拍摄" value={captureValue} total={totalCaptures} tone="amber" />
          </div>
        </header>

        <div className="armgs-sim-alerts" aria-live="polite">
          {uniqueAlerts.map((alert) => (
            <div
              key={alert.key}
              className={`armgs-sim-alert tone-${alert.tone}`}
              role={alert.tone === "error" ? "alert" : "status"}
            >
              {alert.text}
            </div>
          ))}
        </div>

        <form className="armgs-sim-card armgs-sim-form" onSubmit={handlePlanSubmit} noValidate>
          <div className="armgs-sim-section-head">
            <h3>规划参数</h3>
            <span className="armgs-sim-muted">环绕轨迹 · 不移动机械臂</span>
          </div>
          <p className="armgs-sim-hint">
            中心可手填，也可在「扫描目标」点选后点「用于轨迹测试」自动带入并按当前参数规划。规划只做 IK/碰撞预检，不移动机械臂；若后端自动调整了半径/仰角，表单会更新为生效参数。
          </p>

          <div className="armgs-sim-field">
            <span className="armgs-sim-label">
              目标中心 <em>m · 基座系</em>
            </span>
            <div className="armgs-sim-xyz">
              {(
                [
                  ["centerX", "X"],
                  ["centerY", "Y"],
                  ["centerZ", "Z"],
                ] as const
              ).map(([key, axis]) => (
                <label key={key} className="armgs-sim-xyz-wrap">
                  <span className="armgs-sim-axis" aria-hidden="true">
                    {axis}
                  </span>
                  <input
                    type="number"
                    inputMode="decimal"
                    step="0.01"
                    value={form[key]}
                    onChange={(event) => {
                      updateField(key, event.target.value);
                    }}
                    aria-label={`目标中心 ${axis}（米）`}
                  />
                </label>
              ))}
            </div>
            <p className="armgs-sim-hint armgs-sim-hint-sub">
              物体放在支架/垫高物上时，「顶面+桌面」中点会偏低；可改用「表面点」，或把中心 Z 调到物体中部。
            </p>
          </div>

          <div className="armgs-sim-grid-2">
            <label className="armgs-sim-field">
              <span className="armgs-sim-label">
                半径 <em>m</em>
              </span>
              <input
                type="number"
                inputMode="decimal"
                step="0.01"
                min="0"
                value={form.radius}
                aria-label="半径（米）"
                onChange={(event) => {
                  updateField("radius", event.target.value);
                }}
              />
            </label>
            <label className="armgs-sim-field">
              <span className="armgs-sim-label">
                每层张数 <em>张</em>
              </span>
              <input
                type="number"
                inputMode="numeric"
                step="1"
                min="1"
                value={form.count}
                aria-label="每层张数"
                onChange={(event) => {
                  updateField("count", event.target.value);
                }}
              />
            </label>
          </div>

          <div className="armgs-sim-field">
            <div className="armgs-sim-label-row">
              <span className="armgs-sim-label">
                仰角层 <em>°</em>
              </span>
              <button
                type="button"
                className="armgs-sim-linkbtn"
                onClick={addElevation}
                disabled={active}
              >
                + 添加层
              </button>
            </div>
            <div className="armgs-sim-elevations">
              {form.elevations.map((value, index) => (
                <div className="armgs-sim-elevation-row" key={index}>
                  <span className="armgs-sim-elevation-index">层 {index + 1}</span>
                  <input
                    type="number"
                    inputMode="decimal"
                    step="1"
                    value={value}
                    onChange={(event) => {
                      updateElevation(index, event.target.value);
                    }}
                    aria-label={`第 ${index + 1} 层仰角（度）`}
                  />
                  <span className="armgs-sim-unit">°</span>
                  <button
                    type="button"
                    className="armgs-sim-iconbtn"
                    onClick={() => {
                      removeElevation(index);
                    }}
                    disabled={form.elevations.length <= 1 || active}
                    title={
                      form.elevations.length <= 1
                        ? "至少保留一层仰角"
                        : `删除第 ${index + 1} 层`
                    }
                    aria-label={`删除第 ${index + 1} 层仰角`}
                  >
                    ×
                  </button>
                </div>
              ))}
            </div>
          </div>

          <div className="armgs-sim-grid-3">
            {(
              [
                ["start", "起始角"],
                ["sweep", "扫掠角"],
                ["roll", "滚转"],
              ] as const
            ).map(([key, label]) => (
              <label key={key} className="armgs-sim-field">
                <span className="armgs-sim-label">
                  {label} <em>°</em>
                </span>
                <input
                  type="number"
                  inputMode="decimal"
                  step="1"
                  value={form[key]}
                  aria-label={`${label}（度）`}
                  onChange={(event) => {
                    updateField(key, event.target.value);
                  }}
                />
              </label>
            ))}
          </div>

          <div className="armgs-sim-form-footer">
            <div className="armgs-sim-plan-status">
              <span className={`armgs-sim-chip is-${planChip.tone}`}>{planChip.label}</span>
              <span className="armgs-sim-muted">{planSummary}</span>
            </div>
            <button
              type="submit"
              className="armgs-sim-btn is-plan"
              disabled={!canPlan}
              title="按当前参数离线规划轨迹，不移动机械臂"
            >
              {busy === "plan" ? "规划中…" : "规划"}
            </button>
          </div>
        </form>

        <section className="armgs-sim-card">
          <div className="armgs-sim-section-head">
            <h3>执行控制</h3>
            <span className="armgs-sim-muted">{controlsHint}</span>
          </div>
          <div className="armgs-sim-btn-row">
            <button
              type="button"
              className="armgs-sim-btn is-primary"
              onClick={handleStart}
              disabled={!canStart}
              title="按当前轨迹运动并采集：先到首个视角，再依次经过航点、停稳拍摄；参数与轨迹不一致时会先重新规划"
            >
              {busy === "start" ? "开始中…" : "开始执行"}
            </button>
            <button
              type="button"
              className="armgs-sim-btn"
              onClick={() => {
                void runSimple("pause", "已暂停");
              }}
              disabled={!canPause}
              title="在下一个安全点暂停运动"
            >
              {busy === "pause" ? "暂停中…" : "暂停"}
            </button>
            <button
              type="button"
              className="armgs-sim-btn"
              onClick={() => {
                void runSimple("resume", "已继续运行");
              }}
              disabled={!canResume}
              title="恢复运行"
            >
              {busy === "resume" ? "继续中…" : "继续"}
            </button>
            <button
              type="button"
              className="armgs-sim-btn is-danger"
              onClick={() => {
                void runSimple("stop", "已停止采集");
              }}
              disabled={!canStop}
              title="停止当前采集；已保存的视角与 transforms.json 保留"
            >
              {busy === "stop" ? "停止中…" : "停止"}
            </button>
          </div>
          <div className="armgs-sim-btn-row">
            <button
              type="button"
              className="armgs-sim-btn"
              onClick={() => {
                void runSimple("home", "已开始回零");
              }}
              disabled={!canHome}
              title="平滑移动到初始展示位姿"
            >
              {busy === "home" ? "回零中…" : "回零"}
            </button>
            <button
              type="button"
              className="armgs-sim-btn"
              onClick={() => {
                void runSimple("reset", "已复位");
              }}
              disabled={!canReset}
              title="复位规划与采集状态，不清空已导出数据集；运行中不可复位"
            >
              {busy === "reset" ? "复位中…" : "复位"}
            </button>
          </div>
          <p className="armgs-sim-hint">
            机械臂按当前轨迹做关节空间运动；左侧 3D 面板同步显示 URDF 关节变化、规划轨迹与点云，上方「当前关节」数值也会实时刷新。
          </p>
        </section>

        <section className="armgs-sim-card">
          <div className="armgs-sim-section-head">
            <h3>实时相机</h3>
            <span className="armgs-sim-muted">
              {camera.width} × {camera.height}
              {online ? " · 实时" : ""}
            </span>
          </div>
          <CameraFeed
            apiBase={apiBase}
            online={online}
            connecting={connection === "connecting"}
            cameraPath={camera.url}
            width={camera.width}
            height={camera.height}
          />
        </section>

        <section className="armgs-sim-card">
          <div className="armgs-sim-section-head">
            <h3>数据集</h3>
            <span className="armgs-sim-muted">
              {datasetDir === ""
                ? "尚未生成"
                : capture?.done === true
                  ? "采集完成"
                  : capture?.active === true
                    ? capture.paused
                      ? "已暂停"
                      : "采集中"
                    : "最近一次采集"}
            </span>
          </div>
          <div
            className={`armgs-sim-dataset-path${datasetDir === "" ? " is-empty" : ""}`}
            title={datasetDir === "" ? "开始采集后生成数据集目录" : datasetDir}
          >
            {datasetDir === "" ? "尚未生成数据集目录" : datasetDir}
          </div>
          <div className="armgs-sim-dataset-meta">
            <span>
              已保存 {savedCount} / {datasetTotal} 张
            </span>
            <a
              className="armgs-sim-link"
              href={transformsUrl}
              target="_blank"
              rel="noreferrer"
              title={`最近一次采集的 transforms.json：${transformsUrl}`}
            >
              transforms.json ↗
            </a>
          </div>
        </section>

        <section className="armgs-sim-card">
          <div className="armgs-sim-section-head">
            <h3>已拍视角</h3>
            <span className="armgs-sim-muted">
              {views.length}
              {datasetTotal > 0 ? ` / ${datasetTotal}` : ""} 张
            </span>
          </div>
          {views.length === 0 ? (
            <div className="armgs-sim-empty">
              尚无已保存视角；开始采集后在这里逐个显示缩略图、方位/仰角与残差。
            </div>
          ) : (
            <div className="armgs-sim-thumbs" role="list" aria-label="已拍视角缩略图">
              {views.map((view) => (
                <ThumbnailCard
                  key={`${view.index}-${view.file}`}
                  view={view}
                  apiBase={apiBase}
                  online={online}
                />
              ))}
            </div>
          )}
        </section>

        <details className="armgs-sim-card armgs-sim-jog">
          <summary>
            <span>
              手动摆位 <span className="armgs-sim-em">jog</span>
            </span>
            <span className="armgs-sim-muted">
              {canJog ? "空闲时可用" : online ? "仅空闲时可用" : "离线"}
            </span>
          </summary>
          <div className="armgs-sim-jog-body">
            <div className="armgs-sim-jog-grid">
              {jogForm.map((value, index) => {
                const name = robot?.joint_names?.[index] ?? `joint${index + 1}`;
                const limits = robot?.joint_limits_rad?.[index];
                return (
                  <label key={index} className="armgs-sim-field">
                    <span className="armgs-sim-label" title={name}>
                      {name} <em>rad</em>
                    </span>
                    <input
                      type="number"
                      inputMode="decimal"
                      step="0.05"
                      value={value}
                      min={limits != undefined ? limits[0] : undefined}
                      max={limits != undefined ? limits[1] : undefined}
                      title={
                        limits != undefined
                          ? `范围 ${limits[0].toFixed(2)} ~ ${limits[1].toFixed(2)} rad`
                          : undefined
                      }
                      onChange={(event) => {
                        updateJog(index, event.target.value);
                      }}
                      disabled={busy === "jog"}
                      aria-label={`${name} 关节角（弧度）`}
                    />
                  </label>
                );
              })}
            </div>
            <div className="armgs-sim-form-footer">
              <span className="armgs-sim-muted">
                从当前位姿平滑移动到目标关节角；仅空闲（idle）时可用。
              </span>
              <div className="armgs-sim-inline-actions">
                <button
                  type="button"
                  className="armgs-sim-btn is-ghost"
                  onClick={resetJogToCurrent}
                  disabled={busy === "jog" || robotJoints == undefined || robotJoints.length === 0}
                >
                  读取当前
                </button>
                <button
                  type="button"
                  className="armgs-sim-btn"
                  onClick={() => {
                    void handleJog();
                  }}
                  disabled={!canJog}
                  title="发送 jog 命令，平滑移动到目标关节角（仅空闲时可用）"
                >
                  {busy === "jog" ? "移动中…" : "移动关节"}
                </button>
              </div>
            </div>
          </div>
        </details>

        <footer className="armgs-sim-foot">
          <span>
            控制 API · <code>{apiBase}</code>
          </span>
          <span>
            轮询 {POLL_INTERVAL_MS} ms · 相机 {CAMERA_REFRESH_MS} ms
          </span>
        </footer>
      </div>
    </div>
  );
}

function ProgressRow({
  label,
  value,
  total,
  tone,
}: {
  label: string;
  value: number;
  total: number;
  tone: "mint" | "amber";
}): React.JSX.Element {
  const safeTotal = Math.max(0, total);
  const safeValue = Math.max(0, Math.min(value, safeTotal));
  const percent = safeTotal > 0 ? Math.min(100, Math.round((safeValue / safeTotal) * 100)) : 0;
  return (
    <div className="armgs-sim-progress-row">
      <span className="armgs-sim-progress-label">{label}</span>
      <div
        className={`armgs-sim-bar tone-${tone}`}
        role="progressbar"
        aria-label={`${label}进度`}
        aria-valuemin={0}
        aria-valuemax={safeTotal}
        aria-valuenow={safeValue}
        aria-valuetext={`${safeValue} / ${safeTotal}`}
      >
        <span style={{ width: `${percent}%` }} />
      </div>
      <span className="armgs-sim-progress-value">
        {safeValue}/{safeTotal}
      </span>
    </div>
  );
}

function CameraFeed({
  apiBase,
  online,
  connecting,
  cameraPath,
  width,
  height,
}: {
  apiBase: string;
  online: boolean;
  connecting: boolean;
  cameraPath: string;
  width: number;
  height: number;
}): React.JSX.Element {
  const baseUrl = resolveAssetUrl(apiBase, cameraPath);
  const [src, setSrc] = useState<string | undefined>(undefined);
  const [loaded, setLoaded] = useState(false);
  const [failed, setFailed] = useState(false);

  useEffect(() => {
    if (!online) {
      setSrc(undefined);
      setLoaded(false);
      setFailed(false);
      return undefined;
    }
    let cancelled = false;
    let timer: ReturnType<typeof setTimeout> | undefined;
    let controller: AbortController | undefined;
    let previous: string | undefined;
    setFailed(false);
    const load = async () => {
      controller = new AbortController();
      try {
        const response = await fetch(cacheBustedUrl(baseUrl, Date.now()), {
          cache: "no-store",
          signal: controller.signal,
        });
        if (!response.ok) {
          throw new Error(`HTTP ${response.status}`);
        }
        const blob = await response.blob();
        if (cancelled) {
          return;
        }
        const next = URL.createObjectURL(blob);
        if (previous != undefined) {
          URL.revokeObjectURL(previous);
        }
        previous = next;
        // 先解码完成再替换，避免每 500 ms 换 src 时出现一帧空白。
        setSrc(next);
        setLoaded(true);
        setFailed(false);
      } catch (error) {
        if (!cancelled && (error as { name?: string }).name !== "AbortError") {
          setFailed(true);
          setLoaded(false);
        }
      } finally {
        if (!cancelled) {
          timer = setTimeout(() => {
            void load();
          }, CAMERA_REFRESH_MS);
        }
      }
    };
    void load();
    return () => {
      cancelled = true;
      controller?.abort();
      if (timer != undefined) {
        clearTimeout(timer);
      }
      if (previous != undefined) {
        URL.revokeObjectURL(previous);
      }
    };
  }, [baseUrl, online]);

  const showImage = online && loaded && !failed && src != undefined;
  let placeholder = "";
  if (!online) {
    placeholder = connecting ? "正在连接控制后端…" : "未连接控制后端";
  } else if (failed) {
    placeholder = "相机画面加载失败，自动重试中…";
  } else if (!loaded) {
    placeholder = "等待相机画面…";
  }

  return (
    <div className="armgs-sim-camera" style={{ aspectRatio: `${width} / ${height}` }}>
      <img
        className="armgs-sim-camera-img"
        src={src}
        alt="实时相机画面"
        draggable={false}
        style={{ opacity: showImage ? 1 : 0 }}
        onLoad={() => {
          setFailed(false);
          setLoaded(true);
        }}
        onError={() => {
          setFailed(true);
          setLoaded(false);
        }}
      />
      {placeholder !== "" && (
        <div className="armgs-sim-camera-ph">
          <span>{placeholder}</span>
          {!online && !connecting && <small>API {apiBase}</small>}
        </div>
      )}
    </div>
  );
}

function ThumbnailCard({
  view,
  apiBase,
  online,
}: {
  view: CaptureView;
  apiBase: string;
  online: boolean;
}): React.JSX.Element {
  const previewUrl = resolveAssetUrl(apiBase, view.preview_url);
  const [failed, setFailed] = useState(false);

  useEffect(() => {
    setFailed(false);
  }, [previewUrl, online]);

  const cameraText = view.camera_xyz_m.map((value) => value.toFixed(3)).join(", ");
  const title = `视角 ${view.index}${view.file !== "" ? ` · ${view.file}` : ""} · 相机 [${cameraText}] m`;
  return (
    <div className="armgs-sim-thumb" role="listitem">
      <a
        className="armgs-sim-thumb-img"
        href={previewUrl}
        target="_blank"
        rel="noreferrer"
        title={`${title}（新窗口打开预览）`}
      >
        <span className="armgs-sim-thumb-index">#{view.index}</span>
        {!online || failed ? (
          <span className="armgs-sim-thumb-fallback">{!online ? "离线" : "加载失败"}</span>
        ) : (
          <img
            src={previewUrl}
            alt={`视角 ${view.index} 缩略图`}
            loading="lazy"
            onError={() => {
              setFailed(true);
            }}
          />
        )}
      </a>
      <div className="armgs-sim-thumb-meta" title={title}>
        <span className="armgs-sim-thumb-angles">
          方位 {formatAngleDeg(view.azimuth_deg)} · 仰角 {formatAngleDeg(view.elevation_deg)}
        </span>
        <span className="armgs-sim-thumb-res">
          残差 {formatResidualMm(view.residual_m)} / {formatResidualDeg(view.residual_rad)}
        </span>
      </div>
    </div>
  );
}
