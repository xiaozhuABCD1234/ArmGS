/**
 * 控制面板样式。build.mjs 没有把 .css 产物挂进 index.html，
 * 因此把样式作为字符串随组件注入 <style>，不依赖构建脚本改动。
 * 配色沿用上位机：背景 #101820 / 卡片 #16212b / 描边 #223140 /
 * 强调 #86e4d2、警示 #ffd166、错误 #ff8a80。
 */
export const SIM_CSS = `
.armgs-sim {
  height: 100%;
  min-width: 0;
  overflow: auto;
  box-sizing: border-box;
  color-scheme: dark;
  background: #101820;
  color: #dbe7f2;
  font: 12.5px/1.45 system-ui, -apple-system, "Segoe UI", "Noto Sans SC", "Microsoft YaHei", sans-serif;
  scrollbar-color: #2c3f4f #101820;
  scrollbar-width: thin;
}
.armgs-sim *,
.armgs-sim *::before,
.armgs-sim *::after {
  box-sizing: border-box;
}
.armgs-sim::-webkit-scrollbar {
  width: 8px;
  height: 8px;
}
.armgs-sim::-webkit-scrollbar-thumb {
  background: #2c3f4f;
  border-radius: 4px;
}
.armgs-sim::-webkit-scrollbar-track {
  background: transparent;
}
.armgs-sim button:focus-visible,
.armgs-sim a:focus-visible,
.armgs-sim summary:focus-visible {
  outline: 2px solid #86e4d2;
  outline-offset: 1px;
}

.armgs-sim-body {
  display: flex;
  flex-direction: column;
  gap: 10px;
  width: 100%;
  max-width: 100%;
  min-width: 0;
  padding: 10px 12px 14px;
}

.armgs-sim-card {
  min-width: 0;
  padding: 10px 12px;
  background: #16212b;
  border: 1px solid #223140;
  border-radius: 8px;
}

.armgs-sim-muted {
  color: #7f96aa;
  font-size: 11.5px;
  font-weight: 400;
}
.armgs-sim-em {
  margin-left: 3px;
  color: #6f8699;
  font-size: 10.5px;
  font-style: normal;
}

/* ------------------------------- 顶部状态 ------------------------------- */
.armgs-sim-title-row {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: 8px;
}
.armgs-sim-title-wrap {
  min-width: 0;
}
.armgs-sim-title-actions {
  display: flex;
  flex: 0 0 auto;
  flex-wrap: wrap;
  align-items: center;
  justify-content: flex-end;
  gap: 6px;
}
.armgs-sim-title {
  margin: 0;
  color: #eef6fd;
  font-size: 15px;
  font-weight: 650;
  letter-spacing: 0.01em;
}
.armgs-sim-subtitle {
  display: block;
  margin-top: 1px;
  overflow: hidden;
  color: #8ba0b3;
  font-size: 11px;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.armgs-sim-conn {
  display: inline-flex;
  flex: 0 0 auto;
  align-items: center;
  gap: 5px;
  padding: 2px 8px;
  border: 1px solid #223140;
  border-radius: 999px;
  background: #101820;
  color: #8ba0b3;
  font-size: 11px;
  white-space: nowrap;
}
.armgs-sim-conn i {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: currentColor;
}
.armgs-sim-conn.is-online {
  border-color: rgba(134, 228, 210, 0.35);
  color: #86e4d2;
}
.armgs-sim-conn.is-online i {
  box-shadow: 0 0 6px rgba(134, 228, 210, 0.9);
}
.armgs-sim-conn.is-connecting {
  color: #ffd166;
}
.armgs-sim-conn.is-offline {
  color: #ff8a80;
}

.armgs-sim-status-row {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 6px;
  min-width: 0;
  margin-top: 8px;
}
.armgs-sim-badge {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 2px 8px;
  border: 1px solid transparent;
  border-radius: 5px;
  font-size: 11.5px;
  font-weight: 600;
  white-space: nowrap;
}
.armgs-sim-badge i {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: currentColor;
}
.armgs-sim-badge.mode-idle,
.armgs-sim-badge.mode-unknown {
  background: rgba(139, 160, 179, 0.14);
  color: #b9c9d8;
}
.armgs-sim-badge.mode-planning,
.armgs-sim-badge.mode-paused {
  background: rgba(255, 209, 102, 0.14);
  color: #ffd166;
}
.armgs-sim-badge.mode-running,
.armgs-sim-badge.mode-done {
  background: rgba(134, 228, 210, 0.14);
  color: #86e4d2;
}
.armgs-sim-badge.mode-error {
  background: rgba(255, 138, 128, 0.16);
  color: #ff8a80;
}
.armgs-sim-badge.mode-homing {
  background: rgba(127, 183, 255, 0.14);
  color: #9cc7ff;
}
.armgs-sim-stage {
  min-width: 0;
  overflow-wrap: anywhere;
  color: #c8d8e6;
  font-size: 12px;
}
.armgs-sim-time {
  margin-left: auto;
  color: #7f96aa;
  font-size: 11px;
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
}
.armgs-sim-message {
  margin: 6px 0 0;
  overflow-wrap: anywhere;
  color: #b9c9d8;
  font-size: 12px;
}
.armgs-sim-ee {
  margin-top: 4px;
  color: #7f96aa;
  font-size: 11px;
  font-variant-numeric: tabular-nums;
  overflow-wrap: anywhere;
}
.armgs-sim-joints {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 4px 6px;
  margin-top: 7px;
  color: #9fb3c5;
  font-size: 11px;
  font-variant-numeric: tabular-nums;
}
.armgs-sim-joints-label {
  margin-right: 2px;
  color: #7f96aa;
}
.armgs-sim-joint {
  display: inline-flex;
  align-items: baseline;
  gap: 2px;
  padding: 1px 5px;
  border: 1px solid #223140;
  border-radius: 4px;
  background: #0d141b;
  color: #c8d8e6;
}
.armgs-sim-joint em {
  color: #6f8699;
  font-style: normal;
  font-size: 10px;
}
.armgs-sim-hint {
  margin: 0;
  color: #7f96aa;
  font-size: 11.5px;
  line-height: 1.45;
}
.armgs-sim-hint-sub {
  margin-top: -4px;
  color: #6f8699;
  font-size: 10.5px;
}

.armgs-sim-progress {
  display: flex;
  flex-direction: column;
  gap: 6px;
  margin-top: 9px;
}
.armgs-sim-progress-row {
  display: grid;
  grid-template-columns: 28px minmax(0, 1fr) auto;
  align-items: center;
  gap: 8px;
}
.armgs-sim-progress-label {
  color: #8ba0b3;
  font-size: 11px;
}
.armgs-sim-progress-value {
  min-width: 44px;
  color: #c8d8e6;
  font-size: 11px;
  font-variant-numeric: tabular-nums;
  text-align: right;
}
.armgs-sim-bar {
  height: 6px;
  overflow: hidden;
  border-radius: 999px;
  background: #0d141b;
  box-shadow: inset 0 0 0 1px #223140;
}
.armgs-sim-bar > span {
  display: block;
  height: 100%;
  border-radius: inherit;
  transition: width 0.2s ease;
}
.armgs-sim-bar.tone-mint > span {
  background: linear-gradient(90deg, #4fbfae, #86e4d2);
}
.armgs-sim-bar.tone-amber > span {
  background: linear-gradient(90deg, #d9a94e, #ffd166);
}

/* ------------------------------- 错误与提示 ------------------------------- */
.armgs-sim-alerts {
  display: flex;
  flex-direction: column;
  gap: 6px;
  min-width: 0;
}
.armgs-sim-alerts:empty {
  display: none;
}
.armgs-sim-alert {
  padding: 7px 9px;
  border-left: 3px solid;
  border-radius: 6px;
  overflow-wrap: anywhere;
  font-size: 12px;
  line-height: 1.45;
}
.armgs-sim-alert.tone-error {
  border-left-color: #ff8a80;
  background: rgba(255, 138, 128, 0.12);
  color: #ffc7c2;
}
.armgs-sim-alert.tone-ok {
  border-left-color: #86e4d2;
  background: rgba(134, 228, 210, 0.1);
  color: #b9f2e7;
}
.armgs-sim-alert.tone-info {
  border-left-color: #ffd166;
  background: rgba(255, 209, 102, 0.1);
  color: #ffe6ad;
}

/* ------------------------------- 卡片小标题 ------------------------------- */
.armgs-sim-section-head {
  display: flex;
  flex-wrap: wrap;
  align-items: baseline;
  justify-content: space-between;
  gap: 4px 8px;
  min-width: 0;
  margin-bottom: 8px;
}
.armgs-sim-section-head h3 {
  margin: 0;
  color: #9fb3c5;
  font-size: 12px;
  font-weight: 600;
  letter-spacing: 0.02em;
}

/* ------------------------------- 实时相机 ------------------------------- */
.armgs-sim-camera {
  position: relative;
  width: min(100%, 560px);
  margin: 0 auto;
  overflow: hidden;
  border: 1px solid #223140;
  border-radius: 6px;
  background: #0b1218;
}
.armgs-sim-camera-img {
  display: block;
  width: 100%;
  height: 100%;
  object-fit: contain;
  transition: opacity 0.15s ease;
}
.armgs-sim-camera-ph {
  position: absolute;
  inset: 0;
  display: flex;
  flex-direction: column;
  align-items: center;
  justify-content: center;
  gap: 4px;
  padding: 10px;
  background: repeating-linear-gradient(135deg, #0d141b 0 10px, #0e161e 10px 20px);
  color: #7f96aa;
  font-size: 12px;
  text-align: center;
}
.armgs-sim-camera-ph small {
  max-width: 100%;
  overflow-wrap: anywhere;
  color: #5f7488;
  font-size: 10.5px;
}

/* ------------------------------- 规划参数 ------------------------------- */
.armgs-sim-form {
  display: flex;
  flex-direction: column;
  gap: 9px;
}
.armgs-sim-form .armgs-sim-section-head {
  margin-bottom: 0;
}
.armgs-sim-field {
  display: flex;
  flex-direction: column;
  gap: 4px;
  min-width: 0;
}
.armgs-sim-label {
  display: flex;
  align-items: baseline;
  gap: 4px;
  overflow: hidden;
  color: #9fb3c5;
  font-size: 11.5px;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.armgs-sim-label em {
  color: #6f8699;
  font-size: 10.5px;
  font-style: normal;
}
.armgs-sim-label-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  min-width: 0;
}
.armgs-sim input[type="number"] {
  width: 100%;
  min-width: 0;
  height: 28px;
  padding: 3px 7px;
  border: 1px solid #2a3d4d;
  border-radius: 5px;
  background: #101820;
  color: #eaf3fa;
  font: inherit;
  font-size: 12px;
  font-variant-numeric: tabular-nums;
}
.armgs-sim input[type="number"]:hover {
  border-color: #3a5266;
}
.armgs-sim input[type="number"]:focus {
  border-color: #86e4d2;
  outline: none;
  box-shadow: 0 0 0 2px rgba(134, 228, 210, 0.18);
}
.armgs-sim input[type="number"]:disabled {
  opacity: 0.55;
}
.armgs-sim-xyz {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 6px;
}
.armgs-sim-xyz-wrap {
  position: relative;
  display: flex;
  align-items: center;
  min-width: 0;
}
.armgs-sim-axis {
  position: absolute;
  left: 8px;
  color: #6f8699;
  font-size: 10px;
  pointer-events: none;
}
.armgs-sim-xyz-wrap input[type="number"] {
  padding-left: 21px;
}
.armgs-sim-grid-2 {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 8px;
}
.armgs-sim-grid-3 {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 8px;
}
.armgs-sim-elevations {
  display: flex;
  flex-direction: column;
  gap: 5px;
}
.armgs-sim-elevation-row {
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 0;
}
.armgs-sim-elevation-index {
  flex: 0 0 auto;
  width: 34px;
  color: #8ba0b3;
  font-size: 11px;
}
.armgs-sim-elevation-row input[type="number"] {
  flex: 1 1 auto;
  width: auto;
  max-width: 120px;
}
.armgs-sim-unit {
  color: #7f96aa;
  font-size: 11px;
}
.armgs-sim-linkbtn {
  flex: 0 0 auto;
  padding: 2px 5px;
  border: 0;
  border-radius: 4px;
  background: transparent;
  color: #86e4d2;
  font: inherit;
  font-size: 11px;
  cursor: pointer;
}
.armgs-sim-linkbtn:hover:not(:disabled) {
  background: rgba(134, 228, 210, 0.12);
}
.armgs-sim-linkbtn:disabled {
  color: #5f7488;
  cursor: not-allowed;
}
.armgs-sim-iconbtn {
  display: inline-flex;
  flex: 0 0 auto;
  align-items: center;
  justify-content: center;
  width: 26px;
  height: 26px;
  padding: 0;
  border: 1px solid #2a3d4d;
  border-radius: 5px;
  background: #1b2a37;
  color: #b9c9d8;
  font: inherit;
  font-size: 14px;
  line-height: 1;
  cursor: pointer;
}
.armgs-sim-iconbtn:hover:not(:disabled) {
  border-color: rgba(255, 138, 128, 0.6);
  background: rgba(255, 138, 128, 0.14);
  color: #ffc7c2;
}
.armgs-sim-iconbtn:disabled {
  opacity: 0.38;
  cursor: not-allowed;
}
.armgs-sim-form-footer {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  min-width: 0;
}
.armgs-sim-plan-status {
  display: flex;
  flex: 1 1 140px;
  flex-wrap: wrap;
  align-items: center;
  gap: 6px;
  min-width: 0;
}
.armgs-sim-chip {
  display: inline-flex;
  align-items: center;
  padding: 1px 7px;
  border: 1px solid transparent;
  border-radius: 4px;
  font-size: 11px;
  font-weight: 600;
  white-space: nowrap;
}
.armgs-sim-chip.is-ok {
  background: rgba(134, 228, 210, 0.14);
  color: #86e4d2;
}
.armgs-sim-chip.is-warn {
  background: rgba(255, 209, 102, 0.14);
  color: #ffd166;
}
.armgs-sim-chip.is-err {
  background: rgba(255, 138, 128, 0.16);
  color: #ff8a80;
}
.armgs-sim-chip.is-muted {
  background: rgba(139, 160, 179, 0.14);
  color: #b9c9d8;
}

/* ------------------------------- 按钮 ------------------------------- */
.armgs-sim-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 5px;
  height: 30px;
  padding: 0 12px;
  border: 1px solid #2a3d4d;
  border-radius: 6px;
  background: #1b2a37;
  color: #dbe7f2;
  font: inherit;
  font-size: 12px;
  font-weight: 550;
  white-space: nowrap;
  cursor: pointer;
  transition: background 0.12s ease, border-color 0.12s ease, opacity 0.12s ease;
}
.armgs-sim-btn:hover:not(:disabled) {
  border-color: #3a5266;
  background: #243748;
}
.armgs-sim-btn:disabled {
  opacity: 0.42;
  cursor: not-allowed;
}
.armgs-sim-btn.is-primary {
  border-color: #86e4d2;
  background: #86e4d2;
  color: #0d2726;
  font-weight: 650;
}
.armgs-sim-btn.is-primary:hover:not(:disabled) {
  border-color: #9cf0e1;
  background: #9cf0e1;
}
.armgs-sim-btn.is-plan {
  min-width: 76px;
  border-color: rgba(134, 228, 210, 0.45);
  background: rgba(134, 228, 210, 0.12);
  color: #a9f0e5;
}
.armgs-sim-btn.is-plan:hover:not(:disabled) {
  border-color: rgba(134, 228, 210, 0.7);
  background: rgba(134, 228, 210, 0.2);
}
.armgs-sim-btn.is-danger {
  border-color: rgba(255, 138, 128, 0.45);
  background: rgba(255, 138, 128, 0.1);
  color: #ffb3ac;
}
.armgs-sim-btn.is-danger:hover:not(:disabled) {
  border-color: #ff8a80;
  background: rgba(255, 138, 128, 0.18);
}
.armgs-sim-btn.is-ghost {
  border-color: transparent;
  background: transparent;
  color: #9fb3c5;
}
.armgs-sim-btn.is-ghost:hover:not(:disabled) {
  background: #1b2a37;
  color: #dbe7f2;
}
.armgs-sim-btn.is-ghost.armgs-sim-btn-sm {
  height: 26px;
  padding: 0 9px;
  font-size: 11px;
}
.armgs-sim-btn-row {
  display: flex;
  flex-wrap: wrap;
  gap: 6px;
  min-width: 0;
}
.armgs-sim-btn-row + .armgs-sim-btn-row {
  margin-top: 7px;
}
.armgs-sim-btn-row .armgs-sim-btn {
  flex: 1 1 58px;
  min-width: 56px;
  padding: 0 8px;
}
.armgs-sim-inline-actions {
  display: flex;
  flex: 0 0 auto;
  flex-wrap: wrap;
  gap: 6px;
}

/* ------------------------------- 数据集 ------------------------------- */
.armgs-sim-dataset-path {
  padding: 6px 8px;
  overflow-wrap: anywhere;
  border: 1px solid #223140;
  border-radius: 5px;
  background: #0d141b;
  color: #c8d8e6;
  font: 11.5px/1.45 ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
  word-break: break-all;
}
.armgs-sim-dataset-path.is-empty {
  color: #6f8699;
}
.armgs-sim-dataset-meta {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 4px 10px;
  margin-top: 7px;
  color: #9fb3c5;
  font-size: 11.5px;
  font-variant-numeric: tabular-nums;
}
.armgs-sim-link {
  color: #86e4d2;
  text-decoration: none;
  border-bottom: 1px dashed rgba(134, 228, 210, 0.45);
}
.armgs-sim-link:hover {
  color: #a9f0e5;
  border-bottom-color: #a9f0e5;
}

/* ------------------------------- 缩略图条带 ------------------------------- */
.armgs-sim-thumbs {
  display: flex;
  gap: 8px;
  margin: 0 -2px;
  padding: 1px 2px 6px;
  overflow-x: auto;
  overflow-y: hidden;
  scrollbar-color: #2c3f4f transparent;
  scrollbar-width: thin;
}
.armgs-sim-thumbs::-webkit-scrollbar {
  height: 6px;
}
.armgs-sim-thumbs::-webkit-scrollbar-thumb {
  background: #2c3f4f;
  border-radius: 3px;
}
.armgs-sim-thumb {
  display: flex;
  flex: 0 0 auto;
  flex-direction: column;
  gap: 4px;
  width: 118px;
}
.armgs-sim-thumb-img {
  position: relative;
  display: block;
  width: 100%;
  aspect-ratio: 848 / 530;
  overflow: hidden;
  border: 1px solid #223140;
  border-radius: 5px;
  background: #0d141b;
}
.armgs-sim-thumb-img:hover {
  border-color: #86e4d2;
}
.armgs-sim-thumb-img img {
  display: block;
  width: 100%;
  height: 100%;
  object-fit: cover;
}
.armgs-sim-thumb-index {
  position: absolute;
  top: 4px;
  left: 4px;
  z-index: 1;
  height: 16px;
  padding: 0 5px;
  border: 1px solid rgba(255, 209, 102, 0.25);
  border-radius: 4px;
  background: rgba(9, 15, 20, 0.82);
  color: #ffd166;
  font-size: 10px;
  font-weight: 650;
  line-height: 15px;
  font-variant-numeric: tabular-nums;
}
.armgs-sim-thumb-fallback {
  position: absolute;
  inset: 0;
  display: flex;
  align-items: center;
  justify-content: center;
  background: #0d141b;
  color: #6f8699;
  font-size: 11px;
}
.armgs-sim-thumb-meta {
  display: flex;
  flex-direction: column;
  gap: 1px;
  color: #9fb3c5;
  font-size: 10.5px;
  line-height: 1.35;
  font-variant-numeric: tabular-nums;
}
.armgs-sim-thumb-angles {
  overflow-wrap: anywhere;
}
.armgs-sim-thumb-res {
  color: #d9b36a;
  overflow-wrap: anywhere;
}
.armgs-sim-empty {
  padding: 10px;
  border: 1px dashed #2a3d4d;
  border-radius: 6px;
  color: #7f96aa;
  font-size: 11.5px;
  text-align: center;
}

/* ------------------------------- 手动摆位 ------------------------------- */
.armgs-sim-jog {
  padding: 0;
}
.armgs-sim-jog > summary {
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 9px 12px;
  color: #c8d8e6;
  font-size: 12px;
  list-style: none;
  cursor: pointer;
  user-select: none;
}
.armgs-sim-jog > summary::-webkit-details-marker {
  display: none;
}
.armgs-sim-jog > summary::before {
  content: "▸";
  color: #86e4d2;
  font-size: 10px;
  transition: transform 0.12s ease;
}
.armgs-sim-jog[open] > summary::before {
  transform: rotate(90deg);
}
.armgs-sim-jog > summary .armgs-sim-muted {
  margin-left: auto;
}
.armgs-sim-jog-body {
  display: flex;
  flex-direction: column;
  gap: 8px;
  padding: 0 12px 11px;
}
.armgs-sim-jog-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 7px 8px;
}

/* ------------------------------- 页脚 ------------------------------- */
.armgs-sim-foot {
  display: flex;
  flex-wrap: wrap;
  justify-content: space-between;
  gap: 2px 8px;
  padding: 0 2px;
  overflow-wrap: anywhere;
  color: #5f7488;
  font-size: 10.5px;
}
.armgs-sim-foot code {
  font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
}

@media (max-width: 360px) {
  .armgs-sim-body {
    padding: 8px;
  }
  .armgs-sim-card {
    padding: 9px;
  }
  .armgs-sim-grid-3,
  .armgs-sim-jog-grid {
    grid-template-columns: repeat(2, minmax(0, 1fr));
  }
}
`;
