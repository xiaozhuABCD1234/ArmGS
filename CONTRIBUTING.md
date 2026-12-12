# 参与 ArmGS 开发

## 开始工作

阅读 .githooks 中的脚本，在仓库根目录执行一次：

```sh
git config --local core.hooksPath .githooks
git switch main
git switch -c feat/camera-preview
```

已有远端跟踪分支时，在创建分支前用 `git pull --ff-only` 更新 main。主分支保持可构建。每个分支聚焦一项改动，推荐使用 feat/、fix/、docs/ 或 chore/ 加英文短横线描述。

## 编写和验证

使用 C++20，沿用现有四空格缩进。新增功能或修复应包含对应测试。硬件相关改动请保留离线测试路径。构建与部署说明见 [README](README.md)。

```sh
cmake --preset debug
cmake --build --preset debug
ctest --preset debug
```

将采集数据和数据集分别放在根目录 captures/ 和 datasets/ 下。提交前检查暂存内容，排除设备凭据、本机配置和大文件。

## 提交规范

采用 Conventional Commits 风格。标题格式为 `type(scope): 简述`，范围可省略。范围使用小写英文、数字、下划线、点、斜杠或短横线。使用英文冒号和一个空格。破坏兼容性的改动在冒号前加 !，正文说明迁移方式。

| 类型 | 用途 |
| --- | --- |
| feat / fix | 功能 / 修复 |
| docs / test | 文档 / 测试 |
| refactor / perf / style | 重构 / 性能 / 格式 |
| build / ci / chore / revert | 构建 / 持续集成 / 维护 / 回退 |

示例：

```text
feat(camera): 添加深度帧预览
fix(plan): 避免重复生成首尾视角
docs: 补充部署步骤
refactor(core)!: 调整视角数据结构
```

每次提交只做一件事。用 `git add -p` 分批暂存已有文件，新文件用 `git add 文件路径`。用 `git diff --cached` 复核。

本地 pre-commit 执行 `git diff --cached --check` 检查空白错误和冲突标记。commit-msg 检查标题，放行 Git 常见的 Merge、Revert、fixup! 和 squash! 标题。检查失败时修正后重新提交。钩子不会自动运行编译或测试。

## 提交评审

配置远端后，将工作分支推送到自己的远端，向 main 发起合并请求。说明改动目的、测试命令和结果。涉及设备时注明型号、SDK 版本及实机验证情况，未验证项请明确列出。合并前同步主分支并重新测试，使用 squash 合并时也请遵守标题规范。
