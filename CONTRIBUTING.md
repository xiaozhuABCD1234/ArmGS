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
bazel test //...
bazel build --config=release //...
bazel build --config=jetson //deploy:armgs
```

将采集数据和数据集分别放在根目录 captures/ 和 datasets/ 下。提交前检查暂存内容，排除设备凭据、本机配置和大文件。

## Bazel 依赖

新增模块时声明 BUILD.bazel 目标及直接依赖。用最小可见范围隔离内部实现，保持设备访问与离线测试分离。Rust 通过 C ABI 暴露固定布局结构体，禁止异常或 panic 跨越语言边界。

修改 PiPER 提交号或 Cargo 依赖后，在根目录执行以下命令并复核锁文件差异。常规构建无需重新解析版本。

```sh
CARGO_BAZEL_REPIN=true bazel build //robots/piper:piper
bazel test //...
```

提交 MODULE.bazel.lock、Cargo.lock、Cargo.Bazel.lock。更新 Orbbec 时同步核对两个架构的发布文件、SHA-256 和解包路径。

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

## 版本管理

ArmGS 从 `0.0.1` 开始，遵循 [语义化版本 2.0.0](https://semver.org/lang/zh-CN/)。主版本号为 0 表示初始开发阶段，公共接口可能变化。版本号由 MODULE.bazel 的 module(version) 指定，发布包通过 module_version() 读取。发布时同步更新 README 中的包名示例。

## 合法语义化版本的巴科斯范式语法

以下为等价的紧凑写法。引号内为字面量，字符集均为 ASCII。

```bnf
<version> ::= <core> | <core> "-" <pre> | <core> "+" <build> | <core> "-" <pre> "+" <build>
<core> ::= <number> "." <number> "." <number>
<number> ::= "0" | <nonzero> | <nonzero> <digits>
<digits> ::= <digit> | <digit> <digits>
<digit> ::= "0" | <nonzero>
<nonzero> ::= "1" | "2" | "3" | "4" | "5" | "6" | "7" | "8" | "9"
<pre> ::= <item> | <item> "." <pre>
<item> ::= <number> | <mixed>
<mixed> ::= <mark> | <mark> <id> | <digit> <mixed>
<build> ::= <id> | <id> "." <build>
<id> ::= <char> | <char> <id>
<char> ::= <digit> | <mark>
<mark> ::= "-" | <letter>
<letter> ::= "a" | "b" | "c" | "d" | "e" | "f" | "g" | "h" | "i" | "j" | "k" | "l" | "m"
           | "n" | "o" | "p" | "q" | "r" | "s" | "t" | "u" | "v" | "w" | "x" | "y" | "z"
           | "A" | "B" | "C" | "D" | "E" | "F" | "G" | "H" | "I" | "J" | "K" | "L" | "M"
           | "N" | "O" | "P" | "Q" | "R" | "S" | "T" | "U" | "V" | "W" | "X" | "Y" | "Z"
```

例如 `0.0.1-rc.1+build.007` 合法，`0.0.01` 和 `0.0.1-rc.01` 因数字前导零不合法。

## 调试上位机

项目不使用 Python。上位机以 Lichtblick 为可视化平台，实时遥测使用 Foxglove WebSocket，录制使用 MCAP，消息优先使用 Foxglove Schemas 或 ROS 标准消息，机器人模型使用 URDF。自定义调试工具优先使用 Lichtblick Extension API，Web 采用 React、Vue 3、Radix UI、Tailwind CSS 等成熟开源技术。

未经明确批准，不得自行实现 3D 渲染引擎、URDF 解析器、TF 坐标变换系统、点云或 SLAM 地图渲染器、实时曲线绘制引擎、录制和回放引擎、拖拽面板布局系统或已有标准通信协议的编解码器。优先复用平台原生面板和现成库。验证步骤见 [Web 调试说明](web/README.md)。
