[English](README.en.md) | **简体中文**

# FRC 12363 LEOMOTIVE · 2026「REBUILT」机器人代码

![Java](https://img.shields.io/badge/Java-17-ED8B00?logo=openjdk&logoColor=white)
![WPILib](https://img.shields.io/badge/WPILib-2026-6E3496)
![AdvantageKit](https://img.shields.io/badge/AdvantageKit-26.0.2-1D9BF0)
![Phoenix 6](https://img.shields.io/badge/CTRE_Phoenix_6-TalonFX%20%2F%20Pigeon%20%2F%20CANrange-D2222D)
![maple-sim](https://img.shields.io/badge/maple--sim-0.4.0--beta-2EA043)

由 FIRST® Robotics Competition 战队 [**12363 LEOMOTIVE**](https://github.com/LEOMOTIVE-12363) 维护的 2026 赛季（游戏 **REBUILT**）机器人代码。本项目以 **8810 Alphabots 的机器人及其开源代码**为基础，由 LEOMOTIVE 独立维护与改进。技术基础：Java 17 · WPILib 命令式框架 · AdvantageKit TalonFX swerve 模板。

## 统一双模式：Demo 与 Match（比赛）共存

本仓库将原本的演示（demo）与比赛两条代码线合进同一套程序，统一在 **`main` 分支**维护，通过 **Elastic 仪表盘**在运行时切换模式。**首次启动默认进入 Demo 模式**；之后每次切换都会断电保存，重启自动恢复上次选择的模式：

| 模式 | Elastic `Robot Mode` 选项 | 行为 |
|---|---|---|
| **Demo（演示）** | `Demo` | Demo 射球（按 Elastic `Flywheel Speed Limit (%)` 与 `Hood Angle (%)` 出球，不自动转向瞄准）、Demo `Manual`、Demo `IntakeCommand`；LED 灯带主题/动画生效；`Drive` / `Turn` / `Flywheel` 速度限制生效；`Back` / `Start` 切换灯带主题/待机动画；启用视觉定位融合（与 Match 相同）、无自动程序（teleop-only） |
| **Match（比赛）** | `Match` | 比赛射球（基于里程计融合 Limelight 视觉定位、按距离自动计算飞轮转速/Hood 角度并转向瞄准 HUB；按住 RT 射球，非本方 HUB 一侧 RT 跑 `Ferry` 摆渡；按住 X 为省电射球 `Shooting(true)`）、比赛版 `IntakeCommand`；视觉定位启用；自动程序（`Auto Choices`：PathPlanner 自动 + `Block Auto`）可用；**LED 外部灯带与 CANdle 板载灯显示位置可用状态（绿灯=当前位置可射球得分或可把球摆渡传回己方，红灯=不在可射/可传范围内）**，**Elastic 上所有底盘/转向/飞轮限速与 Hood 百分比设置一律不生效**（内部强制按 100% 比例执行） |

切换规则与安全边界：

- **分支模型**：只使用 **`main` 一个长期分支**（也是 GitHub 默认分支）；旧 `demo` 分支已废止并删除，不再按 git 分支区分演示与比赛。日常改动通过短生命周期的功能分支（`feat/`、`fix/`、`docs/`）合入 `main`，合入后删除功能分支。
- 模式选择通过 Elastic 上的 `Robot Mode`（`/SmartDashboard/Robot Mode`，选项 `Demo` / `Match`）进行，并通过 `DashboardSettingsFile`（`/home/lvuser/dashboard-settings.txt`）断电持久化，重启后恢复上次选择。
- **仅允许在机器人 Disabled 时切换模式**。Enabled 状态下改动 `Robot Mode` 会被拒绝，选择框自动退回当前生效模式，并在 `/SmartDashboard/Robot Mode Status` 显示原因。切换瞬间取消所有运行中的命令并复位机构输出。
- 手柄统一使用 `CommandXboxController(1)`（WPILib port 索引 `1`，即 Driver Station 手柄列表第 2 个槽位，索引从 0 开始）。请在 Driver Station 里确认手柄位于该槽位。

## 统一手柄键位（port 1，参照比赛布局键位，部分按键按模式区分功能）

| 按键 | 功能（Demo / Match 差异） |
|---|---|
| 左摇杆 X/Y、右摇杆 X | 场相对平移驾驶 / 旋转（Demo 带直行航向保持与起步转向对齐；Match 为比赛驾驶） |
| **RB（右肩键）按住** | Demo：`Shooting(false)` 演示射球（松键停）；Match：无绑定（不动作） |
| **A 按住** | Demo：`Shooting(true)` 节能演示射球（松键停）；Match：无绑定（不动作） |
| **LT（左扳机）按住** | 吸球 `IntakeCommand`（松键停止） |
| **RT（右扳机）按住** | Demo：Indexer + Feeder 反转吐料（-3V），松开归零；Match：本方 HUB 一侧 `Shooting` 自动瞄准射球 / 非本方区域 `Ferry` 自动瞄准摆渡（松键停止）。松开或 Disable 均强制清零防卡 |
| **LB（左肩键）按住** | Indexer + Feeder + 吸球滚轮全链反转（-3V）吐球，松开归零；Disable 也会强制清零 |
| **X 按住** | Demo：`Manual` 手动机构控制（固定转速/角度参数）；Match：省电（节能）自动瞄准射球 `Shooting(true, ...)`（松键停止） |
| **Y 按下** | Hood 归零 + 吸球臂向外归零（撞硬限位电流检测） |
| **十字键左 按下** | 吸球臂向内归零 |
| **B 按下** | 航向角归 0°（红方 180°）、保持当前位置不变（Disabled 下也可生效） |
| **十字键上 / 下** | Demo：飞轮限速 `Flywheel Speed Limit (%)` ±5%；Match：射球 `kSpeed` 微调 ±0.01 |
| **Back 按下** | 仅 Demo：循环切换 LED 主题（Disabled 下也可切换） |
| **Start 按下** | Demo：循环切换 LED 待机动画（Disabled 下也可切换）；Match：仅仿真模式重置场地（实机无动作） |

> 机构归零（Y、十字键左）属于移动电机的命令，按 FRC 安全规则在 Disabled 下电机不会上电；归零请在机器人 **Enabled（Teleop）且机构周围安全** 时执行。`B` 航向归零只改里程计角度，不动电机，所以 Disabled 下同样可用。

## Elastic 布局（`elastic-layout-1225.json`）

将本文件导入 Elastic（连接 NetworkTables 到机器人或仿真进程）即可看到三个页面：

1. **`DriverDashboard`（主页面，比赛风格）**
   - 左上角大号 **`模式选择 Robot Mode (Demo / Match)`** 选择框、`当前生效模式 Active Mode` 与切换状态提示。
   - **Match Time（比赛时间）**（`/SmartDashboard/Match Time`，由 DS 比赛时间实时写入）、`Match Phase`、`Alliance`、`Robot Enabled`、`Shift` 时间与 Shift 剩余时间。
   - `Auto Choices` 自动选择、`drumReady` / `hoodReady` / `aimReady` 指示、`Field` 场地视图、`BlockAuto` 各段选择器与 Drum 转速显示。
2. **`Demo`（专门演示板块）**
   - 模式选择框与比赛时间。
   - 所有 Demo 专属参数：`Drive` / `Turn` / `Flywheel` 速度限制（%）、`Hood Angle (%)`、`Force Feed Timeout (s)`、`LED Brightness (%)` 及对应的生效百分比只读显示。
   - `LED Pattern` / `LED Idle Effect` 选择器、LED 状态/驱动信息，以及 `Robot Action` / `Feed Allowed` / `Feed Blocked Reason` / Drum 转速等演示操作面板。
   - 注意：切到 Match 模式后，此页上的速度/飞轮/Hood 限制**不再生效**（面板上的 `Effective ...` 会显示 100%），LED 状态显示 `Green` / `Red`（或亮度为 0 时的 `Off`）。Match 绿灯条件见 `MatchShotReadiness`：机器人 Enabled、在本方 `ALLIANCE ZONE` 内（不在挡网/中立区一侧，符合 G407）、到 HUB 距离在标定表范围（2.118–5.06 m）内、飞轮实测转速在当前距离目标转速 ±1.0 rot/s 内、Hood 角度到位、朝向 HUB 在瞄准容差内且底盘停稳；其余条件为红灯（Disabled 也亮红灯，方便检查接线）。同时发布 `/SmartDashboard/LED Shot Ready` 与 `LED Shot Blocked Reason`。
3. **`LED Preview`** — 主题配色与动画独立预览（不受实灯亮度或 Match 关灯影响，仅作配色比较）。

## 构建、部署与仿真

```bash
./gradlew build          # 编译 + spotless 格式检查 + 全部 JUnit 测试
./gradlew spotlessApply  # 自动格式化（Google Java Format / JSON / Gradle）
./gradlew simulateJava   # 桌面仿真（maple-sim 物理）
./gradlew deploy         # 部署到 roboRIO（请先确认机器处于安全可部署状态）
```

本机终端若没有全局 Java，请使用 WPILib 自带 JDK 17：
```bash
JAVA_HOME=$HOME/wpilib/2026/jdk ./gradlew build
```

## 代码架构

- `src/main/java/frc/robot/RobotContainer.java` — 统一容器：共享硬件子系统单例、port 1 统一键位、`Robot Mode` 选择器与 Disabled 切换保护、按模式设置底盘默认命令 / Hood 默认命令 / 视觉开关。
- `src/main/java/frc/robot/commands/...`（不含 `match` 子包）— **Demo 线命令与逻辑**（`Shooting`、`Manual`、`IntakeCommand`、`DriveCommands` 航向保持等）。
- `src/main/java/frc/robot/commands/match/...` — **Match（比赛）命令集**，独立子包隔离，内部相互引用（`Shooting` 自动瞄准、`Ferry`、`AutoCommands`、`BlockAutoBuilder` 等）。
- `src/main/java/frc/robot/subsystems/` — 共用子系统单例（`drive`、`Drum`、`Hood`、`LED` 等）与 `vision/Vision`（Demo 与 Match 均启用视觉定位融合）。`Drive` 与 `DashboardControls` 在底层根据模式决定是否施加 Dashboard 限速与起步对齐；`LED` 在 Match 模式输出红/绿可发射指示（规则在 `util/MatchShotReadiness.java`）且不改动已保存的主题选择。
- `src/main/java/frc/robot/util/DashboardControls.java` — 限速/参数持久化与 Demo/Match 门控（`isDemoMode()` / `isMatchMode()` / `setDemoMode()`）。
- `src/test/java/frc/robot/UnifiedModeIntegrationTest.java`、`util/DashboardControlsModeTest.java` — 双模式集成与门控/持久化测试。

## 致谢与参考

- [FRC 8810 Alphabots](https://github.com/Alphabots-8810/8810-2026-offseason) — 本项目所基于的原始机器人与上游代码
- [WPILib](https://docs.wpilib.org) · [AdvantageKit](https://docs.advantagekit.org) / [Mechanical Advantage](https://github.com/Mechanical-Advantage) · [maple-sim](https://github.com/Shenzhen-Robotics-Alliance/maple-sim)
- [CTRE Phoenix 6](https://v6.docs.ctr-electronics.com) · [PathPlanner](https://pathplanner.dev) · [Choreo](https://choreo.autos) · [Autopilot](https://github.com/therekrab/autopilot) · [Elastic Dashboard](https://github.com/Gold872/elastic-dashboard)

## License

MIT（见 `LICENSE`；另含 WPILib 与 AdvantageKit 各自许可）。
