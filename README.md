# FTC 25787 BioBuzz · 787C V2

787C 竞赛机器人的 Java 控制程序。项目提供麦克纳姆轮无头驾驶、Pinpoint 与 Hub IMU 定位、八段 PedroPathing 实验自动、两条红方路线自动，以及网格、底盘 PID 和飞轮电压三套实车校准程序。队伍代码位于 `TeamCode`，FTC Robot Controller 应用入口和 SDK 示例位于 `FtcRobotController`。

## 在 Driver Station 中选择程序

在 Driver Station 的相应列表中查找 `787C V2` 组。独立的 `Aim + Driver + Tuner` 位于 `Competition` 组。

| Driver Station 显示名称 | 列表 | 用途 |
| --- | --- | --- |
| `01 787C 无头手动` | TeleOp | 场地相对驾驶、航向保持、吸球、发射和副手半场正交对齐 |
| `02 787C 网格打点校准` | TeleOp | 按半场采集试射数据，供射表估算转速、俯仰和瞄准方向 |
| `03 787C 底盘PID贝叶斯校准` | TeleOp | 测量或沿用起转补偿 `kS`，搜索并复测转向 PID 参数 |
| `04 787C 飞轮12V电压补偿校准` | TeleOp | 飞轮电压扫描、闭环校验、12V PID 搜索和实时转速测试 |
| `05 787C 实验自动 Experimental` | Autonomous | 执行 PP 路线、吸球和定点发射，并向手动阶段提交位姿 |
| `AutoRed1rudongdown` | Autonomous | 执行同名 PP 路线，控制底盘并保存接续位姿 |
| `AutoRed1rudongup` | Autonomous | 执行同名 PP 路线，控制底盘并保存接续位姿 |
| `Aim + Driver + Tuner` | TeleOp | 独立 Teleop01，主手 LT 请求射表瞄准，RT 独立发射，副手调参 |

三个自动入口均预选 `01 787C 无头手动`。自动程序通过 `RobotStateStorage` 的静态内存和 `AutoTeleOpHandoff` 保存位姿，手动阶段优先继承 Pinpoint 当前位姿，检测到硬件归零后可使用已存位姿恢复。接续适用于 Robot Controller 进程持续运行期间，INIT 页面显示恢复状态。三个自动入口均按红方发布接续信息。

## 构建与部署

项目使用 FTC SDK `12.0.0`、Android Gradle Plugin `8.13.2` 和 Gradle Wrapper `9.1.0`。安装 Android Studio 与 Android SDK Platform 30，并使用 JDK 17 或 Android Studio 自带的 JDK 21 运行 Gradle。依赖版本见 `build.dependencies.gradle`，其中包含 PedroPathing `revhub:3.0.2` 和 FTC Dashboard `0.6.0`。当前版本已使用 JDK 21 成功构建 Debug APK。

```sh
git clone https://github.com/000ZJM000/787-biobuzz-V2.git
cd 787-biobuzz-V2
```

1. 在 Android Studio 中打开包含 `settings.gradle` 的项目根目录，等待 Gradle Sync 完成。
2. 选择 `TeamCode` 运行配置，将 Robot Controller 应用部署到能被 ADB 识别的 Control Hub 或 Robot Controller 手机。
3. 在 Robot Controller 的硬件配置中核对下面的设备名称，连接 Driver Station，选择 `01 787C 无头手动` 并按 INIT。
4. 若没有自动阶段的位姿记录，将车摆在场地左后角，车头朝场地正前方。如果需要放弃有效的自动接续，先摆好车，再在 INIT 阶段按任一手柄的 `B`。确认遥测上的定位状态和位姿后按 START。手动程序启动后飞轮会自动升速，请保持机构周围清空。

也可以在根目录直接构建 Debug APK。终端需能找到 Java 和 Android SDK。

```powershell
.\gradlew.bat :TeamCode:assembleDebug
```

```sh
./gradlew :TeamCode:assembleDebug
```

APK 输出到 `TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`。

`TeamCode/build.gradle` 中的 `syncExperimentalPpRoute` 任务将 `PP/` 下所有 `*.pp.json` 同步到 APK 的 `pp/` 目录。构建要求同时具备 `Experimental.pp.json`、`AutoRed1rudongdown.pp.json` 和 `AutoRed1rudongup.pp.json`。修改 PP 文件后，重新构建并部署即可更新自动路线。

### 硬件配置名称

下表的名称来自 `RobotConfig.java`。带前导零的名称需要完整输入，例如 `00` 和 `s01`。

| 硬件 | 配置名称 |
| --- | --- |
| 左前、左后、右前、右后麦轮电机 | `0`、`1`、`2`、`3` |
| 主飞轮（带编码器）、从飞轮 | `00`、`01` |
| 吸球电机、中转电机 | `02`、`03` |
| 小球闸门、大球闸门 | `s01`、`s1` |
| 小球俯仰双舵机、大球俯仰舵机 | `s2`、`s3`、`s0` |
| 右铲板、左铲板 | `s00`、`s02` |
| goBILDA Pinpoint、Hub IMU | `pinpoint`、`imu` |

代码默认 Hub 标志朝右、USB 口朝上。遥测以场地左后角为原点，显示向右和向前的距离，单位为英寸。正前方为 `0°`，逆时针为正。航向不可用时，底盘会切换为车体相对驾驶。当前 Pinpoint 偏移为 X `-84 mm`、Y `-160.875 mm`，Hub 航向混合权重默认为 `0.0`，具体定位状态以遥测为准。

## 手动模式按键

`LB` / `RB` 为左 / 右肩键，`LT` / `RT` 为左 / 右扳机。

以下按键对应 `01 787C 无头手动`。默认全场使用 `3600 RPM`、小球俯仰 `0.47`、大球俯仰 `0.15`。副手可以调整参数或切换射表。底盘采用手动转向、航向保持和副手半场正交对齐。

| 主手 Gamepad 1 | 动作 |
| --- | --- |
| 左摇杆 / 右摇杆横轴 | 平移 / 转向 |
| `Y` | 将当前车头方向设为无头驾驶的正前方 |
| 单独按 `Start` | 按场地左后角重新锚定位姿，操作前先摆正车 |
| `LB` / `LT` | 吸球与中转 / 中转反转 |
| `RB` | 飞轮达速后立即进入发射，持续按住可保持供球 |
| `A` | 升降铲板 |
| `RT` | 扣至 `0.85` 以上且飞轮达速稳定 `0.10 秒`后发射，保持在 `0.50` 以上可持续供球 |

| 副手 Gamepad 2 | 动作 |
| --- | --- |
| 方向键上下 / 左右、`LB` | 分别调整转速、小球俯仰和降低大球俯仰 |
| 按住 `RB` | 按触发时所在半场对齐后部发射方向，右坐标小于 `72 in` 时朝场地左侧，大于等于 `72 in` 时朝场地右侧 |
| `LT` / `RT` | 分别反转吸球电机和中转电机 |
| `A` / `B` | 增加 / 减少旧版飞轮前馈系数 `kF`，已启用 04 标定电压模型时使用标定曲线 |
| `X` / `Back` | 切换射表参数模式 / 清除当前射表微调量 |
| `Y` | 重置 Hub IMU 原始航向，同时保持当前场地航向 |
| `Start` + `X` | 保存飞轮设置和固定转速、俯仰参数。射表临时微调量只在本次运行中生效 |

独立的 `Aim + Driver + Tuner` 使用主手 `LT > 0.50` 请求 V2 射表瞄准，并在有模型时应用预测转速和俯仰。主手 `RT` 按达速条件独立控制发射，`RB` 可在达速后立即发射，`LB` 控制吸球与中转。副手方向键和肩键用于转速、俯仰调参。具体定位、射表和瞄准状态显示在遥测中。

## 实验自动与路径文件

选择自动程序后，按 INIT，依照遥测中的 PP 起点摆车，保持静止直到校零和起点锚定完成，再按 START。PP 坐标为 `X` 向右、`Y` 向前，单位为英寸。适配器将 PP 航向转换为 V2 航向，转换关系为 `PP heading = V2 heading + 90°`。起点航向和路线段数以 INIT 页面为准。

`AutoRed1rudongdown` 与 `AutoRed1rudongup` 各加载同名的一段 PP 路线，通过 `RouteOnlyPedroAuto` 执行底盘跟随和位姿接续。机构动作集中在 Experimental 实验自动中。

当前代码按以下顺序执行八段路线。

| 阶段 | 动作 |
| --- | --- |
| Path 1 前 | 飞轮升速，达速后中转反转预处理，再以吸球和中转功率 0.8 累计供球 1.5 秒，总时限 4 秒 |
| Path 1 | 行进时吸球，末端以默认功率 0.6 向前冲 0.6 秒 |
| Path 2 → 3 | 连续衔接并预转飞轮，在 Path 3 末端停留射击 |
| Path 4 | 四分之一路程处降铲，末端以默认功率 0.8 向前冲 0.6 秒吸球，再延续吸球 0.5 秒 |
| Path 5 | 四分之一路程处抬铲，行进时预转飞轮，末端停留射击 |
| Path 6 | 根据剩余路程和速度估计到达时间，预计距末端约 0.4 秒时降铲，末端重复前冲吸球与延续吸球 |
| Path 7 | 起点抬铲并预转飞轮，末端停留射击 |
| Path 8 | 关闭供球和飞轮，完成收尾路线 |

自动发射采用 PP 规划航向，默认使用 `3600 RPM`、小球俯仰 `0.47`、大球俯仰 `0.15`。开闸前的中转反转预处理默认为 `0.10 秒`。Path 3、5、7 的末端射击窗口读取 PP 的 `waitAfterMs`。前冲、供球和总运行时限等参数集中在 `RobotConfig.java` 的 `AUTO_*` 字段中，总运行时限默认 `29.5 秒`。Pedro 跟随速度、制动和航向参数集中在 `PEDRO_*` 字段中。

## 校准流程与数据

**网格打点**　02 程序全程使用主手手柄，每个半场为 3 列 × 6 行。INIT 时用左右键选择半场。按 START 后默认进入调参试射模式，飞轮持续热转，`Back` 可切换热转状态。

| 主手按键与模式 | 动作 |
| --- | --- |
| `X` | 切换选格模式与调参试射模式 |
| 选格模式方向键 / `A` | 移动格子 / 确认格子并返回调参 |
| 选格模式 `Y` | 标记或解除当前格不可达 |
| 调参模式方向键上下 / 左右 | 小球俯仰 / 大球俯仰，每次变化 `0.005`，支持长按连调 |
| 调参模式 `LB` / `RB` | 转速每次减少 / 增加 `5 RPM`，支持长按连调 |
| 右摇杆横轴 / 左摇杆横轴 | 底盘转向 / 慢速微调转向 |
| 调参模式 `Y` | 将当前朝向设为场地正前 `0°`，锚定当前格心 |
| 按下右摇杆 | 按射表自动预瞄 |
| `RT` / `A` | 扣至 `0.85` 开始试射，松至 `0.50` 以下结束，随后按 `A` 保存试射记录 |
| `LT` / `Back` + `LT` | 吸球与中转 / 反转退球 |
| 按下左摇杆 | 打开或关闭记录查看界面 |

选格后将麦轮底盘旋转中心摆到对应地垫中心，再进行调参和试射。02 的飞轮使用 `Teleop01ShooterLogic` 中的 PD + kF 控制、转速滤波和达速锁存，供球功率为吸球 `1.0`、中转 `0.9`。试射还会等待航向就绪，满足条件持续 `0.10 秒` 后开启闸门。

**底盘 PID**　INIT 时用方向键左右选择旋转中心，上下选择是否测量 `kS`。在空旷场地按 START 后，用主手 `A` 运行搜索，或按 `X` 验证当前 PID。搜索期间按 `B` 或拨动摇杆可中止。搜索完成后按 `A` 保存候选参数，按 `B` 保留原参数。

**飞轮 12V 电压补偿**　04 程序仅使用主手手柄。清空弹仓和发射通道，确认 `00` 编码器和电池电压遥测后按 START。按 `A` 开始 3–12V 的八档电压扫描和六点闭环校验，拟合成功后立即保存电压曲线。随后可按 `A` 运行 12V PID 贝叶斯搜索，结果页面按 `A` 保存候选 PID。各阶段按 `B` 可跳过或中止。实时测试阶段按住 `RT` 起转，方向键上下每次调整 100 RPM，按 `B` 退出。

`ShooterMechanism` 的标定控制使用 `V = kS + kV × r + kQ × r²` 计算前馈电压，其中 `r = 目标 RPM / refRpm`，再结合 12V PID 和实际电池电压计算输出。随包默认配置中的 `voltageModelCalibrated` 为 `false`。V2 手动与实验自动启动时会加载已保存的标定模型，02 打点与独立 Teleop01 使用各自的 PD + kF 飞轮控制路径。

程序优先读取 Robot Controller 上 `FIRST/biobuzz787/` 中的有效 `calibration.json`。共享目录不可写时会使用应用内部目录，具体路径显示在遥测里。首次运行可从 `TeamCode/src/main/assets/biobuzz787/calibration.json` 初始化。校准文件使用 schema 3，加载旧版本时会修正旧的 Pinpoint Y 偏移。随包配置的网格为空，手动程序默认使用固定参数，按副手 `X` 可切换射表。保存有效格点后，重启程序即可读取更新后的模型。

根目录 `测点/shot_records.json` 和 `测点/shot_records-2.json` 保存两份测点导出存档，可用于复盘和对照。运行中的网格模型读取主校准文件中的 `gridCalibration`。

`ShotModel` 从已记录的发射方向拟合虚拟目标点，按旋转后的小球发射位置进行高斯与反距离加权插值，估算转速、俯仰和方向修正。单半场数据可沿场地右坐标 `72 in` 中线镜像使用，两侧各具备至少四个有效格点时分别建模。邻近格点优先参与二维插值，远处采用按射距加权的外推。遥测显示当前模型和拟合目标，实际命中效果需要实车校准确认。

| 文件 | 内容 |
| --- | --- |
| `calibration.json` | 当前几何、目标点、电压补偿、转向 PID、飞轮电压曲线、12V PID、搜索历史和网格记录 |
| `calibration_backup.json` | 校准主文件备份 |
| `shot_records.json` | 导出的网格点和发射数据 |

## 源码入口

项目根目录中的 `PP/` 保存自动路线，`gradle/` 和 `gradlew*` 提供构建入口。以下队伍代码目录位于 `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/v2/`。

| 目录 | 内容 |
| --- | --- |
| `opmode/` | V2 手动、独立 Teleop01、Experimental 和两条红方路线自动入口 |
| `auto/` | PedroPathing 路线加载、定位适配、底盘适配和跟随参数 |
| `calibration/` | 网格打点、转向 PID、飞轮电压校准和贝叶斯搜索 |
| `localization/` | Pinpoint 与 Hub IMU 融合定位 |
| `subsystems/` | 麦轮底盘、飞轮、吸球、中转和舵机控制 |
| `shooting/` | 射表插值与镜像模型、底盘瞄准、自动发射和 Teleop01 共用发射逻辑 |
| `config/` | 硬件映射、默认参数、校准 JSON 读写和跨 OpMode 位姿存储 |
| `handoff/` | 从自动阶段接续位姿 |
| `core/` | 控制循环、电压读取和数学工具 |
