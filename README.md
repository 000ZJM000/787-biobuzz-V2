# FTC 25787 BioBuzz · 787C V2

787C 竞赛机器人的 Java 控制程序。项目提供场地坐标系下的麦克纳姆轮驾驶、Pinpoint 与 Hub IMU 融合定位、小球优先的自动瞄准，以及两套实车校准程序。队伍代码位于 `TeamCode`，FTC Robot Controller 应用入口和 SDK 示例位于 `FtcRobotController`。

## 在 Driver Station 中选择程序

在 TeleOp 列表中查找 `787C V2` 组。

| Driver Station 显示名称 | 用途 |
| --- | --- |
| `01 787C 无头手动` | 场地相对驾驶、航向保持、吸球、自动瞄准和发射 |
| `02 787C 网格打点校准` | 按半场采集试射数据，供手动程序估算转速、俯仰和瞄准方向 |
| `03 787C 底盘PID贝叶斯校准` | 测量或沿用起转补偿 `kS`，搜索并复测转向 PID 参数 |

V2 提供 `AutoTeleOpHandoff` 接口。接入自动阶段程序后，自动程序可在结束前提交位姿和联盟信息，供 TeleOp 在 INIT 阶段恢复。目前 V2 的三个入口均注册为 TeleOp。

## 构建与部署

项目使用 FTC SDK `12.0.0`、Android Gradle Plugin `8.13.2` 和 Gradle Wrapper `9.1.0`。安装 Android Studio 与 Android SDK Platform 30，并使用 JDK 17 或 Android Studio 自带的 JDK 21 运行 Gradle。依赖版本见 `build.dependencies.gradle`，其中包含 PedroPathing 和 FTC Dashboard。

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

代码默认 Hub 标志朝右、USB 口朝上。遥测以场地左后角为原点，显示向右和向前的距离，单位为英寸。正前方为 `0°`，逆时针为正。航向不可用时，底盘会切换为车体相对驾驶。自动瞄准需要有效的航向和位置。

## 手动模式按键

`LB` / `RB` 为左 / 右肩键，`LT` / `RT` 为左 / 右扳机。

| 主手 Gamepad 1 | 动作 |
| --- | --- |
| 左摇杆 / 右摇杆横轴 | 平移 / 转向 |
| `Options` 或 `Back` | 将当前车头方向设为驾驶参考的正前方 |
| `Y` 或单独按 `Start` | 按场地左后角重新锚定整车位姿，操作前先摆正车 |
| `LB` / `RB` / `LT` | 吸球与中转 / 吸球反转 / 中转反转 |
| `A` | 升降铲板 |
| `X` | 开关自动瞄准，运行时默认开启 |
| `RT` | 半扣请求自瞄，深扣请求发射。飞轮达速后才允许开启闸门，自瞄生效时还会检查航向稳定性。按住 `RB` 会取消发射请求 |
| 方向键上 / 下、右 / 左 | 分别增加 / 减少转向 PID 的 `kP`、`kD` |

| 副手 Gamepad 2 | 动作 |
| --- | --- |
| 方向键上下 / 左右、`LB` / `RB` | 分别调整转速、小球俯仰和大球俯仰 |
| `LT` / `RT` | 分别反转吸球电机和中转电机 |
| `A` / `B` | 增加 / 减少飞轮前馈系数 `kF` |
| `X` / `Back` | 切换射表参数模式 / 清除当前射表微调量 |
| `Y` | 重置 Hub IMU 原始航向，同时保持当前场地航向 |
| `Start` + `X` | 保存飞轮设置、红蓝固定参数与转向 PID。射表临时微调量只在本次运行中生效 |

## 校准流程与数据

**网格打点**　每个半场为 3 列 × 6 行。INIT 时用主手左右键选择半场。按 START 后，用方向键选格，把麦轮底盘旋转中心对准地垫中心。车头朝正前方时，可用副手 `Y` 把当前格锚定为 `0°`。主手按下右摇杆可预瞄，扣 `RT` 试射，确认结果后按 `A` 保存。主手 `Y` 切换该格的不可达状态，按下左摇杆查看已保存的记录。

**底盘 PID**　INIT 时用方向键左右选择旋转中心，上下选择是否测量 `kS`。在空旷场地按 START 后，用主手 `A` 运行搜索，或按 `X` 验证当前 PID。搜索期间按 `B` 或拨动摇杆可中止。搜索完成后按 `A` 保存候选参数，按 `B` 保留原参数。

程序优先读取 Robot Controller 上 `FIRST/biobuzz787/` 中的有效 `calibration.json`。共享目录不可写时会使用应用内部目录，具体路径显示在遥测里。首次运行可从 `TeamCode/src/main/assets/biobuzz787/calibration.json` 初始化。随包配置的网格为空，TeleOp 会使用几何瞄准和红蓝固定参数。保存有效格点后，重启 TeleOp 即可读取更新后的射表。

| 文件 | 内容 |
| --- | --- |
| `calibration.json` | 当前几何、目标点、电压补偿、转向 PID、飞轮参数和网格记录 |
| `calibration_backup.json` | 校准主文件备份 |
| `shot_records.json` | 导出的网格点和发射数据 |
| `handoff_state.json` | 自动阶段提交的临时位姿与联盟信息 |

## 源码入口

以下目录位于 `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/v2/`。

| 目录 | 内容 |
| --- | --- |
| `opmode/` | 手动驾驶和比赛操作入口 |
| `calibration/` | 网格打点、转向校准和贝叶斯搜索 |
| `localization/` | Pinpoint 与 Hub IMU 融合定位 |
| `subsystems/` | 麦轮底盘、飞轮、吸球、中转和舵机控制 |
| `shooting/` | 射表模型和底盘瞄准控制 |
| `config/` | 硬件映射、默认参数和校准 JSON 读写 |
| `handoff/` | 从自动阶段接续位姿 |
| `core/` | 控制循环、电压读取和数学工具 |
