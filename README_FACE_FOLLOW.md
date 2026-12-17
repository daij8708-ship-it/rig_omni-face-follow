# RIG-Arm 纯板端人脸跟随

这份固件为陆吾 RIG-Arm 增加一个语音工具。摄像头取图、人脸检测、选人和五轴轨迹计算均在 ESP32-S3 上完成。跟随功能无需电脑、局域网视觉服务、额外密钥或专用心跳。语音识别和 MCP 调用仍使用原厂配置的联网对话服务。

**版本 `3.8.2-face.2`** 将俯仰范围由 **±11° 扩展到 ±28°**，水平仍为 **±35°**。基于陆吾智能 [LuwuDynamics/rig_arm 3.8.2](https://github.com/LuwuDynamics/rig_arm/tree/40b5d0337e72e301a8fe4a16eb2292a5a5dc30dd)，保留原厂署名和 [Apache License 2.0](LICENSE)。

仓库提供可构建的源码，不分发固件、串口日志或私有配置。下方给出的轨迹与检测数据来自离线测试，不代表实机帧率或机械制动距离。

## 语音使用

完成原厂 BluFi 配网和机械零点标定，把设备置于稳固桌面，清空机械臂活动范围。等开机自检、相机探测和陀螺仪初始化完成，保持原厂交流起姿，关闭遥控、示教和待机微动，然后唤醒语音。

| 用户说的话 | MCP 操作 | 结果 |
|---|---|---|
| 看着我、跟着我、开启人脸跟随、开启人脸跟踪 | `self.arm.face_follow`，`action="start"` | 受理后先静态预检。看见连续的可信目标才内收并跟踪 |
| 现在还在跟着我吗 | `action="status"` | 只查状态、帧数、检出、耗时、内存和停机原因 |
| 别跟了、停止跟随、关闭跟踪 | `action="stop"` | 撤销跟踪、退出视觉线程，按受限轨迹回到交流姿态，验证回读后交还原厂控制 |

`accepted=true` 代表指令已受理。正常结束应看到 `device_state=OFF`、`busy=false`、`camera_active=false` 和 `reason=INTERACTION_RESTORED`。启动前摄像头不可用、舵机自检失败、非标准姿态、正在示教/标定、微动或遥控占用等情况会拒绝接管。重复说启动不会创建第二个任务或延长会话。

**紧急情况请轻触机身或按 BOOT。** 急停撤销后续目标，禁止自动回位。已经发生运动或写入结果不确定时会锁在 `FROZEN`，禁止原厂动作抢回控制。先排查阻碍并确保工作区安全，再按原厂流程重启。语音停止需要语音服务响应，并会产生回位运动。现场验证应安排独立断电手段。

| 状态 | 轨迹和交互 |
|---|---|
| `PREFLIGHT` / `WAIT_FACE` | 校验动态零点、五路实时反馈、姿态和静止窗口。没有首次锁定时保持原位 |
| `ENTRY` / `TRACK_2D` | 每段至少 80 ms，完成十段内收。曝光时刻估计与 20 ms 轨迹推进分离。空闲显示 `happy` |
| `DAMPING` | 已锁定后丢脸的前 2 s 停发新目标，衰减速度状态，保持最后许可位置。显示 `thinking` |
| `SEARCH_FACE` | 2–5 s，只有持续新鲜的空场景才授权温和搜索。以丢失位置为中心、水平参考最大 ±9°，靠边自动裁切。显示 `confused`，重新确认即跟踪 |
| `RETURNING` / `STANDBY` | 持续空场景超过 5 s，受限回中并逆序退出内收，验证原厂起姿。显示 `neutral`，保留视觉任务，重新看见人脸时重做静态预检 |
| `OFF` / `FROZEN` | 正常交还或紧急冻结。视听交互优先显示原厂表情，跟随表情只在空闲时按状态变化提交 |

等待时没有确认人脸不会盲扫。迟到帧或摄像头故障也不能授权扫视或丢脸自动回位。单次会话最长 30 分钟，累计关节与视线运动预算 36,000°。语音会话正常结束不影响本地跟踪，实际网络断开会撤销运动许可。

## 上游选择和移植边界

跟随增强版以陆吾智能的 Arm 专用仓为基线。为避免带入旧版调试配置和本机路径，本仓库从清理后的源码快照开始。原始提交与贡献记录见下表。

| 官方仓库与分支 | 核对的提交 | Arm 板级版本 |
|---|---|---|
| [LuwuDynamics/rig_arm](https://github.com/LuwuDynamics/rig_arm)，`main`，本次基线 | [40b5d0337e72e301a8fe4a16eb2292a5a5dc30dd](https://github.com/LuwuDynamics/rig_arm/commit/40b5d0337e72e301a8fe4a16eb2292a5a5dc30dd)，2026-11-30 | `3.8.2` |
| [LuwuDynamics/rig_omni](https://github.com/LuwuDynamics/rig_omni)，`main`，对照 | [c2b42cd73ef65f5cd2a158d6949f0273869454dc](https://github.com/LuwuDynamics/rig_omni/commit/c2b42cd73ef65f5cd2a158d6949f0273869454dc)，2026-10-01 | `3.8.0` |

- 本分支用 `3.8.2-face.2` 标记派生版本。官方根 CMake 的 `3.7.0` 是未取得板级文件时的兜底值。
- 对照已验收版本，`partitions/16m.csv`、`sdkconfig.defaults`、`main/boards/arm/ik.cc` 相同。保留新上游的开机相机 10 s 探测上限、舵机自检、触摸长按标定、提示音、进度圈、提醒和事件上报。采用原厂触摸/BOOT 回调，跟随接管期间急停优先。
- 原厂 S3 配置选择 NimBLE。将 BluFi 选择与蓝牙主机栈匹配，Arm 专用配置另行开启 PSRAM 任务栈、Hey Kira 唤醒和精简的图像转换。保留官方语音、拍照、表情、示教、蓝牙遥控、激光和 OTA 入口，原厂 25 个板级 MCP 工具均保留。运动与相机由同一套占用状态互斥，避免同时抢写。
- 构建沿用原厂板型选择、应用名、16 MiB 分区和资源布局。Arm 的 CMake 选用原厂随库提供的 `patches/gfx_anim.c`，不覆盖组件管理器下载的源码。组件由 IDF 按锁文件安装。原厂项目的 [Apache 2.0 许可](LICENSE) 和署名见 [README](README.md)。第三方组件、模型与资源保留各自的许可和说明。

## 原理和安全检查

1. **视觉**。相机使用原厂水平镜像、垂直翻转、240×240 RGB565 双帧缓冲。读取高字节在前的像素，逐通道对 2×2 做面积平均，得到 120×120 RGB888，两侧各补 20 像素得到 160×120 输入。拒绝出队时已超过 150 ms 的帧。两级 S8 采用 MSR 候选和 MNP 精排，每帧最多精排 3 个框。除置信度 ≥0.70 外还要检查人脸类别胜出，防止把高置信度背景当成人脸。
2. **选人**。还原到 240×240 视场，中心范围 [8,232]，框宽 14–140 像素。初次优先大脸，历史有效时优先邻近的连续目标。两帧确认，帧龄上限 1.2 s，确认间隔上限 1.5 s。无身份识别、无图库，跟随任务不向外发送图像。
3. **连续控制**。每轴都有带时间戳的编码器历史。插值到曝光时刻后执行 FK，再与图像偏角相加。水平和俯仰各用常速卡尔曼模型估计角度和角速度，预测速度按 0.32 s 时间常数衰减。50 Hz 临界阻尼轨迹使用 `a = 7²(r−θ) − 2×7v`，分别限制速度 25/16 °/s、加速度 85/58 °/s² 和加加速度 1,350/920 °/s³。按各轴真实计数变化和时间间隔规划 SCS009 速度码 12–350，同值位置不重复写入。
4. **机械限位**。水平 ±35°、俯仰 ±28°。每次提交前检查正逆解、量化后姿态/误差、软限位、编码器 [1,1023] 和五轴单步 [8,5,6,4,6] 计数。只有经过核验的原厂交流起姿及其第一步内收允许观察 J5 原厂边缘。回位沿原内收路径逆序退到精确原厂目标。正常停止先释放相机，典型小偏角约 1 s 回位，大偏角或滞后会延长回位时间。未确认的写入不重试。
5. **零点和实时保护**。只接收已从 Flash 读回验证的五轴零点。以原厂 IK 相对偏移推导交流起姿，重新标定会更新会话代次。运行中任一零点或代次变化即硬停。跟随启动预检要求两次 28 样本的稳定窗口相隔至少 1 s，补偿后模长 8.5–11.2 m/s²、角速度低于 15°/s、站立锥 30° 内。锁存当次重力参考，运行时连续 3 个独立样本模长低于 3 或高于 20 m/s²，或角速度达到 250°/s 即硬停。IMU 超过 60 ms 未更新、堵转、真实越界或保护失效同样停机。五轴配对窗口 220 ms，数据不完整时不发新目标，持续 3 s 无有效回读则冻结。
6. **构建隔离**。`esp-dl 3.3.0` 与 `human_face_detect 0.5.0` 使用原始组件及 `-Os`，MSR/MNP 权重随应用放在只读段。编译期只改 ESP-DL 私有目标中的 12 组同名卷积定义和调用，ESP-SR 2.3.1 继续使用自己的偏置 ABI。推理工作区、控制器历史、57,600 字节 RGB 画布和 12,288 字节视觉栈在 PSRAM。仅在推理任务执行模型代码期间将 C++ 分配转到 PSRAM；语音任务使用原有分配策略。原厂机器人任务栈增加至 8,192 字节。内存不足时拒绝接管。

### 俯仰范围与机械净空

跟随角以十段内收后的中心视线为基准。俯仰偏角可达 ±28°，即使水平转到 ±35° 也保留这一范围。它描述机头视线的变化，不能直接当作某一个舵机的转角。十段内收终点、各轴软限位、单步计数上限和速度上限沿用上一版。

- **分配角度**。取俯仰偏角 `d = pitch − 0.30`，所有角以弧度计。用 `u = (d + √(d² + 0.04²) − 0.04) / 2` 平滑衔接抬头和低头。肩角 `J2 = −0.687 + 0.20d + 0.91u`，前臂倾角 `h = 0.85 + 0.13d − 1.12u`，肘角 `J3 = J2 − h`，`J4 = −0.135 × yaw`。由目标视线解析求出 J5 和 J1，再用原厂 IK 和量化后的 FK 复核。抬头时肘部逐渐伸展，为腕关节留出余量。
- **检查范围**。工具末端 z 坐标上界从 234 mm 提至 270 mm，仍要求 x 在 15–55 mm、|y| ≤ 32 mm、z ≥ 190 mm，滚转不超过 6°。编码器量化后还要求 `|sin(J3)| ≥ 0.50`，避开肘部伸直的奇异位形。
- **现场净空**。上述尺寸描述末端参考点，机壳和线束可能伸出这一区域。先检查上方和两侧的障碍物，再从小角度逐步扩大动作。正常停止从大偏角回位比小偏角耗时长，紧急时轻触机身或按 BOOT。

## 构建与复验

在干净检出根目录中使用已激活的 **ESP-IDF 5.5.3**、ESP32-S3 工具链、CMake 和 Ninja。首次构建需要联网获取锁定的公共组件或使用完整的本地组件缓存。`dependencies.arm.lock` 固定本次 Arm 依赖图，`sdkconfig.arm-face` 提供板型、国内语音区域和功能配置。不要把其他板型生成的 sdkconfig 或旧构建目录混进来。以下三条命令只构建和检查应用，不访问设备。

```sh
python tools/build_arm_follow.py
python tools/check_face_follow.py
python tools/check_release_tree.py
```

**Windows 请优先选择较短的实际目录。** 若 Ninja 报 `CreateProcess` 或 `is the command line too long?`，请按[首页的克隆步骤](README.md#快速构建与烧录)将代码检出到盘符根目录附近，再从干净目录构建。组件管理器会把部分映射路径展开为实际路径，单独使用 `subst` 无法解决所有长路径问题。

若检出路径包含中文或空格，在激活 IDF 环境的 PowerShell 中可将上面步骤替换成下面这段。先确认 X 盘空闲。脚本保持映射盘路径，避免部分工具把绝对目录转换为本机代码页。

```powershell
if (Get-PSDrive X -ErrorAction SilentlyContinue) { throw "X is occupied" }
subst.exe X: (Get-Location).Path
if ($LASTEXITCODE) { throw "subst failed" }
Push-Location -LiteralPath ('X:' + [IO.Path]::DirectorySeparatorChar)
try {
    python tools/build_arm_follow.py
    if ($LASTEXITCODE) { throw "build failed" }
    python tools/check_face_follow.py
    if ($LASTEXITCODE) { throw "audit failed" }
    python tools/check_release_tree.py
    if ($LASTEXITCODE) { throw "source check failed" }
} finally {
    Pop-Location
    subst.exe X: /d
}
```

若 Windows 在解包组件时报告深层示例头文件不存在，检查组件缓存的实际路径长度。可以在当前 PowerShell 会话中将 `$env:IDF_COMPONENT_CACHE_PATH` 设为较短、可写的缓存目录，再从干净目录构建。映射项目盘符不会缩短独立的组件缓存路径。

### 仅更新应用

[首页的一步构建与烧录命令](README.md#快速构建与烧录) 适用于 Bash。请先核实设备是 16 MiB RIG-Arm，已有匹配的引导程序、[双 OTA 分区](partitions/16m.csv) 与资源，且当前启动槽为 `ota_0`。ESP-IDF 的 `app-flash` 写入默认应用槽，不会切换活动槽。空白芯片、其他分区表、需要更换资源或当前从 `ota_1` 启动的设备不适用这条命令。参见 [ESP-IDF 分区表说明](https://docs.espressif.com/projects/esp-idf/en/v5.5.3/esp32s3/api-guides/partition-tables.html)。

在 PowerShell 中，若使用上面的映射盘构建，可在 `try` 中所有检查成功后、`finally` 前执行下面的命令。保持供电稳定，清空机械臂活动范围。烧录完成会复位，原厂启动流程可能移动关节。

```powershell
$port = Read-Host '输入已确认的机械臂串口名'
if ($port -notmatch '^COM[1-9][0-9]*$') { throw "Invalid serial port" }
$oldPort = $env:ESPPORT
try {
    $env:ESPPORT = $port
    cmake --build build --target app-flash
    if ($LASTEXITCODE) { throw "app-flash failed" }
} finally {
    $env:ESPPORT = $oldPort
}
```

全新设备如进入标定模式，先按原厂提示标定五轴，再通过 BluFi 配网。更新应用无需清空配网信息或机械零点。

### 离线回归

主机回归请另开本机 C++17 编译器环境，例如 Visual Studio x64 开发者终端或 GCC。使用独立 Python 环境，避免改动 IDF 的 Python 依赖。测试读取本地下载好的 S3 模型和 scikit-image 库内样本，不访问网络、串口或摄像头。

```sh
python -m pip install numpy opencv-python-headless Pillow scikit-image flatbuffers
python tools/test_face_follow.py
```

如需复核自碰撞和机头坐标系，可另取陆吾智能 [luwu_mjlab 的 RIG-Arm 模型](https://github.com/LuwuDynamics/luwu_mjlab/tree/a4f2c08f6de2dbe3d750b2f78ebcde5c90215372/src/assets/robots/rig_arm/xmls)，保持 `rig_arm.xml` 与 `assets/` 的相对位置。假定该仓库与本仓库同级，可在同一主机编译环境中运行以下附加检查。MuJoCo 仅用于离线复核，固件无需引入它。

```sh
python -m pip install mujoco==3.3.7
python tools/test_mesh.py ../luwu_mjlab/src/assets/robots/rig_arm/xmls/rig_arm.xml
```

- 运行 `tools/test_face_follow.py` 时可用 `--only motion` 单独跑控制器，或 `--only vision` 单独验证模型与图像变换。组件缓存不在根目录时，另传 `--components` 指向完整的 `managed_components` 目录。
- 全量链接审计要在本机完整构建后运行。它校验组件原文件清单、编译选项、PSRAM 分配入口、映射文件调用方、ELF 和实际镜像中的卷积指令、嵌入模型、分区表、应用描述符与 SHA-256。
- 已拿到本次交付的 `build/rig-arm.bin` 和 `build/audit.json` 时，可用 `python tools/check_face_follow.py --image-only` 离线检查二者一致性。它不替代链接审计或数字签名。源码扫描需要 Git 检出，覆盖已跟踪文件、未忽略的新文件和应用镜像。编译时间和 ELF 元信息可能随环境变化，重新编译后请采用当次生成的校验值。

## 文件索引

| 范围 | 文件 |
|---|---|
| 构建入口 | `CMakeLists.txt`、`main/CMakeLists.txt`、`main/Kconfig.projbuild`、`main/idf_component.yml`、`sdkconfig.defaults.esp32s3`、`sdkconfig.arm-face`、`dependencies.arm.lock` |
| 原厂服务与互斥 | `main/application.cc`、`main/mcp_server.cc`、`main/boards/arm/` 下的 `arm_board.cc`、`ble_remote_control.cc`、`robot.cc`、`motor.cc`、`ik.h`（接口单位说明）、`version.txt` |
| 传感器和总线 | `main/boards/common/imu.cc`、`main/boards/common/motors/scs_bus.cc`、`scs_bus.h` |
| `main/boards/arm/face_follow/` 视觉与组件 | `components.cmake`、`dl_allocator.h`、`detector.cc`、`detector.h`、`vision.h`、`camera_task.cc`、`camera_task.h` |
| 同目录控制与会话 | `geometry.h`、`safety.h`、`sensors.h`、`tracking.h`、`controller.h`、`return_path.h`、`ownership.h`、`service.cc`、`service.h` |
| 主机测试和审计 | `tests/motion.cpp`、`tests/pixels.cpp`、`tests/vision.py`、`tools/build_arm_follow.py`、`tools/test_face_follow.py`、`tools/test_mesh.py`、`tools/check_face_follow.py`、`tools/check_release_tree.py` |
| 文档 | `README_FACE_FOLLOW.md`、`README_PACKAGE.txt`、`CHANGES_ARM.md`（原厂说明改用相对路径） |

## 本次离线验收记录

| 交付项 | 结果 |
|---|---|
| 编译 | 干净源码导出，`CONFIG_BOARD_TYPE_ARM=y`，ESP32-S3，ESP-IDF v5.5.3，`app` 构建退出码 0 |
| 应用 | `build/rig-arm.bin`，`3.8.2-face.2`，3,982,080 字节（`0x3cc300`） |
| 官方应用槽 | `ota_0` 位于 `0x20000`、`ota_1` 位于 `0x410000`，各 4,128,768 字节。每槽剩 146,688 字节（3.55%），IDF 已提示空间较紧 |
| 静态内部 DRAM | 77,660 字节，其中 `.dram0.data` 47,140、`.dram0.bss` 30,520。运行时任务栈和堆使用量另计 |
| 检测权重 | S8 双模型共 191,248 字节，镜像内只出现一次。ESP-DL 426 个、检测组件 15 个文件逐项通过上游校验 |
| 链接 | 12 组卷积双实现地址分离、调用归属及代表性指令均通过。25 个原厂板级 MCP 注册加 1 个跟随工具均在镜像中 |
| 应用 SHA-256 | `d1b3055e6f732ac98b67512dec48bd29e6d96414c478763444fb8f67561c6dc8` |
| ELF SHA-256 | `ecf0371ea67e723fcfd37bc52dcc547c661063c423195069d28172b58508beab`，匹配应用描述符 |

### 仿真结果

- **轨迹**。三组零点、0.5° 步长、47,799 个双轴网格点通过 FK/IK 与编码器限位，量化后峰值视线误差 0.5256°。再将网格加密到 0.1°，三组共 1,179,783 点全部通过，峰值误差 0.5431°。每 200 ms 一次图像、100 ms 延迟的仿真中，控制器 50 Hz，十段内收首末写入间隔 720 ms。水平 8°、俯仰 4° 的阶跃峰值为 7.460° 和 3.573°，没有越过目标。两轴正反向满幅仿真通过速度、加速度和加加速度断言。
- **边界与回位**。沿水平或俯仰方向比较相邻的 0.5° 网格点，五轴最大变化分别为 [2,2,4,1,2] 计数，J5 最小软限余量 5.0898°，肘角绝对值最小 31.6406°。在 5,040 个 50 Hz 规划周期内，双向满幅目标的规划角超调为 0°，18 次边角回位均到达原厂目标。另用延迟图像驱动卡尔曼闭环，12 段大范围跟踪和 6 次停止回位通过，其中从视觉退出到回位交还控制最长 3.63 s。
- **机械模型**。每组零点取 141×113 个跟随目标，加上交流起姿和十段内收。三组共 47,832 个样本，去重后有 15,943 个量化姿态。MuJoCo 3.3.7 检查 14 对未排除的碰撞体，均未接触。底座与大臂之间的最小模型间隙为 1.261 mm。机头坐标系的单位重力向量与原厂 FK 计算结果的最大分量差为 1.66×10⁻⁷。这些结果覆盖所列离散姿态，未计装配误差、负载变形或外接线束。
- **失锁和停止**。搜索相对位移 −8.321° 至 +8.302°。中途重获、5 s 后回中待机、待机再唤起和异常帧禁止扫视均通过。反向跟踪后正常停止，从相机退出到交还控制用时 1,030 ms。三组零点下分别在预检和十段内收各点触发停止，均回到原厂姿态。另测自动回位最后一步与语音停止同时到达，确认最后一步仅在写入成功后记为完成。另测 J3 下垂 14 计数、舵机响应滞后 250 ms，200/650 ms 两种图像间隔均完成跟踪与回位。
- **保护**。模拟触摸、BOOT、回位中急停、零点变化、重复标定、轴偏差、堵转、断反馈、IMU 过期、异常站姿及连续三样本撞击、失重或狂甩，均阻止后续运动。语音意图幂等、原厂占用、断网和再次启动测试通过。
- **真人图像**。使用 `skimage.data.astronaut` 同一真人照片的四种取景。主机通过原始 S3 模型权重、整数运算参考实现及产品 C++ 图像变换复核，四组均检出 1 张脸，8 组格式或背景对照均无检出。该结果只说明固定样本回归通过，不能据此推断多人真实召回率或真机推理速度。

| 取景 | 还原到 240×240 的中心 | 框宽 × 高 | 人脸分数 |
|---|---|---|---|
| 全图 | (103,54) | 42×52 | 0.8991 |
| 近景 | (127,116) | 86×108 | 0.9998 |
| 中景 | (119,90) | 74×88 | 1.0000 |
| 小脸 | (108,75) | 24×34 | 0.9933 |

**本地复验输出**包括 `build/audit.json`、`build/host/tests.log`、`build/host/vision-reference.json` 和 `build/hygiene.json`。构建输出按原厂规则由 Git 忽略。扫描检查代码和镜像中的已知历史标记、密钥特征、个人绝对路径。原厂配网页的多语言密码标签按完整文件摘要区分，TLS 解析器仅含零结尾的格式名。扫描不对任意二进制数据提供无秘密材料的数学证明。

**首次使用**请先检查标定与静止姿态，确认周围无障碍并能随时切断电源。由现场人员看护，分别验证急停、正常回位、再次启动和语音并发。
