# aka-rk3588 网球机器人

这是运行在 RK3588/Orange Pi 上的 C++ 用户态程序，用于摄像头采集、RKNN YOLOv8 网球识别、桶识别、底盘控制和机械臂控制。

当前工程同时保留两套硬件路径：

- 旧 aka-rk3588：差速底盘 + ZP10D 机械臂。
- 当前 LeKiwi/Feetech：三轮全向底盘 + STS3215 机械臂。

当前 Orange Pi 设备使用 LeKiwi/Feetech 路径：

```text
Feetech 总线：/dev/ttyACM0
机械臂电机：1-6
底盘电机：7-9
默认模型：models/tennis.rknn
校准文件：config/lekiwi_calibration.json
抓取调参文件：config/lekiwi_pick_config.txt
```

完整中文说明书见：

```text
docs/lekiwi_user_manual.md
```

## 直接使用双客户机运行包

已有可直接安装的双客户机 AArch64 运行包，包含从现有板卡复制的感知程序、真实
运行库、模型和启动脚本，无需在本机编译。下载文件、安装位置和 Zephyr 启动步骤见
[双客户机运行包说明](packages/README.md)。

本机交叉编译结果目前不作为该发布包的程序来源。需要更新程序时在板卡上编译，
完成运行验证后再打包；现有系统镜像和 Zephyr 镜像沿用原配置。

## 编译

从仓库根目录执行。脚本在 AArch64 主机上原生构建，在其他架构上使用
`aarch64-linux-gnu` 工具链交叉构建：

```bash
./build_rk3588.sh -b Release -l INFO
```

构建同时在 `build/dual-runtime/` 生成可直接安装到客户机根文件系统的双客户机运行包：

```text
dual-runtime/
├── bin/tennis-perception
├── lib/librknnrt.so
├── models/tennis.rknn
├── config/lekiwi_calibration.json
├── config/lekiwi_pick_config.txt
├── config/lekiwi_pick_park_config.txt
├── run_dual_pick.sh
├── run_dual_pick_ci_once.sh
├── run_dual_pick_demo_once.sh
└── SHA256SUMS
```

`SHA256SUMS` 校验二进制、运行库、模型和启动脚本；`config/` 中的文件是每台机器人
可独立调整的现场配置，因此不纳入不可变文件校验。

客户机 rootfs 仍需提供兼容的 `libuvc.so.0`、`libturbojpeg.so.0`、C/C++ runtime 和
USB 支持。Linux 客户机还需要由其内核发布包提供匹配 `uname -r` 的 `axvisor.ko`。

## 视觉单独测试

该命令只启动摄像头和识别，不初始化底盘和机械臂：

```bash
./run_vision_once.sh
./run_vision_once.sh models/tennis.rknn 0
```

输出文件：

```text
capture.jpg
result.jpg
```

## AxVisor 双客户机完整捡球

在 Linux/StarryOS+Zephyr 双客户机场景中，Linux/StarryOS 运行摄像头和 RKNN 感知，Zephyr 通过
IVC 接收结果并独占 UART6、底盘和机械臂。必须先用配套 TGOSKits 配置启动两台客户机，
再从已安装的双客户机运行包根目录执行：

```bash
./run_dual_pick.sh
```

脚本默认使用摄像头 0、`RKNN_CORE_MASK=0`，通过 IVSHMEM 发送每帧结果。每 60 条结果打印
一次帧率和最新识别状态，默认关闭每秒流水线诊断心跳。它与已经运行的 Zephyr 控制客户机
共同构成完整的找球、抓球、找桶和放球流程。

持续运行使用不带参数的 `run_dual_pick.sh`；CI 入口必须通过 `--min-fps` 显式指定
门槛，不根据客户机类型自动选择。首次有限验收必须
架空车轮并确认机械臂范围安全，然后执行：

```bash
./run_dual_pick_ci_once.sh --min-fps 28
```

Linux + Zephyr 与 StarryOS + Zephyr 使用同一个启动入口，并分别链接对应的 IVSHMEM 后端。

每次启动时，感知客户机还会读取本机的 `config/lekiwi_calibration.json` 和
`config/lekiwi_pick_config.txt`，把校准后的机械臂姿态和控制参数分成 9 条消息发送到
同一个 `robot-ivc`。Zephyr 每收到一条即反向确认，全部校验并原子应用后才启动 HOME
和视觉控制。成功标志为 `ROBOT_CONFIG_APPLIED` 与 `IVSHMEM_BIDIRECTIONAL_PASS`。感知
程序退出后，Zephyr 的输入看门狗会发出底盘停止命令；在允许重新配置的状态下，控制端
可重新等待 publisher。FAULT 状态不提供通用自动恢复，具体边界见下述控制流程文档。

该脚本使用真实摄像头和 RKNN 测量两个 10 秒性能窗口。tgoskits 的各自 board TOML
通过命令参数传入门槛：Linux+Zephyr 和 StarryOS+Zephyr 均为 28 FPS。
CI 脚本只检查感知客户机的两个 `STARRY_ROBOT_CI_PERF_WINDOW`、同配置会话的
`ROBOT_CONTROL_DONE ... status=ok cycles=1 checks=31`、
`STARRY_ROBOT_CI_DONE perf=pass`（至少 62000 ms）、清理后的唯一
`DUAL_PICK_APPLICATION_PASS` 和进程退出码，不依赖 Zephyr 端日志。
感知程序在发送 62 秒场景后，通过原 IVC 查询 Zephyr 的控制结果，最多等待 10 秒；
只有动作周期结束、机械臂终点反馈、三轮双向速度及最终停车反馈通过且无故障才确认完成。
缺少确认、旧会话确认、控制失败、超时或非零退出均失败。BEGIN 启动握手最多等待
90 秒，配置完成后才开始性能计时；普通运行仍为 `./run_dual_pick.sh`。
CI 已包含真实轮子位置与速度反馈；它不证明真实夹球、地面行驶、识别准确率或硬件急停。
普通运行与 CI 的区别、失败判据及验证边界统一见
[双客户机控制流程与 CI 完成协议](docs/dual-ci-control-result.md)。

无参单轮演示使用 `./run_dual_pick_demo_once.sh`。它要求摄像头实际识别到网球，
走完模拟抓放流程并检查停车和控制回执。帧率供观察。演示使用
`config/lekiwi_pick_config.txt`，与持续运行和常规 CI 一致。

Linux + Zephyr 短 CI 使用 `./run_dual_pick_ci_once.sh --pick-park --min-fps 28`。
它读取 `config/lekiwi_pick_park_config.txt`，模拟夹取后收臂并确认三轮零速，
控制回执预期为 `cycles=0 checks=126`。收臂前确认所用标定与板上机构一致。

运行时默认每累计 60 条结果应看到：

```text
STARRY_PERCEPTION_STATUS results=... window_s=... inference_fps=... ivc_fps=... sent=... dropped=... seq=... frame=... ball_visible=... ball_confidence_milli=... ball_center=... ball_box=... bucket_visible=... bucket_center=... bucket_box=...
ZEPHYR_CONTROL_STATUS messages=... window_s=... rx_fps=... control_fps=... coalesced=... seq=... received=... processed=... invalid=... state=...
```

两个入口固定每 60 条结果输出一次状态，并关闭逐秒流水线心跳。需要其他诊断参数时
直接运行感知程序，不通过这两个固定入口。完整链路正常时，三个帧率应接近且
`dropped=0`。详细说明见
`AKA_RK3588_MODIFICATIONS.md` 和 TGOSKits 的 `dual-starry-zephyr/README.md`。

Zephyr 控制应用的构建、产物、运行日志和测试方法见：

```text
zephyr/orangepi_robot_control/README.md
```

## Feetech 总线测试

```bash
./build/tennis test-feetech /dev/ttyACM0 scan
./build/tennis test-feetech /dev/ttyACM0 read
./build/tennis test-feetech /dev/ttyACM0 torque-off
```

Linux/Starry 共用 rootfs 验证时优先使用 `auto`，程序会先尝试 userspace libusb
CDC 后端，失败后再回退到 `/dev/ttyACM0`：

```bash
./build/tennis test-feetech auto scan
./build/tennis test-new-arm auto calib-check
```

用途：

- `scan`：扫描 1-9 号电机是否在线。
- `read`：读取电机当前位置、电压、温度。
- `torque-off`：关闭扭矩，便于手动移动机械臂。

## 底盘测试

每个动作会短暂执行，然后自动停止：

```bash
./build/tennis test-base /dev/ttyACM0 forward 0
./build/tennis test-base /dev/ttyACM0 backward 0
./build/tennis test-base /dev/ttyACM0 left 0
./build/tennis test-base /dev/ttyACM0 right 0
./build/tennis test-base /dev/ttyACM0 rotate-left 0
./build/tennis test-base /dev/ttyACM0 rotate-right 0
./build/tennis test-base /dev/ttyACM0 stop
```

## 机械臂校准

第一次使用或更换机械臂结构后需要校准：

```bash
./build/tennis test-new-arm /dev/ttyACM0 calibrate
```

校准流程会要求操作者把所有机械臂关节依次转到安全两端。程序记录每个关节的 `range_min/range_max`，并写入：

```text
config/lekiwi_calibration.json
```

检查校准文件：

```bash
./build/tennis test-new-arm /dev/ttyACM0 calib-check
```

如果没有有效校准文件，机械臂命令和完整 LeKiwi 闭环会拒绝运行。

## 机械臂测试

```bash
./build/tennis test-new-arm /dev/ttyACM0 pos
./build/tennis test-new-arm /dev/ttyACM0 grab
./build/tennis test-new-arm /dev/ttyACM0 ik-pick
./build/tennis test-new-arm /dev/ttyACM0 ik-put
./build/tennis test-new-arm /dev/ttyACM0 release
./build/tennis test-new-arm /dev/ttyACM0 show
./build/tennis test-new-arm /dev/ttyACM0 torque-off
```

用途：

- `pos`：移动到初始/待机姿态。
- `grab`：执行旧的语义抓取动作。
- `ik-pick`：执行当前闭环使用的逆运动学抓取序列，用于单独调试抓球位置。
- `ik-put`：执行高位悬停、慢速下降、放球、抬升和收臂的完整放球序列。
- `release`：打开夹爪放球。
- `show`：抬起展示姿态。
- `torque-off`：关闭机械臂扭矩。

夹爪单独测试：

```bash
./build/tennis test-new-arm /dev/ttyACM0 set arm_gripper 60
./build/tennis test-new-arm /dev/ttyACM0 set arm_gripper 0
```

当前实测：

```text
arm_gripper 60：打开
arm_gripper 0：完全关闭
```

## 抓取调参

抓取参数文件：

```text
config/lekiwi_pick_config.txt
```

修改该文件后不需要重新编译，重新执行命令即可生效。

完整演示“寻找并靠近桶 → 停车 → 机械臂放球 → 撤离”一次后自动退出：

```bash
./run_bucket_place_demo.sh
```

演示模式不经过找球和抓球，启动时保留夹爪当前位置，并先平滑进入 CARRY。夹爪内
有球时会实际释放球；首次调试应取出球，空载确认停车距离和机械臂轨迹。

推荐先单独测试机械臂抓取：

```bash
./build/tennis test-new-arm /dev/ttyACM0 ik-pick
```

放球必须分阶段确认，确认前两步不会碰桶后再执行完整循环：

```bash
./build/tennis test-new-arm /dev/ttyACM0 config-check
./build/tennis test-new-arm /dev/ttyACM0 task carry
./build/tennis test-new-arm /dev/ttyACM0 task place-approach
./build/tennis test-new-arm /dev/ttyACM0 task place-release
./build/tennis test-new-arm /dev/ttyACM0 task place-cycle
```

`place_id1_deg`～`place_id5_deg` 是精确的桶内最终释放姿态；其中 ID2、ID3、ID4
可直接按实机需要设置，不再经过 IK 偏移换算，也不会影响固定的高位接近姿态。
前后距离优先通过 `bucket_stop_size_px` 调整；桶中心精调使用
`bucket_center_tolerance_px`，距离和中心连续满足 `bucket_stable_frames` 帧后才放球。
机械臂、夹爪以及接近球和桶的速度统一由 `motion_speed_level` 控制：1调试、2稳定、
3快速、4极速。当前4档对应普通机械臂50°/s、HOME 25°/s、夹爪60°/s；
接近球远速65、接近桶远速70，目标附近分别降到20和25。
控制器按50ms绝对周期和真实时间S曲线运行，即使通信延迟，单周期命令仍限幅，不会
突然加速追赶。启动时从未知姿态回HOME仍保持25°/s安全上限。

常用调参规则：

- 夹爪伸过球：减小 `grab_forward_offset_cm`。
- 夹爪够不到球：增大 `grab_forward_offset_cm`。
- 夹爪偏左/偏右：调整 `grab_lateral_offset_cm`，正数向左、负数向右。
- 夹爪过低/过高：调整 `grab_height_offset_cm`，正数升高、负数降低。
- 夹球俯仰角不合适：每次调整 `grab_pitch_offset_deg` 约 `5` 度。
- 位置偏移单位为厘米，每次建议只改 `0.5`。
- `PICK_BALL done` 日志会同时打印夹爪反馈和抓取后视觉复核。只有 `gripper_hold=yes` 且 `ball_visible=no` 时，最终 `holding` 才会是 `yes`。

完整闭环中，如果第一次没有夹住，程序不会去找桶。抓取动作结束后会重新取一帧图像：如果球仍在视野内且仍处于 `BALL_READY` 区域，立即使用下一组小偏移再次抓取；如果球还在视野内但不再满足抓取条件，则先回到追球状态重新视觉对准。

```text
(0, 0)
(-0.5, 0)
(-1.0, 0)
(-1.5, 0)
(-2.0, 0)
(+1.0, 0)
(0, -1.0)
(0, +1.0)
(-1.5, -1.0)
(-1.5, +1.0)
```

这两个数依次是前后、高度偏移，单位也是厘米。如果某次偏移夹住了球，程序会把
成功的偏移写回 `config/lekiwi_pick_config.txt`。如果所有偏移都失败，程序会重新
从第一组参数开始追球和对准。

底盘停车距离由 `ball_stop_size_px` 控制：

- 值越大，车停得越近。
- 值越小，车停得越远。
- 当前默认 `155`，实机成功夹球时检测尺寸为 `154`。

进入抓取前还会检查球中心误差：

```text
ball_stop_tolerance_px = 5
ball_center_tolerance_px = 30
ball_stable_frames = 2
```

当前距离窗口是 `155±5`，即球框尺寸在 `150～160` 像素内；球心左右误差还需
不超过 `30` 像素，并连续满足 `2` 个检测帧才进入夹球。

各档速度、减速距离和等待时间由程序成组选择。程序根据检测尺寸的增长速度预测停车
位置，进入减速区后从远速连续降到近速；停止后再低速修正，因此高速档不会直接用高速
冲到目标。接近球时，左右偏差进入微调区后会
保持向前并通过左右轮差速修正；中心误差退出更小的滞回窗口后才恢复直行，避免检测
结果在阈值附近波动时反复出现“前进、停下原地转、再前进”。
StarryOS 真实 RKNN 闭环稳态约 `16fps`，检测中心会随架空车轮和画面抖动在
`+/-30px` 左右变化；如果窗口太窄，会一直输出 `BALL_FINE_LEFT/RIGHT`
或 `BALL_BACKWARD`，日志里反复出现 `BALL_READY ... ready=0` 但无法进入夹球。

夹球腕部角度由 `grab_pitch_offset_deg` 控制。如果夹爪明显倾斜，可以每次改 `5` 观察效果：

```text
grab_pitch_offset_deg = -5
grab_pitch_offset_deg = 5
```

更详细说明见：

```text
docs/lekiwi_cpp_closed_loop_migration.md
```

## 完整闭环

当前 Linux/Starry 联调阶段建议把机器人架起来，默认只验证“视觉检测到球并输出
LeKiwi 追球轮速控制”，不会继续进入抓球和找桶流程：

```bash
./run_lekiwi_test.sh
```

`run_lekiwi_loop.sh` 目前保留为兼容入口，等价于 `run_lekiwi_test.sh`。

脚本行为：

- Linux 下会先执行 `build_rk3588.sh` 编译，再运行 `build/tennis`。
- StarryOS 下不会编译，只检查并运行共享 rootfs 中已有的 `build/tennis`。
  判断 StarryOS 时同时检查 `uname -s` 和 `hostname=starry`，避免误走编译路径。
- StarryOS 下如果 `build/tennis` 不存在，需要先回到 Linux 编译。
- 脚本使用 `/bin/sh` 语法，避免 StarryOS 没有 bash 或 `/usr/bin/env` 时无法执行。

StarryOS 下直接等价于：

```bash
./build/tennis models/tennis.rknn auto 0 auto lekiwi --stop-after-chase
```

Linux 下默认使用 RK3588 三核 NPU。当前 StarryOS 三核 RKNPU 路径能跑完但输出
bbox 会塌到右下角，例如 `bbox=(640,480,*,0)`，会导致车一直 `BALL_RIGHT` 原地转。
StarryOS 下应先使用单核稳定模式：

```bash
RKNN_CORE_MASK=0 ./build/tennis models/tennis.rknn auto 0 auto lekiwi --stop-after-chase
```

`run_lekiwi_loop.sh` 在 StarryOS 下会自动设置 `RKNN_CORE_MASK=0`。Linux 真实检测路径
不需要该变量，默认仍为三核 `RKNN_NPU_CORE_0_1_2`。

达到连续追球确认条件后会主动停车退出，并打印：

```text
[SAFETY] STOP_AFTER_CHASE ...
```

如果要恢复完整闭环，可以显式关闭脚本的安全退出：

```bash
./run_lekiwi_full.sh
```

完整流程会要求输入 `RUN_FULL_LEKIWI` 确认，避免误触。如果确实需要无人值守启动，
当前调试阶段已去掉交互确认，执行 `./run_lekiwi_full.sh` 会直接进入完整流程。

完整闭环关键日志：

```bash
./build/tennis models/tennis.rknn /dev/ttyACM0 0 /dev/ttyACM0 lekiwi
```

```text
LEKIWI_CHASE      追球视觉伺服
-> PICK_BALL      开始抓球
PICK_BALL done    抓取完成并打印夹爪反馈和抓取后视觉复核
grab failed       抓取失败，立即重试或回到追球重新对准
-> FIND_BUCKET    抓取成功，开始找桶
-> PUT_BALL       桶到位，开始放球
PUT_BALL done     放球完成，回到追球
```

完整闭环会在夹球成功后进入找桶流程；无桶或线束可能被车体拖拽时不要运行完整闭环。

## Linux/Starry 统一入口说明

当前程序为 Feetech 总线提供两个后端：

```text
TTY 后端:
  直接打开 /dev/ttyACM0 等串口设备。

userspace libusb CDC 后端:
  通过 libusb 枚举 CDC ACM 设备，claim control/data interface，
  发送 SET_LINE_CODING 和 SET_CONTROL_LINE_STATE，再用 bulk IN/OUT
  传输 Feetech 协议包。
```

设备参数为 `auto` 时，选择顺序是：

```text
1. userspace libusb CDC
2. /dev/ttyACM0 TTY
```

`auto`、`usb`、`libusb`、`cdc` 会默认打印 FeetechBus 枚举和后端选择日志。
需要强制在普通 TTY 路径也打印调试信息时，可以设置：

```bash
LEKIWI_USB_DEBUG=1 ./build/tennis test-feetech /dev/ttyACM0 scan
```

## 原始位置姿态调试

原始位置姿态只用于排查硬件方向、关节范围或临时验证姿态，不作为最终自动抓取策略。

保存姿态：

```bash
./build/tennis test-feetech /dev/ttyACM0 torque-off
./build/tennis test-new-arm /dev/ttyACM0 pose-save home
```

回放姿态：

```bash
./build/tennis test-new-arm /dev/ttyACM0 pose-run home
./build/tennis test-new-arm /dev/ttyACM0 pose-list
```

姿态文件：

```text
config/lekiwi_arm_poses.txt
```

## 旧平台命令

旧 aka-rk3588 差速底盘和 ZP10D 机械臂仍保留：

```bash
./build/tennis test-arm /dev/ttyUSB1 pos
./build/tennis test-arm /dev/ttyUSB1 grab
./build/tennis test-motor /dev/ttyS3 speed=30
./build/tennis models/tennis.rknn /dev/ttyS3 0 /dev/ttyUSB1
```

## 双客户机 CI 的最终验收

这是 Linux/Starry + Zephyr 的实体板集成回归测试，目的是发现更新后“能够启动，但感知
性能下降、IVC 协作异常或执行器动作未完成”的问题，覆盖单元测试无法验证的真实设备链路。

流程为：配置握手 → 两个约 10 秒的真实感知性能窗口（均 ≥28 FPS）→ 预设球/桶场景
驱动真实控制流程 → 机械臂终点及三轮正反转/停车反馈 → 查询完成结果 → 清理并退出。
感知端与 Zephyr 通过同一双向 IVC 传递配置、48 字节检测结果和控制回复；Zephyr 独占 UART6。

启动或握手失败、推理错误、IVC 发送失败或丢帧、帧率不足、执行器反馈异常、控制未完成、
清理失败或非零退出都不能通过。进入 CI 控制模式后的输入断流会锁定本会话失败。
少量采集/解码坏帧允许剔除并记录，连续失败达到 10 次退出；坏帧不计入推理 FPS。
只有匹配 session、配置 CRC 和 `checks=31` 的控制结果、清理后的唯一
`DUAL_PICK_APPLICATION_PASS`、脚本零退出及 board 入口 `sync` 全部成立，才输出最终 PASS。

CI 全程继续真实采集和推理，但约第 20 秒起向控制端发送预设场景，并允许模拟夹持成功。
它验证感知性能、通信与受控执行器反馈，不证明识别准确率、真实抓球入桶、地面行驶或
长期/硬实时安全。具体状态机、反馈条件、失败处理及回滚见
[双客户机控制流程与 CI 完成协议](docs/dual-ci-control-result.md)。

部署前备份程序、Zephyr 镜像和登录配置，保留本板 `config/` 标定文件。宿主测试覆盖失败路径，
Zephyr native_sim 验证控制状态与反馈故障；Linux+Zephyr 和 Starry+Zephyr 实板运行分别验收。
这些验收证明真实推理、舵机反馈与受控运动，不证明地面行驶或真实抓球成功。

构建感知程序时须匹配客户机的 libc ABI。板上已有依赖时可用
`cmake -S . -B build-native -DNATIVE_BUILD=ON -DCMAKE_BUILD_TYPE=Release`，然后
`cmake --build build-native --target tennis-perception`。交叉构建必须使用兼容客户机的
sysroot；较新主机 libc 头文件可能引入 `GLIBC_2.38` 符号，不能仅凭交叉链接成功部署。


性能诊断可直接为 `tennis-perception` 添加 `--profile-pipeline`，按现有状态窗口输出
`STARRY_PIPELINE_TIMING`，区分采集、解码、NPU 各阶段、红桶检测和 IVC 耗时；默认关闭。
MJPEG 解码器在帧间复用，尺寸匹配时直接解码到模型输入缓冲区。红桶检测保留原 HSV
阈值、四连通区域、面积和同面积选择规则，使用等价整数判断、AArch64 NEON 和按行连续
区段合并，减少全帧中间数组扫描。相机分辨率、NPU 模型及逐帧检测频率保持原配置。

停车反馈采用位置与速度联合判定：四组采样中位置总跨度不超过一个 12 位编码器刻度，
同时速度反馈限制在 ±50 step/s 的实测量化抖动内。该窗口检查总位移，不能靠每次小幅移动
累积爬行通过。正反转要求速度方向正确且连续位置增量方向一致，每段至少两个刻度；
编码器回绕按 4096 刻度处理。每次读取同一轮的位置和速度，每阶段仍限时 2 秒，
350 ms 输入看门狗、错误保持和其他 CI 门槛保持不变。
