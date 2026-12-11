# 双客户机 AArch64 运行包 0.2.0

适用于 Orange Pi 5 Plus 的 AxVisor、StarryOS 感知客户机与 Zephyr 控制客户机。
StarryOS 连接 UVC 和 RKNN，Zephyr 经 UART6 控制 Feetech，两端使用 IVSHMEM。
发布成品从 60 的 BallPick-Robot-Real 只读提取，包内二进制、模型和运行库与验收目录的 SHA-256 一致。
`package-manifest.json` 记录编译基线、IVSHMEM 依赖、源码快照和取件依据。

```sh
sha256sum -c aka-rk3588-dual-aarch64-0.2.0.tar.xz.sha256
tar -xJf aka-rk3588-dual-aarch64-0.2.0.tar.xz
cd aka
sha256sum -c SHA256SUMS
```
公共板端镜像见双机 Release。StarryOS 目录为 `/home/orangepi/robot_test/single` 和
`/home/orangepi/robot_test/dual`。两种短 CI 共用上一级
`config/lekiwi_pick_park_config.txt`。独立解压的运行包可放在 `/opt/aka`，
此时短 CI 读取包内 `config/lekiwi_pick_park_config.txt`。已有设备更新时保留本机标定和 Demo 抓放参数。

配套镜像附件提供共享 Jammy 根盘和 StarryOS、Zephyr 启动文件。
完整 Demo 选用板上验收时的 Zephyr，短 CI 选用附带的 V2 Zephyr。

## 双机运行

在 AxVisor 进入 `vm console 2`，执行 `aka run`，等待 `ZEPHYR_IVSHMEM_READY peer=0`。
按 Ctrl+X、h 返回 AxVisor，然后输入 `vm console 1` 进入 StarryOS。
运行机械动作前架空三轮、留出机械臂活动范围。Demo 需要摄像头识别到网球。

```sh
cd /home/orangepi/robot_test/dual
./run_dual_pick_demo_once.sh
```

Demo 预期 `DUAL_PICK_DEMO_PASS ball_seen=1`，控制端报告 `cycles=1`、`checks=31`。
切换短 CI 配套 Zephyr 后，从 StarryOS 执行：

```sh
./run_dual_pick_ci_once.sh --pick-park --min-fps 28
```

短 CI 模拟夹取后收臂，预期控制端 `ZEPHYR_CI_PARK_PASS` 和感知端 `DUAL_PICK_CI_CHECK_PASS`。
验收结束后按 Ctrl+X、h 返回 AxVisor，再按 Ctrl+A、x 释放开发机串口会话。
单机运行包见 [单客户机发布](https://github.com/bullhh/aka-rk3588/releases/tag/single-v0.2.0)。
