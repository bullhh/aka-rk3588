# 单客户机 AArch64 运行包 0.2.0

在 RK3588 的 AxVisor + StarryOS 单客户机运行。UVC 摄像头和 Feetech 控制板通过 USB 接入。
发布成品从 60 的 BallPick-Robot-Real 只读提取，包内二进制、模型和运行库与验收目录的 SHA-256 一致。
`package-manifest.json` 记录编译基线、源码快照和取件依据。

## 安装和运行

```sh
sha256sum -c aka-rk3588-single-aarch64-0.2.0.tar.xz.sha256
tar -xJf aka-rk3588-single-aarch64-0.2.0.tar.xz
cd aka
sha256sum -c SHA256SUMS
```
公共板端镜像见双机 Release。StarryOS 目录为 `/home/orangepi/robot_test/single` 和
`/home/orangepi/robot_test/dual`。两种短 CI 共用上一级
`config/lekiwi_pick_park_config.txt`。独立解压的运行包可放在 `/opt/aka`，
此时短 CI 读取包内 `config/lekiwi_pick_park_config.txt`。已有设备更新时保留本机标定和 Demo 抓放参数。

从运行目录选择一个入口。运行机械动作前架空三轮、留出机械臂活动范围。Demo 需要摄像头识别到网球。

```sh
./run_single_pick_demo_once.sh
./run_single_pick_ci_once.sh 28.0
./run_single_pick_ci_once.sh --pick-park 28.0
```

Demo 继续读取板卡的 `config/lekiwi_pick_config.txt`，预期 `[ROBOT_DEMO] RESULT=PASS`。
完整 CI 使用 CI 配置并执行模拟放球。短 CI 在模拟夹取抬离后收臂到配置的端点，
预期 `CI_PARK_PASS`、`WHEEL_STOP=PASS` 和 `[ROBOT_CI] RESULT=PASS`。
配置和到位反馈指向本次所用车型，首次使用于其他机器人时用该机标定重新核对端点。

单机镜像和启动位置见 [双客户机发布及共享镜像](https://github.com/bullhh/aka-rk3588/releases/tag/v0.2.0)。
