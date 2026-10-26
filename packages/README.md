# 单客户机 AArch64 运行包

本目录提供 `tripod` 分支的板端编译成品，用于 RK3588 原生 Linux 或 AxVisor 的
StarryOS 单客户机机器人场景。相机与 Feetech 电机控制板都通过 USB 连接；电机
控制板设备 ID 为 `1a86:55d3`。无需在使用机器上重新编译。

下载[运行包](aka-rk3588-single-aarch64-f5d2c73.tar.xz)和
[SHA256 文件](aka-rk3588-single-aarch64-f5d2c73.tar.xz.sha256)，在下载目录执行：

```bash
sha256sum -c aka-rk3588-single-aarch64-f5d2c73.tar.xz.sha256
tar -xJf aka-rk3588-single-aarch64-f5d2c73.tar.xz
```

首次安装可将解压的 `aka/` 放到目标系统的 `/opt/aka`。更新时先停止程序，保留旧
目录，并将本机 `config/` 复制到新目录后再替换。参考配置不能代替机器人的实际标定。
StarryOS 必须能在自己的根文件系统中访问该目录。

## 使用

在运行包目录执行视觉检查，仅使用相机和 NPU：

```bash
./run_single_vision_once.sh
```

启动持续捡球程序：

```bash
./run_single_pick.sh
```

该命令会驱动底盘和机械臂，按 `Ctrl+C` 结束。有限功能检查要求车轮架空、机械臂
活动空间充足；下面要求两次采样均达到 28 FPS：

```bash
./run_single_pick_ci_once.sh 28.0
```

Linux 下使用 `sudo` 运行需要访问 USB 的命令；StarryOS 客户机通常已是 root。
有限检查只有应用完成整个流程、安全停车并正常退出后才判定成功；没有可抓网球时
会模拟部分抓取流程，因此成功不等于真实地面捡球入桶验收。

包中包含 `bin/tennis`、6 个应用运行库、模型、参考配置、上述 3 个启动脚本、许可
资料、来源清单和校验文件。系统需提供兼容的 AArch64 基础运行时，包不包含内核。
`sha256sum -c SHA256SUMS` 检查不可变文件；`config/` 允许本机修改。

## 当前产物来源

程序由 `tripod` 源码 `f5d2c731a13692a1e3bc7136188df3f2ffc541c1` 在 RK3588 板端
使用 GCC/G++ 11.4.0、Release、INFO 配置原生编译。程序、运行库及模型的哈希和
编译信息保存在包内 `package-manifest.json`；封装信息见 `runtime-package.json`。
打包不重新编译程序，开发机交叉编译结果不作为该包的程序来源。

本次使用同一套程序、运行库与模型，完成板端测试：

| 环境 | 两次采样 FPS | 28 FPS 有限功能检查 |
| --- | --- | --- |
| 原生 Linux 6.1.99 / Ubuntu 22.04 | 29.99 / 30.00 | 第 2 次尝试通过；首次总线读取超时后恢复安全姿态并重试 |
| AxVisor + StarryOS 单客户机，A55 CPU0 | 30.05 / 28.19 | 第 1 次尝试通过 |

两种环境均验证了真实相机/NPU、3 个轮子正反转反馈、机械臂流程与安全停车。
测试时车轮架空，抓取使用模拟流程，不代表真实地面夹球入桶或长期稳定性验收。
StarryOS 测试使用 TGOSKits `4f98bed6` 的 `robot-flow` 内核构建配置及
`robot-real-starry` 单客户机配置，系统基础运行时为板端配套 AArch64 Jammy 环境。

## 维护者制备下一版

在板端源码目录编译，再收集实际运行依赖。先用 `git rev-parse HEAD` 获取这次编译
源码的完整提交号，将下面的提交号替换为实际值，输出目录需尚不存在：

```bash
./build_rk3588.sh -b Release -l INFO
python3 scripts/collect_single_runtime.py \
  --source-commit f5d2c731a13692a1e3bc7136188df3f2ffc541c1 \
  --output-dir /tmp/aka-single-runtime-input
python3 scripts/package_single_runtime.py \
  --runtime-dir /tmp/aka-single-runtime-input \
  --version f5d2c73
```

版本号按实际修改；同名归档不会被覆盖。物料收集工具必须在 AArch64 板端运行，
检查原生构建目录，收集其实际依赖并生成清单。打包工具可在板端或开发机封装这份
完整运行目录，会检查哈希、AArch64 ELF 类型和依赖。发布前测试最终运行目录。

## 一键发布

发布机器需 Python 3、Git 和 GitHub CLI，首次执行 `gh auth login` 登录。先提交
并推送本分支的脚本、说明和运行包，再在仓库根目录执行：

```bash
python3 scripts/release_single_runtime.py single-v0.1.0 --dry-run
python3 scripts/release_single_runtime.py single-v0.1.0
```

第一条仅本地预览，第二条实际发布。使用 `single-` 标签前缀可区分同仓库的双客户机
版本；已有同名版本不会覆盖。脚本自动生成英文标题和说明，上传 `.tar.xz` 及
`.sha256`，先上传草稿、成功后公开；加 `--draft` 仅创建草稿。
多个运行包并存时通过 `--package` 指定。本脚本不自动提交、推送、编译或重新打包。
