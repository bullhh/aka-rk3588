# 双客户机预编译运行包

此包用于 AxVisor 的 StarryOS + Zephyr 双客户机场景。StarryOS 运行相机和 RKNN
感知程序，Zephyr 运行机器人控制程序。使用已有配套系统镜像，无需在本机编译。

下载：[双客户机运行包](aka-rk3588-dual-aarch64-97b84e6.tar.xz)及其
[SHA256 校验文件](aka-rk3588-dual-aarch64-97b84e6.tar.xz.sha256)。
归档顶层目录为 `aka/`，程序、运行库、模型、配置和启动脚本均已包含。

## 安装

将压缩包和校验文件下载到客户机中。在两份文件所在目录执行：

```bash
sha256sum -c aka-rk3588-dual-aarch64-97b84e6.tar.xz.sha256
tar -xJf aka-rk3588-dual-aarch64-97b84e6.tar.xz
```

校验应显示 `OK`。解压后得到 `aka/`；首次安装时，以 root 身份放到 `/opt`：

```bash
mv aka /opt/aka
```

该命令适用于 `/opt/aka` 尚不存在的情况。若已经安装，先保存旧目录；复用本机
`config/` 中的标定和抓取参数后，再替换运行目录。包内配置是参考配置，不能代替
机器人的实际标定。切勿直接解压覆盖正在使用的程序或配置。

若使用 StarryOS 独立根盘，可在客户机关闭后，通过板端原生 Linux 安装。以 root
身份校验、解压压缩包，然后挂载场景配置中使用的根盘；以下为现有场景默认路径：

```bash
mkdir -p /mnt/starry-rootfs
mount -o loop /guest/rootfs-aarch64-orangepi-jammy-1.img /mnt/starry-rootfs
```

如果根盘已经有 `/opt/aka`，先保留本机配置和旧版本。以下备份目录需要尚不存在：

```bash
cp -a /mnt/starry-rootfs/opt/aka/config/. aka/config/
mv /mnt/starry-rootfs/opt/aka /mnt/starry-rootfs/opt/aka.previous
```

安装解压出的目录，完成后卸载根盘，再按原有方法启动客户机：

```bash
mv aka /mnt/starry-rootfs/opt/aka
sync
umount /mnt/starry-rootfs
```

仅复制到板端 Linux 的 `/opt/aka` 或 `/guest/aka`，不会自动安装到独立的
StarryOS 根盘。回退时同样在客户机关闭后挂载根盘，用保留的旧目录替换 `/opt/aka`。

## 运行

先按现有 TGOSKits 场景配置启动 AxVisor、StarryOS 和 Zephyr。运行条件是感知
客户机拥有摄像头、NPU 和 `/dev/axivc`，Zephyr 拥有机器人控制所需的 UART。

在 Zephyr 控制台执行：

```text
aka run
aka status
```

确认状态为 `running`，等待控制程序完成启动准备后，切换到 StarryOS 控制台：

```bash
cd /opt/aka
./run_dual_pick.sh
```

启动脚本会使用包内模型、配置及 `lib/` 中的运行库。配置通信成功时可看到
`ROBOT_CONFIG_APPLIED` 和 `AXIVC_BIDIRECTIONAL_PASS`，随后持续输出识别状态。
本命令会启动真实机器人控制流程。

在感知控制台按 `Ctrl+C` 结束感知程序；Zephyr 按现有输入看门狗机制停止底盘。
控制应用的停止和系统退出仍按现有客户机说明操作。

统一 Zephyr 镜像需要已经内置 AKA，且与感知程序的 IVC 协议兼容；本运行包
不包含 Zephyr 镜像，也不能给任意 Zephyr 镜像动态安装控制程序。

## 包含内容与运行环境

```text
aka/
├── bin/tennis-perception
├── lib/                         RKNN、UVC、USB、JPEG、udev 运行库
├── models/tennis.rknn
├── config/                      本机标定与抓取参数的参考配置
├── licenses/                    已收集的第三方许可文本
├── run_dual_pick.sh
├── run_dual_pick_ci_once.sh      原有辅助脚本，普通运行无需使用
├── package-manifest.json        原构建清单，原样保留
├── runtime-package.json         本次打包的版本、来源与系统依赖
├── SHA256SUMS
└── README.md
```

运行环境为已有配套的 AArch64 Jammy 用户空间及相应 StarryOS 支持。系统需提供
动态加载器、glibc、libstdc++ 和 libgcc 等基础运行时；本包不替换这些系统文件。
Linux 感知客户机还需由原有内核包提供匹配的 `axvisor.ko`，本包不附带内核模块。

首次使用时可在 `/opt/aka` 执行 `sha256sum -c SHA256SUMS` 检查不可变文件。
`config/` 供每台机器人修改，不纳入此校验；归档外部的 `.sha256` 校验整个下载文件。

## 当前产物来源

此包从现有板卡 StarryOS 根盘内的 `/opt/aka` 提取，保留了已经运行过的程序和
运行库，未重新编译。原清单记录：

- AKA：`97b84e6720d83457e1de9d5f37e691bfdef91640`。
- IVC SDK：`48b22c82f2ef5aec749c74a7a8896dc70ae9cf98`。

提取的 20 个文件均已与原构建清单核对哈希。该组合此前完成过双客户机有限功能
检查；它不代表真实地面捡球或所有性能指标都已验收。Zephyr 内置控制程序的精确
AKA 提交未记录，因此不能据此宣称控制镜像也由上述提交构建。

## 维护者重新打包

在 AKA 仓库根目录执行，将完整板端运行目录作为输入：

```bash
python3 scripts/package_dual_runtime.py --runtime-dir /path/to/aka --version 97b84e6
```

输出默认写入仓库的 `packages/`，包含 `.tar.xz` 和 `.tar.xz.sha256`，已有同名
产物不会被覆盖。若在其他机器打包，可用 `--output-dir` 指定输出目录。

脚本仅校验和封装现有文件，不调用编译器、不执行感知程序。输入需要完整的
`package-manifest.json`；脚本会核对文件哈希、AArch64 ELF 架构和非系统库依赖。
它不会从本机 `build/` 自动挑选文件，也不会替换板端运行库。

需要升级程序时，在板卡上编译、准备真实运行库并更新对应的构建清单，再使用
经验证的完整运行目录打包。当前本机编译结果不作为板端运行产物发布。

## 一键发布到 GitHub Releases

发布机器需要 Python 3、Git 和 GitHub CLI。首次使用先执行 `gh auth login` 登录，
账号需有仓库发布权限。先提交发布脚本、说明和运行包，并推送当前分支到 `origin`。

在仓库根目录预览发布内容（不访问 GitHub、不创建标签或 Release）：

```bash
python3 scripts/release_dual_runtime.py v0.1.0 --dry-run
```

确认后执行一键发布，版本号按实际版本填写：

```bash
python3 scripts/release_dual_runtime.py v0.1.0
```

脚本校验归档 SHA256，确认工作树干净且远端当前分支与本地提交一致，自动生成英文
标题和说明，上传现有 `.tar.xz` 与 `.sha256`，完成后输出发布链接。它先创建草稿，
附件上传成功后再公开发布；添加 `--draft` 可只创建草稿。

发布目标固定为当前提交，不会误用默认分支。已有同名 Release 或指向其他提交的
同名标签会被拒绝；上传失败时可能保留草稿，需到 Releases 页面检查后再处理。
脚本不会自动提交、推送、重新编译或重新打包。

`packages/` 中只有一个运行包时自动选择；多个版本并存时明确指定：

```bash
python3 scripts/release_dual_runtime.py v0.1.0 \
  --package packages/aka-rk3588-dual-aarch64-97b84e6.tar.xz
```
