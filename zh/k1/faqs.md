---
sidebar_position: 10
slug: /08_FAQ
---

# 8.FAQ

## 登录

### 普通用户忘记密码怎么解决？

普通用户忘记密码，可以通过 root 用户修改。以下是具体步骤。

1. 开机进入登录界面，如下图


2. 按下键盘 **Ctrl + Alt + F3** 组合键（注意要先 lock Fn），进入 tty3 终端，如下图


3. 输入用户名 `root` 和密码，默认密码是 `bianbu` ，如下图


4. 运行 `export LANG=en_US.UTF-8`，临时修改终端语言，避免乱码

5. 运行 `passwd 用户名` 修改该用户密码，例如用户`bianbu`，如下图


6. 按下键盘 **Ctrl + Alt + F1** 组合键，切回登录界面，使用新密码登录即可。

## 更新


**更新方法**


### Bianbu 2.0.x 升级时可能遇到的问题

#### 提示 `请在升级前安装您的发行版所有可用更新`

**原因：** 系统当前安装的部分软件包版本和软件源里的版本不一致。

解决：

1. 执行 `sudo apt upgrade`，重新安装回源里的版本。

2. 重新执行 `do-release-upgrade -f DistUpgradeViewGtk3` 即可。

如仍然提示 `请在升级前安装您的发行版所有可用更新`。可执行 `apt list --upgradable` 查看可用更新，可能的包列表和处理方式如下，

| 包名                         | 处理方式                                               |
| :--------------------------- | :----------------------------------------------------- |
| thunderbird-local-zh-cn      | 暂时卸载`sudo apt remove thunderbird-local-zh-cn`     |
| thunderbird-local-zh-cn-hans | 暂时卸载`sudo apt remove thunderbird-local-zh-cn-hans` |

## Robot SDK Vision

### 如何在 K1 上编译 Vision？

建议使用 [Bianbu 2.3.5](./image.md)。按[《构建编译》第 2 节](../k3/02-快速入门/2.3-构建编译.md)获取 SDK 源码后，在 SDK 根目录执行以下命令。运行 `lunch` 时选择 K1 目标，例如 `k1-muse-pipro-minimal`。按提示安装缺少的依赖。

```bash
sudo apt update
source build/envsetup.sh
lunch
cd components/model_zoo/vision
mm
```

K1 的 Vision Python 接口使用 `numpy>=1.26,<2` 和系统提供的 `opencv-spacemit`。在 Vision 目录创建虚拟环境。

安装时将示例文件名替换为本次 `mm` 生成的带 `+k1` 的 wheel 文件名。以下以 CPython 3.12 为例。

```bash
sudo apt install python3-venv python3-numpy python3-yaml
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pyver=$(python3 -E -c 'import sys; print("%d.%d" % sys.version_info[:2])')
echo "/opt/opencv-spacemit/lib/python${pyver}/dist-packages" > ".venv/lib/python${pyver}/site-packages/vision_k1.pth"
python3 -E -m pip install src/python/dist/spacemit_vision-0.1.3+k1-cp312-cp312-linux_riscv64.whl
python3 -E -c 'import numpy, cv2; print(numpy.__version__, numpy.__file__, cv2.__file__)'
```

如果 `PYTHONPATH` 中还有其他版本的 NumPy，运行示例时也使用 `python3 -E`。

模型下载和示例运行方法见[《目标检测》第 3 节](../k3/04-AI与算法/4.2-视觉/4.2.1-目标检测.md)。

## 问题反馈

如仍有问题，可通过以下渠道反馈:

1. [gitee提交issues](https://gitee.com/bianbu/brdk-doc/issues)
2. [开发者论坛](https://forum.spacemit.com/)