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

建议使用 [Bianbu 2.3.5 或更新版本](./image.md)。按[《构建编译》第 2 节](../k3/02-快速入门/2.3-构建编译.md)获取最新 SDK（含 Vision）源码。在 SDK 根目录执行，`mm` 会自动检测并安装所需系统依赖：

```bash
sudo apt update
source build/envsetup.sh
lunch  # 选择 K1 目标，例如 k1-muse-pipro-minimal
cd components/model_zoo/vision
mm
```

默认仅构建 C++，示例程序安装至 `output/staging/bin`。新终端运行 C++ 示例前，需在 SDK 根目录执行 `source build/envsetup.sh`，再进入 Vision 组件目录。

### Python 环境（可选）

仅运行 Python 示例时需要执行本节。使用系统 `opencv-spacemit`，无需安装 `opencv-python`。

在 Vision 组件根目录构建 wheel：

```bash
sudo apt install python3-dev python3-pybind11 python3-setuptools

cmake -S . -B build-python -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_PYTHON_BINDINGS=ON \
    -DBUILD_PYTHON_WHEEL=ON \
    -DPython3_EXECUTABLE=/usr/bin/python3

cmake --build build-python --target python_wheel -j4
```

创建虚拟环境：

```bash
sudo apt install python3-numpy python3-yaml &&
    sudo apt install python3-venv &&
    /usr/bin/python3 -m venv --system-site-packages .venv
```

**仅 K1：** 若安装 `python3-venv` 时提示 `python3` 版本依赖冲突，上面的创建命令不会执行，请改用下面的命令。此方法要求系统 Python 已有 `venv` 模块；若系统没有 pip，先执行 `sudo apt install python3-pip`。

```bash
/usr/bin/python3 -m venv --system-site-packages --without-pip .venv
```

创建完成后，激活环境、确认 pip 可用，再配置板载 OpenCV 并安装 wheel：

```bash
source .venv/bin/activate
python3 -m pip --version
pyver=$(python3 -c 'import sys; print("%d.%d" % sys.version_info[:2])')
echo "import sys; sys.path.insert(0, '/opt/opencv-spacemit/lib/python${pyver}/dist-packages')" > ".venv/lib/python${pyver}/site-packages/vision_opencv.pth"

# 替换为本次生成的 +k1 wheel 文件名
python3 -m pip install --force-reinstall --no-deps \
    src/python/dist/spacemit_vision-0.1.3+k1-cp312-cp312-linux_riscv64.whl
python3 -c 'import cv2, numpy; from spacemit_vision import extension_available; assert cv2.__file__.startswith("/opt/opencv-spacemit/"); assert extension_available(); print(cv2.__file__, numpy.__version__)'
```

注意：

- K1 使用 NumPy `>=1.26,<2` 和 `+k1` wheel。
- 运行 Python 示例前激活虚拟环境。若 `PYTHONPATH` 存在其他版本的 NumPy，建议使用 `python3 -E`；用户目录中的包导致冲突时可使用 `python3 -s`。
- 若旧构建缓存启用了 Python，可执行 `mm -DBUILD_PYTHON_BINDINGS=OFF -DBUILD_PYTHON_WHEEL=OFF` 恢复纯 C++ 构建。

模型下载和示例运行方法见[《目标检测》第 3 节](../k3/04-AI与算法/4.2-视觉/4.2.1-目标检测.md)。

## 问题反馈

如仍有问题，可通过以下渠道反馈:

1. [gitee提交issues](https://gitee.com/bianbu/brdk-doc/issues)
2. [开发者论坛](https://forum.spacemit.com/)
