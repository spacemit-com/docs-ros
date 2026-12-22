sidebar_position: 10

# FAQ

## Login issue

### What to do if a regular user forgets password?

If a regular user forgets their password, it can be reset using the `root` account. Follow these steps:

1. Boot into the login screen, as shown below:

2. Press **Ctrl + Alt + F3** (make sure the **Fn** key is locked/enabled) to switch to the `tts3` terminal, as shown below:

3. Log in with the username `root` and its password. The default password is `bianbu`, as shown below:

4. Run `export LANG=en_US.UTF-8` to temporarily set the terminal language and avoid character-encoding issues:

5. Run the command `passwd username` to change the user's password, for example, to reset the password for user `bianbu`, as shown below:

6. Press **Ctrl + Alt + F1** to return to the login screen. You can then log in with the new password.

## Update issues

**Update Method**

### Issues During Upgrade on Bianbu 2.0.x

#### Prompt: `Please Install all available updates for your release before upgrading.`

**Cause:** Some installed packages are not consistent with the versions in the current software repository.

**Solution:**

1. Run `sudo apt upgrade` to align installed packages with the repository versions.

2. Re-run the command `do-release-upgrade -f DistUpgradeViewGtk3`.

If the prompt `Please install all available updates for your release before upgrading` still appears, run `apt list --upgradable` to check for available updates. The possible package list and handling methods are as follows:

| Package Name | Handling Method |
| :-- | :-- |
| thunderbird-local-zh-cn | Temporarily uninstall with `sudo apt remove thunderbird-local-zh-cn` |
| thunderbird-local-zh-cn-hans | Temporarily uninstall with `sudo apt remove thunderbird-local-zh-cn-hans` |

## Robot SDK Vision

### How do I build Vision on K1?

We recommend [Bianbu 2.3.5](./image.md). Get the SDK source as described in [section 2 of Building and Compilation](../k3/02-快速入门/2.3-构建编译.md), then run the following commands from the SDK root. In the `lunch` menu, select a K1 target such as `k1-muse-pipro-minimal`. Install any missing dependencies when prompted.

```bash
sudo apt update
source build/envsetup.sh
lunch
cd components/model_zoo/vision
mm
```

On K1, the Vision Python API uses `numpy>=1.26,<2` and the system `opencv-spacemit` package. Create a virtual environment in the Vision directory.

Use the exact `+k1` wheel filename from the latest `mm` output in the install command below. The example uses CPython 3.12.

```bash
sudo apt install python3-venv python3-numpy python3-yaml
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pyver=$(python3 -E -c 'import sys; print("%d.%d" % sys.version_info[:2])')
echo "/opt/opencv-spacemit/lib/python${pyver}/dist-packages" > ".venv/lib/python${pyver}/site-packages/vision_k1.pth"
python3 -E -m pip install src/python/dist/spacemit_vision-0.1.3+k1-cp312-cp312-linux_riscv64.whl
python3 -E -c 'import numpy, cv2; print(numpy.__version__, numpy.__file__, cv2.__file__)'
```

If `PYTHONPATH` points to another NumPy installation, use `python3 -E` for the examples as well.

See [section 3 of Object Detection](../k3/04-AI与算法/4.2-视觉/4.2.1-目标检测.md) to download models and run the examples.

## Feedback

If your issue is not resolved, you can report it through one of the following channels:

1. [Submit issues on Gitee](https://gitee.com/bianbu/brdk-doc/issues)
2. [Developer Forum](https://forum.spacemit.com/)
