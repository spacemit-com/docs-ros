---
sidebar_position: 2
---

# Images

ROS2_LXQT currently provides two image formats:

- **SD card raw image**

  Files in this format end with `*.img.zip`. They can be written to an SD card using [balenaEtcher](https://etcher.balena.io/), or extracted and flashed using the `dd` command.

- **Custom image**

  Files in this format end with `.zip`. They can be flashed using Titan Flasher, or extracted and flashed using `fastboot`.

**Default credentials:**
- Root user password: `bianbu`
- Default Bianbu user password: `bianbu`

## Download

- For the ROS 2 tutorials, download [ROS2_LXQT V1.5](https://archive.spacemit.com/ros2/bianbu-ros-images/v1.5/ROS2_LXQT-v1.5-20251216.zip).
- For [Robot SDK Vision](./faqs.md#robot-sdk-vision), select a [K1 Bianbu 2.3 image](https://archive.spacemit.com/image/k1/version/bianbu/) for your board and boot mode.

## Flashing

For flashing with Titan Flasher, see the [Flashing Tool User Manual](https://www.spacemit.com/community/document/info?lang=en&nodepath=tools/user_guide/flasher_user_guide.md).
