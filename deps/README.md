# 项目本地依赖

这里存放 x86 开发环境使用的第三方依赖安装前缀，避免把依赖放在会被清理的 `/tmp`。

## libdatachannel

- 版本：`v0.24.1`
- 安装前缀（忽略入库的生成物）：`deps/libdatachannel/<arch>/`（当前主机为 `deps/libdatachannel/x86_64/`，板端为 `aarch64/`）
  - 头文件：`deps/libdatachannel/<arch>/include/rtc/`
  - 库：`deps/libdatachannel/<arch>/lib/libdatachannel.so*`
- 重新构建/安装：

  ```bash
  tools/deps/install_libdatachannel.sh
  ```

  脚本会把源码检到 `deps/src/libdatachannel`、构建到 `deps/build/libdatachannel`，再安装到 `deps/libdatachannel/<arch>`；不会写 `/tmp`，也不需要 `sudo`。
- `robot_webrtc` 的 CMake 会自动查找：
  - 优先使用 `ROBOT_WEBRTC_DEPS_DIR`（默认 `deps/libdatachannel/<arch>`）；
  - 其次使用 `$HOME/local` 与板端 `/home/cat/local`；
  - 也可通过 `-DROBOT_WEBRTC_DEPS_DIR=<prefix>` 显式指定。
- 板端已有 `/home/cat/local` 安装时直接复用；`/tmp/ldc-install` 只是临时验证目录，已经被移入项目本地依赖，构建不再依赖它。

## 其他可选依赖

RKNN、MPP、RGA、ALSA、Opus、OpenCV、FFmpeg 仍通过系统包/板端 SDK 提供，CMake 只做能力探测；后续需要固定版本时可按同样方式增加项目本地前缀。
