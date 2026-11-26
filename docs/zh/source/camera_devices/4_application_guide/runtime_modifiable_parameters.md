# 运行时可修改参数

该文件列出了运行时可修改的设备属性，包括 SDK 属性名、访问权限、支持的取值范围，以及对应的 ROS 话题或服务。

[下载运行时可修改参数](../../_static/files/runtime_modifiable_parameters.xlsx)

## 使用命令行调整相机参数

使用 `list` 查看当前相机提供的参数，使用 `describe` 查看读写权限和取值范围。仅启动时可设置的参数请在启动命令中传入。

```bash
ros2 param list /camera/camera
ros2 param describe /camera/camera enable_color_auto_exposure
ros2 param set /camera/camera enable_color_auto_exposure true
ros2 param get /camera/camera enable_color_auto_exposure
```

## 使用 rqt 调整相机参数

在 Humble、Jazzy 或 Lyrical 中安装 `orbbec_rqt_plugin` 后，启动相机节点，在已加载工作区环境的终端运行 `rqt`。打开 **Plugins → Configuration → Orbbec Device Tuning**，选择相机即可按组查看、筛选和调整参数。若菜单中未显示该插件，关闭 rqt 后运行 `rqt --force-discover`。
