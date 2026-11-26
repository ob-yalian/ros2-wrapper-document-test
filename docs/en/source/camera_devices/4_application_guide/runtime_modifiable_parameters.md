# Runtime Modifiable Parameters

This file lists the device properties that can be modified at runtime, including SDK property names, access permissions, supported value ranges, and related ROS topics or services.

[Download Runtime Modifiable Parameters](../../_static/files/runtime_modifiable_parameters.xlsx)

## Adjust camera parameters from the command line

List the parameters available on the connected camera. Use `describe` to check whether a parameter is read-only and see its supported range. For startup-only parameters, set the value in the launch command.

```bash
ros2 param list /camera/camera
ros2 param describe /camera/camera enable_color_auto_exposure
ros2 param set /camera/camera enable_color_auto_exposure true
ros2 param get /camera/camera enable_color_auto_exposure
```

## Adjust camera parameters in rqt

On Humble, Jazzy or Lyrical, install `orbbec_rqt_plugin`, start the camera node and run `rqt` in a terminal with the workspace sourced. Open **Plugins → Configuration → Orbbec Device Tuning** and select the camera to browse, filter and edit its parameters. If the menu entry is missing, close rqt and run `rqt --force-discover`.
