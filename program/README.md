# vmx_chassis_base

ROS 2 Humble package for a two-wheel VMX/Titan chassis using Titan motor control, VMX IMU data, and a servo output.

## Requirements

- ROS 2 Humble
- VMXPi headers installed and reachable from `VMXPi.h`
- `libvmxpi_hal_cpp.so`
- `libstudica_drivers.so`
- Root access for hardware access at runtime

Default locations expected on the authoring machine:

- Headers: `/usr/local/include/vmxpi`
- VMXPi library: `/usr/local/lib/vmxpi/libvmxpi_hal_cpp.so`
- Studica driver library: `/usr/local/lib/studica_drivers/libstudica_drivers.so`

## Build

If your system uses the default paths above:

```bash
cd /path/to/workspace
source /opt/ros/humble/setup.bash
colcon build --packages-select vmx_chassis_base
source install/setup.bash
```

If your system installs VMXPi or Studica libraries in different locations, override them explicitly:

```bash
cd /path/to/workspace
source /opt/ros/humble/setup.bash
colcon build --packages-select vmx_chassis_base --cmake-args \
  -DVMXPI_INCLUDE_DIR=/custom/include/vmxpi \
  -DVMXPI_HAL_LIB=/custom/lib/libvmxpi_hal_cpp.so \
  -DSTUDICA_DRIVERS_LIB=/custom/lib/libstudica_drivers.so
source install/setup.bash
```

You can also provide library directories through environment variables before building:

```bash
export VMXPI_INCLUDE_DIR=/custom/include/vmxpi
export VMXPI_LIBRARY_DIR=/custom/lib
export STUDICA_DRIVERS_LIBRARY_DIR=/custom/lib
```

## Run

```bash
cd /path/to/workspace
source /opt/ros/humble/setup.bash
source install/setup.bash
sudo env \
  PATH=$PATH \
  PYTHONPATH=$PYTHONPATH \
  LD_LIBRARY_PATH=/usr/local/lib/vmxpi:/usr/local/lib/studica_drivers:$LD_LIBRARY_PATH \
  ros2 launch vmx_chassis_base chassis_bringup.launch.py
```

## Topics

- Subscribe: `/cmd_vel`
- Subscribe: `/servo/cmd_deg`
- `/cmd_vel` uses `geometry_msgs/msg/Vector3Stamped` with `vector.x`, `vector.y`, `vector.z` as the X/Y/Z target.
- Publish: `/odom`
- Publish: `/imu/data`

## Notes

- The runtime still depends on VMXPi hardware access and usually must be run as root.
- If wheel directions are reversed, adjust `invert_left` or `invert_right` in `config/chassis_params.yaml`.