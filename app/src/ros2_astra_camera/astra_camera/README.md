# Astra camera driver

The `astra_camera` package can be included in a Jazzy workspace without the
camera hardware dependencies. In this default mode, only the custom interfaces
in `astra_camera_msgs` are built; the driver executables and launch files are
not installed.

To build the hardware driver, first provide the ROS camera dependencies,
`libuvc`, `libglog`, and an **Orbbec-compatible OpenNI2 redistributable**. The
redistributable must include the Orbbec OpenNI2 library and its
`OpenNI2/Drivers` directory; generic OpenNI2 headers or libraries alone do not
provide Astra device support. This repository does not contain or install
vendor OpenNI2 libraries.

Set `ASTRA_CAMERA_BUILD_DRIVER=1` in the environment for both dependency
resolution and the build. Point CMake at the external SDK root when building:

```bash
export ASTRA_CAMERA_BUILD_DRIVER=1
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to astra_camera_msgs astra_camera \
  --cmake-args -DOPENNI2_ROOT=/path/to/orbbec-openni2
```

`OPENNI2_ROOT` must contain `libOpenNI2.so` in one of the standard `lib`,
`lib64`, `libs`, `sdk/libs`, `Redist`, or architecture-specific subdirectories. To use a nonstandard
library location, pass `-DOPENNI2_LIBRARY=/absolute/path/to/libOpenNI2.so`
explicitly. At runtime, set `OPENNI2_REDIST` to the external redistributable
root containing `OpenNI2/Drivers`. Keep the redistributable available for the
lifetime of every camera process.

Use the camera launch files only after sourcing the ROS underlay and workspace
install. No USB device permissions or hardware access are configured by this
package.
