# MOCAP4ROS2 Qualisys driver

[![rolling](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/rolling.yaml/badge.svg?branch=rolling)](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/rolling.yaml) [![lyrical](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/lyrical.yaml/badge.svg?branch=rolling)](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/lyrical.yaml) [![kilted](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/kilted.yaml/badge.svg?branch=rolling)](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/kilted.yaml) [![jazzy](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/jazzy.yaml/badge.svg?branch=rolling)](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/jazzy.yaml) [![humble](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/humble.yaml/badge.svg?branch=rolling)](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/humble.yaml)

`mocap4r2_qualisys_driver` streams Qualisys Track Manager (QTM) into
[MOCAP4ROS2](https://mocap4ros2-project.github.io), with the Qualisys C++ SDK (RT
protocol 1.28, MIT license) included in `ThirdParty/`.

Documentation: https://mocap4ros2-project.github.io/latest/systems/qualisys.html

## Quick start

Build (any distribution from Humble on; the dependencies' `rolling` branches build on all):

```bash
mkdir -p ~/mocap_ws/src && cd ~/mocap_ws/src
git clone https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys.git
vcs import . < mocap4ros2_qualisys/dependency_repos.repos
cd ~/mocap_ws && rosdep install -y -i -r --from-paths src && colcon build
```

In QTM, enable the real-time output. Set `server_address` (the QTM computer) in a copy of
[config/qualisys_driver.yaml](mocap4r2_qualisys_driver/config/qualisys_driver.yaml), then:

```bash
ros2 launch mocap4r2_qualisys_driver qualisys_driver.launch.yaml \
  params_file:=/path/to/qualisys_driver.yaml autostart:=activate
```

Topics: `markers`, `rigid_bodies`, `skeletons` (`mocap4r2_interfaces`), in the frame
`frame_id` (`mocap`), Z up whatever QTM's up axis is.

**RViz** opens with the driver (`rviz:=false` to skip it, for example on a headless PC). It
shows, through `mocap4r2_marker_viz` (package `mocap4r2`), the markers (green labelled,
white unlabelled, red occluded), each rigid body's axes with its name ("(lost)" and gray
when QTM loses it) and the skeletons. To view a running driver from another PC:
`ros2 launch mocap4r2_marker_viz marker_viz.launch.yaml`.

`autostart:=configure` (the default) connects and waits for a START on
`/mocap4r2/control`, as MOCAP4ROS2 recorders send it; `activate` streams at once.

## Acknowledgements

MOCAP4ROS2 started as a Focused Technical Project of [ROSIN](https://www.rosin-project.eu/),
which received funding from the European Union’s Horizon 2020 research and innovation
programme under grant agreement no. 732287. Developed at the
[Intelligent Robotics Lab](https://intelligentroboticslab.gsyc.urjc.es/), Rey Juan Carlos University.
