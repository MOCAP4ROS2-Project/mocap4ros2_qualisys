# MOCAP4ROS2 Qualisys driver

[![rolling](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/rolling.yaml/badge.svg?branch=rolling)](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/rolling.yaml) [![lyrical](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/lyrical.yaml/badge.svg?branch=rolling)](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/lyrical.yaml) [![kilted](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/kilted.yaml/badge.svg?branch=rolling)](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/kilted.yaml) [![jazzy](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/jazzy.yaml/badge.svg?branch=rolling)](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/jazzy.yaml) [![humble](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/humble.yaml/badge.svg?branch=rolling)](https://github.com/MOCAP4ROS2-Project/mocap4ros2_qualisys/actions/workflows/humble.yaml)

`mocap4r2_qualisys_driver` streams Qualisys Track Manager (QTM) into
[MOCAP4ROS2](https://mocap4ros2-project.github.io), with the Qualisys C++ SDK (RT
protocol 1.28, MIT license) fetched at build time at the tag pinned in
[CMakeLists.txt](mocap4r2_qualisys_driver/CMakeLists.txt). To build a patched SDK, put it in
`mocap4r2_qualisys_driver/ThirdParty/qualisys_cpp_sdk/`: a copy there is used instead.

Documentation: https://mocap4ros2-project.github.io/latest/systems/qualisys.html

## Acknowledgements

MOCAP4ROS2 started as a Focused Technical Project of [ROSIN](https://www.rosin-project.eu/),
which received funding from the European Union’s Horizon 2020 research and innovation
programme under grant agreement no. 732287. Developed at the
[Intelligent Robotics Lab](https://intelligentroboticslab.gsyc.urjc.es/), Rey Juan Carlos University.
