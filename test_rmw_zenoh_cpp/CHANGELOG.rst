^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package test_rmw_zenoh_cpp
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.14.3 (2026-12-23)
-------------------

0.14.2 (2026-11-30)
-------------------
* Avoid GCC 14 -Wstringop-overread in sequence number test (`#1106 <https://github.com/ros2/rmw_zenoh/issues/1106>`_)
* Stamp one sequence number per buffer-aware publication (`#1079 <https://github.com/ros2/rmw_zenoh/issues/1079>`_)
* Reject malformed data instead of letting std::length_error escape (`#1095 <https://github.com/ros2/rmw_zenoh/issues/1095>`_)
* Contributors: Michael Carroll, Rahul Seervi, Yuyuan Yuan

0.14.1 (2026-11-03)
-------------------
* Handle publish errors on the buffer-aware path like the base path (`#1089 <https://github.com/ros2/rmw_zenoh/issues/1089>`_)
* Shut down entities on the application thread when deleting them (`#994 <https://github.com/ros2/rmw_zenoh/issues/994>`_)
* Contributors: Maurice Alexander Purnawan, Yifei Ma

0.14.0 (2026-10-06)
-------------------
* Including missing dependencies (`#1062 <https://github.com/ros2/rmw_zenoh/issues/1062>`_)
* Use the SPDX identifier Apache-2.0 in package.xml license tags (`#1073 <https://github.com/ros2/rmw_zenoh/issues/1073>`_)
* Contributors: Alejandro Hernández Cordero, Michael Carroll

0.13.0 (2026-09-11)
-------------------
* Granular rclcpp/rclcpp.gpp and include what you use (`#1043 <https://github.com/ros2/rmw_zenoh/issues/1043>`_)
* Contributors: Alejandro Hernández Cordero
