^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package zenoh_cpp_vendor
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.14.3 (2026-12-23)
-------------------
* Allow enabling additional zenoh-c features (`#1122 <https://github.com/ros2/rmw_zenoh/issues/1122>`_)
  * Allow enabling additional zenoh-c features
  ZENOHC_CARGO_FLAGS is set with a plain set(), which hides any value
  passed with -D, so the override documented in the README has no effect.
  Add a ZENOHC_EXTRA_FEATURES cache variable, appended to the default
  feature list. Its default comes from the environment variable of the
  same name, else it is empty, which keeps the current build. For example
  -DZENOHC_EXTRA_FEATURES=stats enables the zenoh statistics in the admin
  space without repeating the default features.
  * Address review: trim ZENOHC_EXTRA_FEATURES handling
  Drop the environment variable default (only read on the first
  configure), the STRIP (cargo ignores the trailing space), the status
  message (zenoh-c already prints ZENOHC_CARGO_FLAGS) and the extra
  comment. Update the README note accordingly.
  ---------
* Contributors: Patrick Roncagliolo

0.14.2 (2026-11-30)
-------------------

0.14.1 (2026-11-03)
-------------------

0.14.0 (2026-10-06)
-------------------
* Use the SPDX identifier Apache-2.0 in package.xml license tags (`#1073 <https://github.com/ros2/rmw_zenoh/issues/1073>`_)
* Bump zenoh to 1.10.1 + extra fixes (commit 9fcd9cb) (`#1068 <https://github.com/ros2/rmw_zenoh/issues/1068>`_)
* Contributors: Julien Enoch, Michael Carroll

0.13.0 (2026-09-11)
-------------------
* Silence informational zenoh-c build-script warnings (`#1047 <https://github.com/ros2/rmw_zenoh/issues/1047>`_)
* Contributors: Michael Carroll

0.12.0 (2026-07-22)
-------------------
* use C++ 20 in default. (`#1006 <https://github.com/ros2/rmw_zenoh/issues/1006>`_)
* Contributors: Alejandro Hernandez Cordero, Tomoya Fujita

0.11.0 (2026-05-07)
-------------------
* Use zenoh-cpp 481b71b fixing build with MSVC 2022 in C++20 mode (`#969 <https://github.com/ros2/rmw_zenoh/issues/969>`_)
* Contributors: Julien Enoch

0.10.3 (2026-04-14)
-------------------

* Bump Zenoh to 1.8.0, fix Windows shutdown hang, and resolve synchronization with ``undeclare`` (`#964 <https://github.com/ros2/rmw_zenoh/issues/964>`_)
* Revert changes to build against rust >= 1.75 and bump zenoh to 1.8.0 (`#960 <https://github.com/ros2/rmw_zenoh/issues/960>`_)
* Revert patch of Cargo.lock with new Zenoh commit due to Windows test failures (`#959 <https://github.com/ros2/rmw_zenoh/issues/959>`_)
* Update Cargo.lock with new Zenoh commit (`#957 <https://github.com/ros2/rmw_zenoh/issues/957>`_)
* Build against ``rust >= 1.75`` for ROS Lyrical (`#945 <https://github.com/ros2/rmw_zenoh/issues/945>`_)
* Bump zenoh to 1.8.0 (`#935 <https://github.com/ros2/rmw_zenoh/issues/935>`_)
* Allow use of non-vendored Zenoh if present (`#908 <https://github.com/ros2/rmw_zenoh/issues/908>`_)
* Bump ``zenoh`` to 1.7.1 (`#870 <https://github.com/ros2/rmw_zenoh/issues/870>`_)

* Contributors: Julien Enoch, Shane Loretz, Yuyuan Yuan, Øystein Sture

0.10.2 (2025-11-18)
-------------------
* Fix REP url locations (`#858 <https://github.com/ros2/rmw_zenoh/issues/858>`_)
* Contributors: Tim Clephas

0.10.1 (2025-11-12)
-------------------
* Bump zenoh to 1.6.2 (`#842 <https://github.com/ros2/rmw_zenoh/issues/842>`_)
* Contributors: Julien Enoch

0.10.0 (2025-10-04)
-------------------

0.9.1 (2025-09-10)
------------------
* Bump Zenoh to 1.5.1 (`#774 <https://github.com/ros2/rmw_zenoh/issues/774>`_)
* Contributors: Julien Enoch

0.9.0 (2025-08-21)
------------------
* Bump Zenoh to v1.5.0 (`#728 <https://github.com/ros2/rmw_zenoh/issues/728>`_)
* Contributors: ChenYing Kuo (CY), Julien Enoch, Yuyuan Yuan

0.8.2 (2025-07-29)
------------------
* Change zenoh-c features to use its default + shared-memory + transport_serial (`#692 <https://github.com/ros2/rmw_zenoh/issues/692>`_)
* Contributors: Julien Enoch

0.8.1 (2025-07-01)
------------------

0.8.0 (2025-06-18)
------------------
* Bump Zenoh to 1.4.0 (`#652 <https://github.com/ros2/rmw_zenoh/issues/652>`_)
* Contributors: Julien Enoch

0.7.1 (2025-05-19)
------------------
* fix: pin rust toolchain to v1.75.0 (`#602 <https://github.com/ros2/rmw_zenoh/issues/602>`_)
* fix: use the right commit to bump zenoh to v1.3.2 (`#607 <https://github.com/ros2/rmw_zenoh/issues/607>`_)
* Contributors: Yadunund, Yuyuan Yuan

0.7.0 (2025-04-24)
------------------

0.6.0 (2025-04-18)
------------------
* Bump Zenoh to v1.3.2 and improve e2e reliability with HeartbeatSporadic (`#591 <https://github.com/ros2/rmw_zenoh/issues/591>`_)
* Add quality declaration (`#483 <https://github.com/ros2/rmw_zenoh/issues/483>`_)
* Contributors: Alejandro Hernández Cordero, Julien Enoch

0.5.0 (2025-03-20)
------------------
* Fix liveliness crash in debug mode (`#544 <https://github.com/ros2/rmw_zenoh/issues/544>`_)
* Bump zenoh-cpp to 2a127bb, zenoh-c to 3540a3c, and zenoh to f735bf5 (`#503 <https://github.com/ros2/rmw_zenoh/issues/503>`_)
* Enable Zenoh UDP transport (`#486 <https://github.com/ros2/rmw_zenoh/issues/486>`_)
* Contributors: Hugal31, Luca Cominardi, Yuyuan Yuan

0.4.0 (2025-02-19)
------------------
* Bump zenoh-c to 261493 and zenoh-cpp to 5dfb68c (`#463 <https://github.com/ros2/rmw_zenoh/issues/463>`_)
* Bump Zenoh to commit id 3bbf6af (1.2.1 + few commits) (`#456 <https://github.com/ros2/rmw_zenoh/issues/456>`_)
* Contributors: Julien Enoch

0.3.1 (2025-02-04)
------------------
* Bump Zenoh to commit id e4ea6f0 (1.2.0 + few commits) (`#446 <https://github.com/ros2/rmw_zenoh/issues/446>`_)
* Bump zenoh-c and zenoh-cpp to 1.1.1 (`#424 <https://github.com/ros2/rmw_zenoh/issues/424>`_)
* Update Zenoh version (`#405 <https://github.com/ros2/rmw_zenoh/issues/405>`_)
* Contributors: ChenYing Kuo (CY), Julien Enoch, Yuyuan Yuan, Yadunund

0.3.0 (2025-01-02)
------------------
* Vendors zenoh-cpp for rmw_zenoh.
* Contributors: Alejandro Hernández Cordero, Chris Lalancette, Franco Cipollone, Julien Enoch, Yadunund, Yuyuan Yuan
