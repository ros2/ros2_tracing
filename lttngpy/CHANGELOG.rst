^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package lttngpy
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

9.1.0 (2026-12-11)
------------------

9.0.1 (2026-11-03)
------------------
* Use the SPDX identifier Apache-2.0 in license declarations (`#265 <https://github.com/ros2/ros2_tracing/issues/265>`_)
* Granular rclcpp/rclcpp.hpp and include what yu use (`#263 <https://github.com/ros2/ros2_tracing/issues/263>`_)
* use C++ 20 in default. (`#257 <https://github.com/ros2/ros2_tracing/issues/257>`_)
* Contributors: Alejandro Hernández Cordero, Michael Carroll, Tomoya Fujita

9.0.0 (2026-05-05)
------------------

8.10.2 (2026-04-30)
-------------------

8.10.1 (2026-03-24)
-------------------

8.10.0 (2026-03-04)
-------------------
* Use <lttng/lttng.h> in lttngpy and clean up includes (`#222 <https://github.com/ros2/ros2_tracing/issues/222>`_)
* Contributors: RHolland

8.9.0 (2025-10-08)
------------------
* Allow creating snapshot sessions (`#195 <https://github.com/ros2/ros2_tracing/issues/195>`_)
* [Fix] compile fail (`#194 <https://github.com/ros2/ros2_tracing/issues/194>`_)
* Use pybind11 from deb or pixi (`#197 <https://github.com/ros2/ros2_tracing/issues/197>`_)
* Add support for starting tracing at runtime (`#191 <https://github.com/ros2/ros2_tracing/issues/191>`_)
* Contributors: Alejandro Hernández Cordero, Shravan Deva, mosfet80

8.8.1 (2025-07-29)
------------------

8.8.0 (2025-07-01)
------------------

8.7.0 (2025-04-24)
------------------

8.6.0 (2025-04-17)
------------------
* Remove SHARED from pybind11_add_module (`#154 <https://github.com/ros2/ros2_tracing/issues/154>`_)
* Contributors: Silvio Traversaro

8.5.0 (2024-12-20)
------------------

8.4.1 (2024-11-25)
------------------
* Add python3-dev build_depend to lttngpy. (`#146 <https://github.com/ros2/ros2_tracing/issues/146>`_)
* Don't try to build on BSD (`#142 <https://github.com/ros2/ros2_tracing/issues/142>`_)
* Contributors: Chris Lalancette, Scott K Logan

8.4.0 (2024-10-15)
------------------
* Allow enabling syscalls through ``ros2 trace`` or the Trace action (`#137 <https://github.com/ros2/ros2_tracing/issues/137>`_)
* Remove python_cmake_module use. (`#91 <https://github.com/ros2/ros2_tracing/issues/91>`_)
* Add missing dependency on pkg-config to lttngpy (`#130 <https://github.com/ros2/ros2_tracing/issues/130>`_)
* Contributors: Chris Lalancette, Christophe Bedard, Nathan Wiebe Neufeldt

8.3.0 (2024-04-26)
------------------

8.2.0 (2024-04-16)
------------------
* Replace all occurences of index.ros.org (`#114 <https://github.com/ros2/ros2_tracing/issues/114>`_)
* Fixes for newer uncrustify (`#101 <https://github.com/ros2/ros2_tracing/issues/101>`_)
* Contributors: Chris Lalancette, Christophe Bedard

8.1.0 (2024-03-27)
------------------

8.0.0 (2024-01-23)
------------------
* Fix Python not being found for lttngpy in Windows debug mode (`#87 <https://github.com/ros2/ros2_tracing/issues/87>`_)
* Switch to custom lttng-ctl Python bindings (`#81 <https://github.com/ros2/ros2_tracing/issues/81>`_)
* Contributors: Christophe Bedard
