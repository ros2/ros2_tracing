^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tracetools
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

9.1.0 (2026-12-11)
------------------

9.0.1 (2026-11-03)
------------------
* Remove custom ament_cppcheck usage. (`#273 <https://github.com/ros2/ros2_tracing/issues/273>`_)
* Bump LTTng version to v2.14 in links (`#271 <https://github.com/ros2/ros2_tracing/issues/271>`_)
* Remove old-style ament export calls from tracetools - fixes `#266 <https://github.com/ros2/ros2_tracing/issues/266>`_ (`#267 <https://github.com/ros2/ros2_tracing/issues/267>`_)
* Use the SPDX identifier Apache-2.0 in license declarations (`#265 <https://github.com/ros2/ros2_tracing/issues/265>`_)
* Granular rclcpp/rclcpp.hpp and include what yu use (`#263 <https://github.com/ros2/ros2_tracing/issues/263>`_)
* Removed ununsed header (`#259 <https://github.com/ros2/ros2_tracing/issues/259>`_)
* use C++ 20 in default. (`#257 <https://github.com/ros2/ros2_tracing/issues/257>`_)
* Contributors: Alejandro Hernández Cordero, Chris Lalancette, Christophe Bedard, Ishaan Mavinkurve, Michael Carroll, Tomoya Fujita

9.0.0 (2026-05-05)
------------------

8.10.2 (2026-04-30)
-------------------

8.10.1 (2026-03-24)
-------------------

8.10.0 (2026-03-04)
-------------------
* Support tracepoints for complex message flow annotation used by ROS 2 plugin of Eclipse Trace Compass (`#233 <https://github.com/ros2/ros2_tracing/issues/233>`_)
* Removed warning (`#225 <https://github.com/ros2/ros2_tracing/issues/225>`_)
* Contributors: Alejandro Hernández Cordero, Raphael van Kempen

8.9.0 (2025-10-08)
------------------
* Add runtime tracing opt-out mechanism (`#185 <https://github.com/ros2/ros2_tracing/issues/185>`_)
* Contributors: Michel Hidalgo

8.8.1 (2025-07-29)
------------------

8.8.0 (2025-07-01)
------------------
* Fix Clang warnings by using proper function prototypes in macros (`#179 <https://github.com/ros2/ros2_tracing/issues/179>`_)
* Update CMakeLists.txt (`#176 <https://github.com/ros2/ros2_tracing/issues/176>`_)
* Removed clang warning (`#168 <https://github.com/ros2/ros2_tracing/issues/168>`_)
* Contributors: Alejandro Hernández Cordero, Shravan Deva, mosfet80

8.7.0 (2025-04-24)
------------------

8.6.0 (2025-04-17)
------------------
* Switch to ament_cmake_ros_core package (`#162 <https://github.com/ros2/ros2_tracing/issues/162>`_)
* Contributors: Michael Carroll

8.5.0 (2024-12-20)
------------------
* Instrument client/service for end-to-end request/response tracking (`#145 <https://github.com/ros2/ros2_tracing/issues/145>`_)
* Contributors: Christophe Bedard

8.4.1 (2024-11-25)
------------------
* Don't try to build on BSD (`#142 <https://github.com/ros2/ros2_tracing/issues/142>`_)
* Contributors: Scott K Logan

8.4.0 (2024-10-15)
------------------
* Change expected rmw GID array size to 16 bytes (`#138 <https://github.com/ros2/ros2_tracing/issues/138>`_)
* Fix up two different C problems. (`#129 <https://github.com/ros2/ros2_tracing/issues/129>`_)
* Ignore zero-variadic-macro-arguments warnings from lttng-ust macros (`#126 <https://github.com/ros2/ros2_tracing/issues/126>`_)
* Remove deprecated TRACEPOINT macros (`#123 <https://github.com/ros2/ros2_tracing/issues/123>`_)
* Fix type for buffer index argument in tracepoint event declaration. (`#117 <https://github.com/ros2/ros2_tracing/issues/117>`_)
* Contributors: Chris Lalancette, Christophe Bedard, Mattis Kieffer

8.3.0 (2024-04-26)
------------------

8.2.0 (2024-04-16)
------------------
* Replace all occurences of index.ros.org (`#114 <https://github.com/ros2/ros2_tracing/issues/114>`_)
* Switch to ament_generate_version_header for tracetools (`#112 <https://github.com/ros2/ros2_tracing/issues/112>`_)
* Fixes for newer uncrustify (`#101 <https://github.com/ros2/ros2_tracing/issues/101>`_)
* Contributors: Chris Lalancette, Christophe Bedard

8.1.0 (2024-03-27)
------------------
* Update tests and docs after new rmw_publish timestamp field (`#90 <https://github.com/ros2/ros2_tracing/issues/90>`_)
* Contributors: Christophe Bedard

8.0.0 (2024-01-23)
------------------
* Add timestamp to rmw_publish tracepoint (`#74 <https://github.com/ros2/ros2_tracing/issues/74>`_)
* Contributors: Christopher Wecht

7.1.0 (2023-08-23)
------------------

7.0.0 (2023-06-09)
------------------
* Add TRACETOOLS\_ prefix to tracepoint-related public macros (`#56 <https://github.com/ros2/ros2_tracing/issues/56>`_)
* Contributors: Christophe Bedard

6.4.1 (2023-05-11)
------------------
* Disable tracing on Android (`#71 <https://github.com/ros2/ros2_tracing/issues/71>`_)
* Contributors: Przemysław Dąbrowski

6.4.0 (2023-04-28)
------------------

6.3.0 (2023-04-18)
------------------

6.2.0 (2023-04-18)
------------------

6.1.0 (2023-04-13)
------------------
* Add intra-process tracepoints (`#30 <https://github.com/ros2/ros2_tracing/issues/30>`_)
* Contributors: ymski

6.0.0 (2023-04-12)
------------------
* Improve tracetools rosdoc2/doxygen output (`#57 <https://github.com/ros2/ros2_tracing/issues/57>`_)
* Update README and other documentation (`#55 <https://github.com/ros2/ros2_tracing/issues/55>`_)
* Disable tracing on macOS (`#53 <https://github.com/ros2/ros2_tracing/issues/53>`_)
* Include tracepoints by default on Linux (`#31 <https://github.com/ros2/ros2_tracing/issues/31>`_)
* Contributors: Christophe Bedard

5.1.0 (2023-03-02)
------------------
* Explicitly link against dl for dladdr() (`#48 <https://github.com/ros2/ros2_tracing/issues/48>`_)
* Fix memory leak in tracetools::get_symbol() (`#43 <https://github.com/ros2/ros2_tracing/issues/43>`_)
* Add TRACEPOINT_ENABLED() and DO_TRACEPOINT() macros (`#46 <https://github.com/ros2/ros2_tracing/issues/46>`_)
* Contributors: Christophe Bedard

5.0.0 (2023-02-14)
------------------
* Update tracing to C++17. (`#33 <https://github.com/ros2/ros2_tracing/issues/33>`_)
* Contributors: Chris Lalancette

4.1.0 (2022-03-29)
------------------
* Install headers to include/${PROJECT_NAME}
* Contributors: Christophe Bedard, Shane Loretz

4.0.0 (2022-01-20)
------------------
* Merge branch 'update-mentions-of-tracetools-test' into 'master'
  Update applicable mentions of tracetools_test to test_tracetools
  See merge request `ros-tracing/ros2_tracing!259 <https://gitlab.com/ros-tracing/ros2_tracing/-/merge_requests/259>`_
* Update applicable mentions of tracetools_test to test_tracetools
* Merge branch 'version-3-1-0' into 'master'
  Version 3.1.0
  See merge request `ros-tracing/ros2_tracing!256 <https://gitlab.com/ros-tracing/ros2_tracing/-/merge_requests/256>`_
* Contributors: Christophe Bedard

3.1.0 (2021-08-11)
------------------
* Correctly handle calls to TRACEPOINT() macro with no tracepoint args
* Move publisher handle tracepoint argument from rclcpp_publish to rcl_publish
* Add support for rmw init/pub, take, and executor instrumentation
* Contributors: Christophe Bedard

3.0.0 (2021-07-26)
------------------
* Export target on Windows and export an interface if TRACETOOLS_DISABLED
* Remove deprecated utility functions
* Contributors: Christophe Bedard, Ivan Santiago Paunovic

2.3.0 (2021-03-31)
------------------
* Update QD to be more specific about public API
* Namespace tracetools C++ functions and macros and deprecate current ones
* Contributors: Christophe Bedard

2.2.0 (2021-03-29)
------------------
* Add support for rcl_publish and rclcpp_publish tracepoints
* Contributors: Christophe Bedard

2.1.0 (2021-01-13)
------------------
* Add instrumentation support for linking a timer to a node
* Bring tracetools up to quality level 1
* Contributors: Christophe Bedard

2.0.0 (2020-10-12)
------------------
* Add lifecycle node state transition instrumentation
* Do not export tracetools if empty
* Allow disabling tracetools status app
* Contributors: Christophe Bedard, Ingo Lütkebohle, José Antonio Moral

1.0.0 (2020-04-24)
------------------
* Export -rdynamic using ament_export_link_flags and modern CMake
* Contributors: Christophe Bedard, Dirk Thomas

0.3.0 (2020-03-04)
------------------
* Various improvements to the build setup and CMakeLists.txt
* Contributors: Christophe Bedard, Stephen Brawner

0.2.10 (2019-11-17)
-------------------
* Add new rclcpp_subscription_init tracepoint to support new intra-process comms
* Contributors: Christophe Bedard

0.2.9 (2019-10-18)
------------------
* Set symbols visibility to public for util functions
* Contributors: Christophe Bedard, Ingo Lütkebohle

0.2.8 (2019-10-14)
------------------
* Add overload of get_symbols as a fallback
* Contributors: Christophe Bedard, Ingo Lütkebohle

0.2.4 (2019-08-14)
------------------
* Ignore unused tracepoint parameters on Windows
* Contributors: Christophe Bedard

0.2.3 (2019-08-05)
------------------
* Fix Windows warnings
* Contributors: Christophe Bedard, Ingo Lütkebohle

0.2.2 (2019-08-01)
------------------
* Fix Windows linking issues
* Contributors: Christophe Bedard, Ingo Lütkebohle

0.2.0 (2019-07-30)
------------------
* Add option to compile out LTTng entirely
* Fix ament_target_dependencies() for tracetools status executable
* Remove bash scripts
* Enable tracing by default if LTTng is available
* Fix test_utils never getting built
* Contributors: Christophe Bedard, Ingo Lütkebohle, Tobias Blass

0.1.1 (2019-07-16)
------------------
* Disable tracing-related tests by default
* Contributors: Christophe Bedard

0.1.0 (2019-07-11)
------------------
* Add symbol resolution utils
* Add tracepoint definitions and wrapper macro for tracepoint functions
* Contributors: Christophe Bedard, Ingo Lütkebohle
