^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tracetools_test
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

9.1.0 (2026-12-11)
------------------
* Add a pytest timeout to the ros2_tracing Python packages. (`#277 <https://github.com/ros2/ros2_tracing/issues/277>`_)
  Without a timeout, a hung test (such as test_tracetools_launch on
  nightly_linux-aarch64_release `#3745 <https://github.com/ros2/ros2_tracing/issues/3745>`_) blocks the CI job until the
  overall 10 hour build timeout.  Add a 900 second per-test timeout to
  the shared pytest.ini, matching launch, launch_ros, and sros2, and add
  python3-pytest-timeout as a test_depend of each package using it.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Chris Lalancette

9.0.1 (2026-11-03)
------------------
* Fix flaky message link tests (`#268 <https://github.com/ros2/ros2_tracing/issues/268>`_)
* Use the SPDX identifier Apache-2.0 in license declarations (`#265 <https://github.com/ros2/ros2_tracing/issues/265>`_)
* Contributors: Christophe Bedard, Michael Carroll

9.0.0 (2026-05-05)
------------------

8.10.2 (2026-04-30)
-------------------

8.10.1 (2026-03-24)
-------------------

8.10.0 (2026-03-04)
-------------------
* Set default values on TraceTestCase to avoid errors on >=8.2.0 pytest (`#236 <https://github.com/ros2/ros2_tracing/issues/236>`_)
* Contributors: Clara Berendsen

8.9.0 (2025-10-08)
------------------
* Only check test process events in test_runtime_disable (`#193 <https://github.com/ros2/ros2_tracing/issues/193>`_)
* Contributors: Christophe Bedard

8.8.1 (2025-07-29)
------------------
* fix setuptools deprecation (`#189 <https://github.com/ros2/ros2_tracing/issues/189>`_)
* Contributors: mosfet80

8.8.0 (2025-07-01)
------------------
* Address typing issues reported by mypy in tracetools_launch (`#184 <https://github.com/ros2/ros2_tracing/issues/184>`_)
* Contributors: Christophe Bedard

8.7.0 (2025-04-24)
------------------

8.6.0 (2025-04-17)
------------------
* Fix or ignore new mypy issues (`#161 <https://github.com/ros2/ros2_tracing/issues/161>`_)
* Improve Python typing annotations (`#152 <https://github.com/ros2/ros2_tracing/issues/152>`_)
* Expose types for tracing tools (`#153 <https://github.com/ros2/ros2_tracing/issues/153>`_)
* Contributors: Christophe Bedard, Michael Carlstrom

8.5.0 (2024-12-20)
------------------

8.4.1 (2024-11-25)
------------------

8.4.0 (2024-10-15)
------------------
* Run relevant test_tracetools tests with all instrumented rmw impls (`#116 <https://github.com/ros2/ros2_tracing/issues/116>`_)
* Contributors: Christophe Bedard

8.3.0 (2024-04-26)
------------------

8.2.0 (2024-04-16)
------------------
* Replace all occurences of index.ros.org (`#114 <https://github.com/ros2/ros2_tracing/issues/114>`_)
* Improve tracetools_test and simplify test_tracetools code (`#109 <https://github.com/ros2/ros2_tracing/issues/109>`_)
* Improve assertEventOrder failure output (`#106 <https://github.com/ros2/ros2_tracing/issues/106>`_)
* Contributors: Chris Lalancette, Christophe Bedard

8.1.0 (2024-03-27)
------------------
* Allow tracing tests to be run in parallel with other tests (`#95 <https://github.com/ros2/ros2_tracing/issues/95>`_)
* Fix interference between test_tracetools and ros2lifecycle tests (`#96 <https://github.com/ros2/ros2_tracing/issues/96>`_)
* Make tracing test assert messages more descriptive (`#93 <https://github.com/ros2/ros2_tracing/issues/93>`_)
* Contributors: Christophe Bedard

8.0.0 (2024-01-23)
------------------
* Fix use of mutable default arg in tracetools_test (`#84 <https://github.com/ros2/ros2_tracing/issues/84>`_)
* Contributors: Christophe Bedard

7.1.0 (2023-08-23)
------------------

7.0.0 (2023-06-09)
------------------

6.4.1 (2023-05-11)
------------------
* Switch <depend> to <exec_depend> in pure Python packages (`#67 <https://github.com/ros2/ros2_tracing/issues/67>`_)
* Contributors: Christophe Bedard

6.4.0 (2023-04-28)
------------------

6.3.0 (2023-04-18)
------------------

6.2.0 (2023-04-18)
------------------

6.1.0 (2023-04-13)
------------------

6.0.0 (2023-04-12)
------------------

5.1.0 (2023-03-02)
------------------

4.1.0 (2022-03-29)
------------------
* Allow providing additional actions for TraceTestCase
* Contributors: Christophe Bedard

4.0.0 (2022-01-20)
------------------
* Remove default value for 'package' kwarg for TraceTestCase
* Move actual tests out of tracetools_test to new test_tracetools package
* Contributors: Christophe Bedard

3.1.0 (2021-08-11)
------------------
* Add tests for rmw init/pub, take, and executor instrumentation
* Add field type assertion utilities to TraceTestCase
* Fixing deprecated subscriber callback warnings
* Contributors: Abrar Rahman Protyasha, Christophe Bedard

2.3.0 (2021-03-31)
------------------
* Update after namespacing C++ tracetools functions and macros
* Contributors: Christophe Bedard

2.2.0 (2021-03-29)
------------------
* Add tests for rcl_publish and rclcpp_publish tracepoints
* Allow asserting order of list of events
* Contributors: Christophe Bedard

2.1.0 (2021-01-13)
------------------
* Allow skipping test trace cleanup by setting an environment variable
* Add test for timer-node linking instrumentation
* Increased code coverage > 94% as part of QL1
* Contributors: Christophe Bedard, Ingo Lütkebohle, Alejandro Hernández Cordero

2.0.0 (2020-10-12)
------------------
* Add lifecycle node state transition instrumentation test
* Contributors: Christophe Bedard, Ingo Lütkebohle

1.0.0 (2020-04-24)
------------------
* Add test_depend on python3-pytest-cov for tracetools_test
* Call ament_add_pytest_test only once for tracetools_test
* Move test_utils from tracetools to tracetools_test
* Contributors: Christophe Bedard

0.3.0 (2020-03-04)
------------------
* Merge and update service test to cover callback registration
* Fix default value for events_kernel in TraceTestCase
* Contributors: Christophe Bedard

0.2.12 (2019-12-09)
-------------------
* Use imperative mood in constructor docstring.
* Contributors: Christophe Bedard, Steven! Ragnarök

0.2.11 (2019-12-09)
-------------------
* Fix working directory for tracetools_test Python tests
* Fix version regex to support multi-digit numbers
* Contributors: Christophe Bedard

0.2.10 (2019-11-17)
-------------------
* Update tests after new intra-process communications
* Contributors: Christophe Bedard

0.2.6 (2019-08-16)
------------------
* Fix "do_more" check for test_ping/test_pong
* Contributors: Christophe Bedard

0.2.3 (2019-08-05)
------------------
* Fix Windows warnings
* Contributors: Christophe Bedard, Ingo Lütkebohle

0.2.0 (2019-07-30)
------------------
* Enable tracing by default if LTTng is available
* Contributors: Christophe Bedard, Tobias Blass

0.1.1 (2019-07-16)
------------------
* Disable tracing-related tests by default
* Contributors: Christophe Bedard

0.1.0 (2019-07-11)
------------------
* Add tracetools_test package with utilities
* Contributors: Christophe Bedard, Ingo Lütkebohle
