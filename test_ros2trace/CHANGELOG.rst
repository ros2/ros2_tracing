^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package test_ros2trace
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

8.10.3 (2026-12-07)
-------------------

* Skip post-clear snapshot check with LTTng 2.14.0-2.14.2 (`#283 <https://github.com/ros2/ros2_tracing/issues/283>`_) (`#291 <https://github.com/ros2/ros2_tracing/issues/291>`_)
* Re-enable tracing tests after adding ``rmw`` isolation and race fixes (`#255 <https://github.com/ros2/ros2_tracing/issues/255>`_) (`#290 <https://github.com/ros2/ros2_tracing/issues/290>`_)
* Use ``rmw`` isolation in ``test_ros2trace`` tests (`#253 <https://github.com/ros2/ros2_tracing/issues/253>`_) (`#254 <https://github.com/ros2/ros2_tracing/issues/254>`_)
* Contributors: Christophe Bedard

8.10.2 (2026-04-30)
-------------------

8.10.1 (2026-03-24)
-------------------

8.10.0 (2026-03-04)
-------------------
* Skip test_ros2trace's tracing tests for now (`#218 <https://github.com/ros2/ros2_tracing/issues/218>`_)
* Contributors: Christophe Bedard

8.9.0 (2025-10-08)
------------------
* Allow creating snapshot sessions (`#195 <https://github.com/ros2/ros2_tracing/issues/195>`_)
* Only check test process events in test_runtime_disable (`#193 <https://github.com/ros2/ros2_tracing/issues/193>`_)
* Add runtime tracing opt-out mechanism (`#185 <https://github.com/ros2/ros2_tracing/issues/185>`_)
* Contributors: Christophe Bedard, Michel Hidalgo, Shravan Deva

8.8.1 (2025-07-29)
------------------
* fix setuptools deprecation (`#189 <https://github.com/ros2/ros2_tracing/issues/189>`_)
* Contributors: mosfet80

8.8.0 (2025-07-01)
------------------
* Use timeout for everything in test_ros2trace tests (`#174 <https://github.com/ros2/ros2_tracing/issues/174>`_)
* Contributors: Christophe Bedard

8.7.0 (2025-04-24)
------------------

8.6.0 (2025-04-17)
------------------
* Add timeout to test_ros2trace tests that wait on stdout (`#167 <https://github.com/ros2/ros2_tracing/issues/167>`_)
* Contributors: Christophe Bedard

8.5.0 (2024-12-20)
------------------

8.4.1 (2024-11-25)
------------------

8.4.0 (2024-10-15)
------------------
* Allow enabling syscalls through ``ros2 trace`` or the Trace action (`#137 <https://github.com/ros2/ros2_tracing/issues/137>`_)
* Contributors: Christophe Bedard

8.3.0 (2024-04-26)
------------------

8.2.0 (2024-04-16)
------------------
* Add explicit context fields test to test_ros2trace (`#107 <https://github.com/ros2/ros2_tracing/issues/107>`_)
* Contributors: Christophe Bedard

8.1.0 (2024-03-27)
------------------
* Allow tracing tests to be run in parallel with other tests (`#95 <https://github.com/ros2/ros2_tracing/issues/95>`_)
* Make test_ros2trace depend on test_tracetools_launch.
* Contributors: Chris Lalancette, Christophe Bedard

8.0.0 (2024-01-23)
------------------
* Switch to custom lttng-ctl Python bindings (`#81 <https://github.com/ros2/ros2_tracing/issues/81>`_)
* Contributors: Christophe Bedard

7.1.0 (2023-08-23)
------------------

7.0.0 (2023-06-09)
------------------

6.4.1 (2023-05-11)
------------------

6.4.0 (2023-04-28)
------------------

6.3.0 (2023-04-18)
------------------
* Move ros2trace tests to new test_ros2trace package (`#63 <https://github.com/ros2/ros2_tracing/issues/63>`_)
* Contributors: Christophe Bedard

6.2.0 (2023-04-18)
------------------

6.1.0 (2023-04-13)
------------------

6.0.0 (2023-04-12)
------------------

5.1.0 (2023-03-02)
------------------

5.0.0 (2023-02-14)
------------------

4.1.0 (2022-03-29)
------------------

4.0.0 (2022-01-20)
------------------

3.1.0 (2021-08-11)
------------------

3.0.0 (2021-07-26)
------------------

2.3.0 (2021-03-31)
------------------

2.2.0 (2021-03-29)
------------------

2.1.0 (2021-01-13)
------------------

2.0.0 (2020-10-12)
------------------

1.0.3 (2020-07-27)
------------------

1.0.1 (2020-05-27)
------------------

1.0.0 (2020-04-24)
------------------

0.3.0 (2020-03-04)
------------------

0.2.12 (2019-12-09 13:17)
-------------------------

0.2.11 (2019-12-09 10:47)
-------------------------

0.2.10 (2019-11-17)
-------------------

0.2.9 (2019-10-18)
------------------

0.2.8 (2019-10-14)
------------------

0.2.7 (2019-09-09)
------------------

0.2.6 (2019-08-16)
------------------

0.2.5 (2019-08-15)
------------------

0.2.4 (2019-08-14)
------------------

0.2.3 (2019-08-05)
------------------

0.2.2 (2019-08-01)
------------------

0.2.1 (2019-07-31)
------------------

0.2.0 (2019-07-30)
------------------

0.1.1 (2019-07-16)
------------------

0.1.0 (2019-07-11)
------------------
