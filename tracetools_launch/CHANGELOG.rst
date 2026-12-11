^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tracetools_launch
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

9.1.0 (2026-12-11)
------------------
* Fix tracetools_launch docs generation hanging (`#296 <https://github.com/ros2/ros2_tracing/issues/296>`_)
* Split tracetools_launch examples into a separate package (`#293 <https://github.com/ros2/ros2_tracing/issues/293>`_)
  * Add missing launch_xml and launch_yaml dependencies to tracetools_launch
  tracetools_launch installs example launch files in the XML and YAML
  frontend formats, so it needs launch_xml and launch_yaml at runtime.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  * Move the example launch files to tracetools_launch_examples
  tracetools_launch provides the Trace action in a frontend-agnostic way,
  but the example launch files it installed need launch_xml, launch_yaml,
  and nodes to run. Those are requirements of the examples, not of the
  action, and the nodes came from test_tracetools, which a non-test
  package should not depend on.
  Move the examples to a new tracetools_launch_examples package that
  declares what they need, and drop the launch_xml and launch_yaml
  dependencies from tracetools_launch again. The examples now use the
  talker and listener nodes from demo_nodes_cpp instead of test_ping and
  test_pong from test_tracetools.
  Since talker and listener run until interrupted, the sanity workflow
  now stops the example launch after a few seconds.
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
  * Use ping and pong nodes from tracetools_launch_examples in the examples
  Depending on demo_nodes_cpp made the ros2_tracing repository depend on
  the demos repository, which itself depends on ros2_tracing through
  rclcpp. That adds another repository to the set that has to be released
  together.
  Instead, add two small rclcpp nodes to tracetools_launch_examples and
  use those in the example launch files: ping publishes periodically and
  pong replies to each message. This makes the package an ament_cmake
  package. The nodes run until interrupted.
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
  * Fixes from review.
  ---------
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Add a pytest timeout to the ros2_tracing Python packages. (`#277 <https://github.com/ros2/ros2_tracing/issues/277>`_)
  Without a timeout, a hung test (such as test_tracetools_launch on
  nightly_linux-aarch64_release `#3745 <https://github.com/ros2/ros2_tracing/issues/3745>`_) blocks the CI job until the
  overall 10 hour build timeout.  Add a 900 second per-test timeout to
  the shared pytest.ini, matching launch, launch_ros, and sros2, and add
  python3-pytest-timeout as a test_depend of each package using it.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Chris Lalancette, Christophe Bedard

9.0.1 (2026-11-03)
------------------
* Bump LTTng version to v2.14 in links (`#271 <https://github.com/ros2/ros2_tracing/issues/271>`_)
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
* tracetools_launch: use parse_if_substitutions for non-string action params (`#234 <https://github.com/ros2/ros2_tracing/issues/234>`_)
* Contributors: Sarthak Bagga

8.9.0 (2025-10-08)
------------------
* Add example launch files for snapshot mode (`#206 <https://github.com/ros2/ros2_tracing/issues/206>`_)
* Allow creating snapshot sessions (`#195 <https://github.com/ros2/ros2_tracing/issues/195>`_)
* Add launch files with preconfigured dual session (`#196 <https://github.com/ros2/ros2_tracing/issues/196>`_)
* Add support for starting tracing at runtime (`#191 <https://github.com/ros2/ros2_tracing/issues/191>`_)
* Contributors: Shravan Deva

8.8.1 (2025-07-29)
------------------
* fix setuptools deprecation (`#189 <https://github.com/ros2/ros2_tracing/issues/189>`_)
* Contributors: mosfet80

8.8.0 (2025-07-01)
------------------
* Make trace action parameters substitutable for xml and yaml launch files (`#188 <https://github.com/ros2/ros2_tracing/issues/188>`_)
* Make trace action parameters substitutable (`#187 <https://github.com/ros2/ros2_tracing/issues/187>`_)
* Address typing issues reported by mypy in tracetools_launch (`#184 <https://github.com/ros2/ros2_tracing/issues/184>`_)
* Contributors: Christophe Bedard, Shravan Deva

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
* Allow enabling syscalls through ``ros2 trace`` or the Trace action (`#137 <https://github.com/ros2/ros2_tracing/issues/137>`_)
* Contributors: Christophe Bedard

8.3.0 (2024-04-26)
------------------

8.2.0 (2024-04-16)
------------------
* Replace all occurences of index.ros.org (`#114 <https://github.com/ros2/ros2_tracing/issues/114>`_)
* Contributors: Chris Lalancette

8.1.0 (2024-03-27)
------------------
* Use single underscore for private vars in Python (`#92 <https://github.com/ros2/ros2_tracing/issues/92>`_)
* Improve tracing configuration error reporting (`#85 <https://github.com/ros2/ros2_tracing/issues/85>`_)
* Fix warnings when using mypy 1.8.0. (`#89 <https://github.com/ros2/ros2_tracing/issues/89>`_)
* Contributors: Chris Lalancette, Christophe Bedard

8.0.0 (2024-01-23)
------------------
* Remove extra single quote in LdPreload debug log (`#79 <https://github.com/ros2/ros2_tracing/issues/79>`_)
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

6.2.0 (2023-04-18)
------------------
* Error out if trace already exists unless 'append' option is used (`#58 <https://github.com/ros2/ros2_tracing/issues/58>`_)
* Improve 'ros2 trace' command error handling & add end-to-end tests (`#54 <https://github.com/ros2/ros2_tracing/issues/54>`_)
* Make subbuffer size configurable with Trace action (`#51 <https://github.com/ros2/ros2_tracing/issues/51>`_)
* Contributors: Christophe Bedard, Christopher Wecht

6.1.0 (2023-04-13)
------------------

6.0.0 (2023-04-12)
------------------
* Enable document generation using rosdoc2 for ament_python pkgs (`#50 <https://github.com/ros2/ros2_tracing/issues/50>`_)
* Contributors: Yadu

5.1.0 (2023-03-02)
------------------

5.0.0 (2023-02-14)
------------------
* Remove deprecated context_names parameter (`#38 <https://github.com/ros2/ros2_tracing/issues/38>`_)
* Contributors: Christophe Bedard

4.0.0 (2022-01-20)
------------------
* Disable kernel tracing by default
* Don't require kernel tracer and detect when it's not installed
* Add support for preloading pthread and dl instrumentation shared libs
* Remove profile_fast option and consider LD_PRELOADing both libs
* Improve event matching for shared lib preloading
* Improve LdPreload action's lib-finding function and add proper tests
* Fix multiple LdPreload actions not working and add test
* Deprecate 'context_names' param and replace with 'context_fields'
* Support per-domain context fields for the Trace action
* Improve LdPreload.get_shared_lib_path() for when a static lib may exist
* Move some tests from tracetools_launch to test_tracetools_launch
* Expose Trace action as frontend action and support substitutions
* Contributors: Christophe Bedard, Ingo Lütkebohle

2.1.0 (2021-01-13)
------------------
* Allow configuring tracing directory through environment variables
* Contributors: Christophe Bedard

1.0.1 (2020-05-27)
------------------
* Deprecation fixes
* Contributors: Christophe Bedard

1.0.0 (2020-04-24)
------------------
* Document what kind of lib_name LdPreload expects
* Add logs for LdPreload action on success or failure
* Contributors: Christophe Bedard

0.3.0 (2020-03-04)
------------------
* Add logs for trace action init and fini
* Expose context enabling through CLI and Trace action
* Extract LdPreload action from Trace action to support preloading any lib
* Contributors: Christophe Bedard

0.2.12 (2019-12-09)
-------------------
* Use imperative mood in constructor docstring.
* Contributors: Christophe Bedard, Steven! Ragnarök

0.2.11 (2019-12-09)
-------------------
* Register Python packages in the ament index
* Contributors: Christophe Bedard

0.2.7 (2019-09-09)
------------------
* Fix missing ament_xmllint dependency
* Contributors: Christophe Bedard

0.2.5 (2019-08-15)
------------------
* Check if OS is Windows when getting shared lib path
* Contributors: Christophe Bedard

0.2.4 (2019-08-14)
------------------
* Add LD_PRELOAD support for profiling in Trace action
* Contributors: Christophe Bedard

0.2.3 (2019-08-05)
------------------
* Add append_timestamp option for trace action
* Contributors: Christophe Bedard

0.2.2 (2019-08-01)
------------------
* Revert "Replace special character to fix encoding issue"
* Contributors: Christophe Bedard

0.2.1 (2019-07-31)
------------------
* Replace special character to fix encoding issue
* Contributors: Christophe Bedard

0.1.0 (2019-07-11)
------------------
* Add tracing integration into launch
* Contributors: Christophe Bedard, Ingo Lütkebohle
