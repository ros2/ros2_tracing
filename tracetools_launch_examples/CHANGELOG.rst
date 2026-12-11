^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tracetools_launch_examples
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

9.1.0 (2026-12-11)
------------------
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
* Contributors: Chris Lalancette
