# Capture initialization and runtime events with dual-session tracing

Use dual-session tracing when you want to start recording runtime events after
your nodes have already started. A launch action keeps initialization events in
a snapshot session. When you start the runtime session, `ros2 trace` writes
the initialization snapshot and begins recording runtime events separately.

## Prerequisites

Use a Linux system with a sourced ROS 2 Rolling installation that includes
`ros2trace` and `tracetools_launch`. Install `babeltrace2` to read the
recorded events. Check that tracing is enabled with the command below.

```bash
ros2 run tracetools status
```

If `tracetools_launch_examples` is missing, add this repository to the
`src` directory of a colcon workspace and run the following commands from
the workspace root with ROS 2 Rolling sourced.

```bash
colcon build --packages-select tracetools_launch_examples
source install/setup.bash
```

## Record a trace

1. In the first terminal, launch the example and wait for the `ping` and
   `pong` processes to start. Leave the launch running.

   ```bash
   ros2 launch tracetools_launch_examples example_dual_session.launch.py
   ```

2. In a second terminal, source the same ROS 2 environment and start recording.
   Use `my-dual-session`, the session name set by the example launch file.
   This writes the initialization snapshot and starts recording runtime events.

   ```bash
   ros2 trace start my-dual-session --dual-session
   ```

3. Let the nodes exchange messages for a few seconds, then stop recording in
   the second terminal. Stop the example with **Ctrl+C** in the first terminal.

   ```bash
   ros2 trace stop my-dual-session --dual-session
   ```

## Verify the recording

Use the trace paths printed by `ros2 trace start`. With the default trace
directory, the commands below show example events from each trace.

```bash
trace_dir="$HOME/.ros/tracing/my-dual-session"
babeltrace2 "$trace_dir/snapshot" | grep 'ros2:rcl_node_init'
babeltrace2 "$trace_dir/runtime" | grep 'ros2:callback_start'
```

The snapshot should contain `ros2:rcl_node_init` events with the `ping`
and `pong` node names. The runtime trace should contain
`ros2:callback_start` events from callbacks that ran after recording started.
If you set `ROS_TRACE_DIR` or `ROS_HOME`, use the paths reported by the CLI.

See the [dual-session options](../README.md#dual-session-tracing) for pausing
and resuming recording.
