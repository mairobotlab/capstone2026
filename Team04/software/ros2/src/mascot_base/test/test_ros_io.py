def test_every_runs_on_the_simulated_clock_after_it_moves():
    """Under simulated time Humble's executor woke an idle node 1000-2000 times a wall second for its timers (2026-10-08);
    every() is called from the clock's updates instead: the period's way, after the clock moved."""
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rosgraph_msgs.msg import Clock

    from mascot_base.ros_io import every
    ctx = Context()
    rclpy.init(context=ctx, domain_id=231)
    try:
        node = Node('every_test', context=ctx, parameter_overrides=[Parameter('use_sim_time', value=True)])
        seen = []
        every(node, 0.1, lambda: seen.append(node.get_clock().now().nanoseconds))
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(node)

        def clock(t):                                               # as a /clock message sets it
            m = Clock()
            m.clock.sec, m.clock.nanosec = divmod(round(t * 1e9), 10 ** 9)
            node._time_source.clock_callback(m)
            ex.spin_once(timeout_sec=0.05)
        for k in range(1, 26):                                      # 20 ms a message for 0.5 s
            clock(0.02 * k)
        assert seen == [120_000_000, 220_000_000, 320_000_000, 420_000_000]
        clock(1.0)                                                  # a jump over several periods: once
        assert len(seen) == 5
        for t in (0.0, 0.05, 0.1):                                  # a reset takes the clock back: due a period on
            clock(t)
        assert seen[5:] == [100_000_000]
    finally:
        rclpy.shutdown(context=ctx)
