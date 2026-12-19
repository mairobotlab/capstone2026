from mascot_sim.sim_bridge import stamp


def test_stamps_never_lose_a_second():
    """Sim time summed in steps sits a hair under whole seconds; its stamp must not wrap to the second before."""
    t = 0.0
    for _ in range(20000):
        t += 0.002
        m = stamp(t)
        assert abs(m.sec + m.nanosec * 1e-9 - t) < 1e-6
