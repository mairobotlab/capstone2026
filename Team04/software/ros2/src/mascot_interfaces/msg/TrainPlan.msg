# One motion of the docked train. Every member's train_agent runs it from these same numbers, starting at the same
# time, each on its own odometry: the network carries the plan once, not the motion (a hotspot outage mid-motion does
# not leave one module driving while the others stop).
uint32 id
string[] members                     # the docked train, head first
builtin_interfaces/Time start        # when every member starts: far enough ahead for the plan to reach them all
float32 distance_m                   # a straight run along the train's axis (+ forward), or
float32 angle_rad                    # a turn on the spot (+ left), when distance_m is 0
float32 v_max                        # m/s
float32 a_max                        # m/s^2
float32 w_max                        # rad/s
float32 dw_max                       # rad/s^2
float32 stop_tol_m                  # a run ends within this of its distance (0: the agent's own, 1 mm: the skills)
float32[] then_distance_m            # motions made after this one, in turn, each a run (m) or, where its distance is
float32[] then_angle_rad             # 0, a turn (rad): each starts once every member holds the end of the one before
