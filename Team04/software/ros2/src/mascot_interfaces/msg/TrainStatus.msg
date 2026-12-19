# A train member's view of the running plan, about 20 times a second. A member that stops a plan says so here
# (state aborted): the others stop when they hear it.
uint32 plan_id
string robot
string state                         # idle | waiting | ready (has heard every member) | running | done | aborted
float32 progress                     # done so far by its own odometry: m along its start heading, or rad turned
float32 remaining                    # left to go by the train's reckoning (the first member's progress; m or rad)
float32 dock_gap_mm                  # the gap to its leader seen by its camera (NaN: leads, or not seen)
string reason                        # why it stopped, when it did
builtin_interfaces/Time stamp
uint8 segment                        # which of the plan's motions it is on (0 the first, then the then_ ones in turn)
builtin_interfaces/Time held         # when it began holding that motion's end (zero: not holding)
