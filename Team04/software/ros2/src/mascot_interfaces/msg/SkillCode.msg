# What a skill's action result says went wrong (the `code` of Dock, Undock, LoadBox and Unload results), for the mission
# controller to choose what to do; the result's outcome says it in words. [The controller's reaction.]
uint8 OK=0              # done [on to the next step]
uint8 NOT_FOUND=1       # its camera (or other sensor) did not find the target [look again, update what is known]
uint8 BLOCKED=2         # it could not get there: blocked, stuck on the floor, its wheels slipping [approach from elsewhere]
uint8 MISALIGNED=3      # it could not line up or seat [try once more]
uint8 LOST=4            # it had the target and lost it: a box that slipped away, a tag lost on the way [find it, try again]
uint8 FULL=5            # no room left in the passage [deliver first]
uint8 TIMEOUT=6         # out of time [try once more, then skip]
uint8 HARDWARE=7        # a servo, hook, wheel or sensor is at fault: a hook that does not move, no hook reading [stop: manual]
uint8 COMMS=8           # a train member does not answer [wait]
uint8 ABORTED=9         # cancelled by the caller
uint8 REFUSED=10        # not done as asked: the wrong robot, not docked, a precondition not met [a caller's mistake: no retry]
uint8 FAILED=11         # it got there and tried, but it did not work (the outcome says why) [try once more, then skip]
