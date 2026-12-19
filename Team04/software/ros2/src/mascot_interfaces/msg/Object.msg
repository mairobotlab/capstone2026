# One thing a robot has found, in its odometry frame (the Objects header says whose).
# kind: box | tower | obstacle | unknown (found, not yet looked at closely by the camera).
uint32 id
float32 x                  # m, <robot>/odom
float32 y
string kind
int8 tier                  # 1..3 for a box, else 0
bool standing              # a box standing on end (else lying)
float32 yaw                # a lying box's long axis, rad in <robot>/odom, 0..pi (either end enters); a standing box's
                           # faces' normal, 0..pi/2 (pushed square to a face it falls straight over); NaN otherwise
float32 confidence         # 0..1: how settled the kind is
uint16 lidar_scans         # scans the lidar saw it in
uint16 camera_looks        # close camera looks that agreed with the kind
builtin_interfaces/Time last_seen
