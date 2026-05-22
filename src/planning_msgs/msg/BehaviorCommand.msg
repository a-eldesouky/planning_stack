# BehaviorCommand.msg
#
# Output of the behavior planner. The lateral maneuver is an exclusive choice;
# longitudinal limits from every active behavior are combined: the speed limit is
# the minimum of all limits and every stop is listed (the nearest one binds).

uint8 MANEUVER_LANE_FOLLOW    = 0
uint8 MANEUVER_AVOID_OBSTACLE = 1

std_msgs/Header header
uint8 maneuver
float32 speed_limit                    # upper bound on speed everywhere on the path [m/s]
planning_msgs/StopConstraint[] stops   # all active stops
string reason                          # constraint that currently binds (for logs)
