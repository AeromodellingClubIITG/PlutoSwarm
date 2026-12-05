# Trajectory setpoint for one drone (world ENU), sent by the mission node on /pluto_N/cmd_target.
# drone_manager tracks `position` and adds `velocity` as feed-forward (the planner's dP/dt).
# Also the evaluator's p_des (doc 04 section 4).
std_msgs/Header header
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
float32 yaw                  # rad, world ENU
