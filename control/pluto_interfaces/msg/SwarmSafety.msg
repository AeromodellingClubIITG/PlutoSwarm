# Separation monitor output (doc 01 layer 4), /swarm/safety. The mission node freezes trajectory
# progress (all drones hold their current setpoints) while `freeze` is true.
std_msgs/Header header
bool freeze
float32 min_sep_m            # current minimum pairwise distance (estimated positions)
float32 min_sep_pred_m       # minimum pairwise distance predicted `horizon` s ahead
uint8 drone_a                # closest pair (drone ids), 0 = none
uint8 drone_b
string reason
bool emergency_land          # true when predicted separation < critical_land_dist (0.40 m)
float32 max_sep_m            # current maximum pairwise distance
float32 max_sep_pred_m       # maximum pairwise distance predicted at horizon
uint8 far_drone_a            # farthest pair (drone ids), 0 = none
uint8 far_drone_b
bool bring_closer            # true when separation > 1.20 m or predicted > 1.50 m
