# Gravity from the slope estimator and the slope term in use, on
# mobility/slope.
std_msgs/Header header
bool ready                # false: no estimate yet, the slope term is 0
float32 trust             # 0 to 1
float32 pitch             # rad, nose down positive (REP 103)
float32 roll              # rad, left side up positive (REP 103)
float32 k_slope           # duty per unit sin(slope), in use
float32 cg_height         # m, in use
uint32 learned            # parked calibrations applied since start
float32 max_duty          # largest slope duty added this step, -1 to 1
