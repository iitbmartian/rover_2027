# One board's heartbeat and readiness, from its node in rover_can_boards, on hw/<board>/health at each
# reply, each missed reply and every report period. A float not known yet is NaN; an integer is -1.

std_msgs/Header header          # stamp: when this report was made
string board                    # fr, wrist, shoulder, ...
bool ready                      # replies come right and in time, and every ready rule of the class holds
string reason                   # why not ready; empty when ready
float64 heartbeat_delay         # s from the request to its reply; NaN: none yet
float64 last_age                # s since the newest right reply or status heartbeat; NaN: none yet
uint64 wrong_replies            # replies with a wrong sum or length, since start
int8 restarted                  # 1 while the board says it restarted, 0 not, -1 not reported
int32 protocol_version          # protocol version the board reports; -1: not reported
int64 config_hash               # configuration hash the board reports; -1: not reported
string[] flags                  # status bits set, named by the class (steer_cut, filter_fault or magnet_lost, motors_timed_out)
