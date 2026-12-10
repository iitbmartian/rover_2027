# Progress of a tuning run, from autotune on mobility/autotune/status.
uint8 WAIT=0              # waiting for the drive to run and the e-stop to be released
uint8 PRECHECK=1          # noise at rest, feedback jitter
uint8 SETTLE=2
uint8 EXCITE=3            # moving the wheels to identify each joint
uint8 FIT=4               # model fit and gain rules
uint8 APPLYING=5          # new gains set, verified, rolled back on a miss
uint8 FINISHED=6
uint8 ABORTED=7
std_msgs/Header header
uint8 phase
string joint              # the joint this line is about, empty for the whole run
bool warning              # a rejection, rollback or abort
string text               # the line, as the operator should read it
