# One wheel, an element of DriveSlip.
string wheel              # fl, fr, bl or br
bool slipping
float32 slip_ratio        # (wheel speed - ground speed) / ground speed, along the roll direction
float32 residual          # m/s, wheel speed minus the rigid-body fit of all 4
float32 ground_speed      # m/s, the ground under the wheel along its roll direction
