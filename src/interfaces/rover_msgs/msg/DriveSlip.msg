# Wheel slip from the slip detector, on mobility/slip.
std_msgs/Header header
bool any                  # a wheel or the whole rover slips
bool vehicle              # the whole rover slides: the IMU disagrees with the wheels
bool stuck                # the wheels turn and the rover does not move
float32 reference_vx      # m/s, body speed reference, forward positive
float32 reference_vy      # m/s, left positive
WheelSlip[] wheels        # all 4
