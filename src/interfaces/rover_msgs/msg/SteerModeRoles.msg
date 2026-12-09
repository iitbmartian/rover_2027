# One steering mode and what each operator axis does in it. One row of SteerModes.
# A role is speed, yaw, spin, aim or none. speed is a speed command, yaw a body yaw rate, spin a spin
# rate, aim a steering rate, and none an axis the mode ignores.
string name        # the name to send in SetSteerMode
string linear_x    # role of the forward axis
string linear_y    # role of the sideways axis
string angular_z   # role of the turn axis
