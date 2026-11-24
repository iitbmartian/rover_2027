# Test control for injecting noise into one wheel measurement.
#
# Sent to a wheel relay node, which then publishes pure Gaussian noise in place of the real
# measurement, to check how state estimation copes with bad wheel data. For simulation and
# bench testing only, never for a driving rover.
#
# With noisy_mode true, the relay publishes random wheel speeds drawn from a normal distribution
# (mean, stddev) and limits them to the maximum speed set in the relay.
# With noisy_mode false, the relay returns to normal operation and mean and stddev are ignored.
#
# From Python, give mean and stddev as floats such as 0.0, not integers. The generated Python
# type accepts an integer, then publishing aborts the process, or in a release build sends
# wrong values.

bool noisy_mode      # true: publish noise, false: normal operation
float64 mean         # m/s, mean of the injected wheel speed, positive is forward
float64 stddev       # m/s, standard deviation of the injected wheel speed, 0.0 or larger
