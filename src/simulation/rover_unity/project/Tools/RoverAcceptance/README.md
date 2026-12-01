# Rover acceptance suite (Unity)

Headless version of the scenarios and thresholds in the rover controls document (not ported yet)
section 12. Builds a flat-ground scene with the coupled rover prefab in a throwaway project
under `/tmp/rover_acceptance`, so it never runs `mars_1` or its capturer.

    Tools/RoverAcceptance/run_suite.sh mesh_all
    Tools/RoverAcceptance/run_suite.sh cyl all "wheelCollision=1"
    Tools/RoverAcceptance/run_suite.sh pidonly "pid_45,pid_hold_30" "pid.steerKp=600"

Overrides set any public field on RoverDriveController, `pid.*` on its ExplicitPidController,
and `coupler.*` on RockerDifferentialCoupler.

**Reading the shake check:** the spec's 1 m/s² limit is a Gazebo baseline. The imported
wheel colliders are convex polygons, which vibrate the chassis at the facet rate in every
mode (~4-5 m/s², ~0.15 mm amplitude). Judge the PID modes against the ideal modes in the
same manoeuvre, as the spec's section 10.1 says. Only `wheelCollision=2` (Sphere) is truly smooth.
