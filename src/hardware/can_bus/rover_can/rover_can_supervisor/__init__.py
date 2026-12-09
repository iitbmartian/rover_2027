"""can_supervisor of rover_can: the lifecycle of every CAN driver and one summary of the CAN system.

Plain classes in status/ (what to show), control/ (what to do) and collectors/ (what to read from
the machine); the node and its message conversions sit beside this file. Run it with
`ros2 launch rover_can can.launch.py` (supervisor:=true) or `ros2 run rover_can can_supervisor`.
"""
