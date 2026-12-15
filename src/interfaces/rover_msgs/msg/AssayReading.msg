# The concentrations of every tube of the active biobox from one sampled camera frame. Published by
# assay_supervisor of rover_biobox on biobox/readings, once per sample during an assay run.
std_msgs/Header header   # stamp: the frame's capture time, mapped to ROS time by biobox_driver
TubeReading[] tubes
