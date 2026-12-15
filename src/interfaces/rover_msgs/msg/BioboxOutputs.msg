# The LED and Peltier of one biobox. The dashboard publishes it as a request on biobox/output_request,
# box_supervisor sends it to biobox_driver on relay_commands, biobox_driver publishes the board's own
# state on biobox/board_state, and box_supervisor publishes the confirmed state on biobox/output_state.
std_msgs/Header header
uint8 box         # 1 to 4, 0: no box
bool led          # true: on
bool peltier      # true: on. The board turns it off 10 s after the last "on" (configs/bio/biobox.yaml)
bool confirmed    # true: the board's state packet shows these values. Unused in a request
