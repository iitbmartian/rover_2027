# Quality of the radio link from the probes link_echo returned, published by rover_comms' link_probe.
# The level drives the camera bitrate; the e-stop path uses the heartbeat alone, never this.

uint8 OK=0
uint8 DEGRADED=1                # round trip or loss rising
uint8 POOR=2
uint8 LOST=3                    # no reply for a while, or none yet

std_msgs/Header header
float32 rtt_ms                  # ms, smoothed round trip, -1: no reply yet
float32 rtt_p95_ms              # ms, 95th percentile of the round trips in the window, -1: no reply yet
float32 loss_pct                # %, probes of the window that got no reply in time
float32 phy_mbps                # Mbit/s, rate the radio reports, -1: unknown
uint8 level                     # OK to LOST: worse at once, better one step per recovery period
