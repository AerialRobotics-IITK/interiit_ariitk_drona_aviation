# Stick override in transmitter order (MSP_SET_RAW_RC): roll, pitch, throttle, yaw.
# 0 = release that channel to the default (centre sticks; throttle 1500 = hold in ALTHOLD).
# Overrides expire after the node's rc_override_timeout.
uint16 CHAN_RELEASE = 0
uint16[4] channels
