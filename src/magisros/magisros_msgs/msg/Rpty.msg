# Stick override, held until the next message: roll, pitch, throttle, yaw in microseconds
# (1000..2000, 1500 = centre). 0 = release that channel to the default (centre sticks;
# throttle 0 = hold in ALTHOLD). All four 0 = release the override completely.
# AUX switches are not here: it cannot arm (AUX4 follows the arm latch).
uint16 roll
uint16 pitch
uint16 throttle
uint16 yaw
