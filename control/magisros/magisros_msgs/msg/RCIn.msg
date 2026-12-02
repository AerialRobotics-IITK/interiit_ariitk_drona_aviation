# RC channels as seen by the flight controller (MSP_RC), firmware order:
# roll, pitch, yaw, throttle, aux1..aux4. Values in microseconds (1000..2000).
std_msgs/Header header
uint16[] channels
