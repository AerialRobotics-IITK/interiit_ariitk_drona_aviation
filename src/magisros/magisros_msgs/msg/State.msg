# Flight controller state (MSP_STATUS + MSP_BOXIDS), like mavros_msgs/State.
std_msgs/Header header
bool connected
bool armed
bool ok_to_arm
bool calibrating                # accel/gyro calibration in progress
bool mag_calibration_required
bool low_battery
bool crash
bool signal_loss
string mode                     # ALTHOLD, ANGLE, ACRO, DEV (developer mode)
string[] active_boxes           # firmware modes currently active (ARM, ANGLE, BARO, MAG, HEADFREE, ...)
