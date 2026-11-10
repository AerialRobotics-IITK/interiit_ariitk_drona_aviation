# All markers found in one camera frame (an empty list is published too: it tells the EKF that
# the camera is alive and saw nothing).
# stamp = mid-exposure of the rows the markers were imaged on (frame stamp + rolling-shutter row time)
# frame_id = camK_optical
std_msgs/Header header
uint8 camera_index      # 1 or 2 (cam1 / cam2)
float64[4] k            # fx, fy, cx, cy of the undistorted pinhole model
float32 exposure_s
MarkerCorners[] markers
