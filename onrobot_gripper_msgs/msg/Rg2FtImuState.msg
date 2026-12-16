# Publication time. No shared TF frame: tilt and acceleration use different axes.
std_msgs/Header header
# Estimated host response time: publication time minus steady-clock response age.
# This is not the sensor acquisition time.
# In Isaac this is the simulation acquisition time, retained during Pause.
builtin_interfaces/Time received_time
bool available
bool usable
# The current device supplies tilt only, with yaw fixed to zero.
# Isaac also supplies tilt only, with no heading measurement.
bool yaw_observed
# Device tilt quaternion, w/x/y/z. Not an absolute gripper-base orientation.
# Simulated attitude uses the same tilt axes; rg2ft/imu uses imu_link axes.
float64[4] tilt_wxyz
# Native sensor acceleration including gravity, in m/s^2.
# The tilt calculation reverses the native X/Y axes; these remain raw sensor axes.
float64[3] acceleration_m_s2
float64 response_age_s
