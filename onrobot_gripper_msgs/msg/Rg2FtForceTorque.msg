# Reported components in SDK x, y, z order. Wrench topics identify the supplied
# left/right fingertip frames. Physical calibration must be checked separately.
# These may already include device bias/filtering; they are not raw ADC values.
# Missing values are NaN. Retained invalid values are for diagnosis only.
float64[3] force_n
float64[3] torque_nm
Rg2FtSensorHealth health
