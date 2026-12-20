# Relative to PredictionFrame.header.stamp. SI units throughout.
builtin_interfaces/Duration time_from_start
geometry_msgs/Point center
# DtACI quantile of center error only. NEVER includes the body.
float64 error_radius
# Number of time-aligned residuals used for this ID and this offset.
uint64 calibration_count
