# Opposing contact-face distances in metres, independent of grip direction.
# External: inner contact faces. Internal: outer contact faces.
# GripperState.task_aperture remains external aperture for parallel grippers.
uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_DEVICE_COMPENSATED=1
uint8 SOURCE_DECLARATIVE=2

std_msgs/Header header
# Sample identity/time of primary feedback, not publication.
uint64 sample_sequence
builtin_interfaces/Time received_time
builtin_interfaces/Duration sample_age

bool external_span_valid
float64 external_span
uint8 external_span_source
bool internal_span_valid
float64 internal_span
uint8 internal_span_source

# Connection/configuration limits, not measurements.
bool internal_limits_valid
float64 minimum_internal_span
float64 maximum_internal_span
