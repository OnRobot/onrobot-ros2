# SDK status and host observations for one independent sensor.
uint8 INITIAL=0
uint8 UNCHANGED=1
uint8 ADVANCED=2
uint8 WRAPPED=3
uint8 DISCONTINUITY=4
uint8 OBSERVATION_GAP=5
# False until a complete response. All reported fields below then become available.
bool observed
uint32 status
bool valid
bool warning
bool timed_out
uint16 source_token
uint8 token_observation
# SDK freshness at receipt, retained on republication. This alone is not usable now.
bool fresh_at_receipt
bool last_change_age_available
float64 last_change_age_s
bool accepted_update_age_available
float64 accepted_update_age_s
# Healthy status, SDK freshness gate, recent accepted update and response, no fault.
bool usable
# Number of healthy forward updates observed by this collector, not token increments.
uint64 observed_accepted_update_count
