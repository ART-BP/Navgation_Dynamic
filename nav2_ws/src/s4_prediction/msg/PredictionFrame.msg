# A synchronized snapshot. All positions use this frame and observation time.
std_msgs/Header header
uint64 episode
uint8 OK=0
uint8 EMPTY=1
uint8 TRACK_LOST=2
uint8 STALE=3
uint8 INVALID_INPUT=4
uint8 FRAME_ERROR=5
uint8 MODEL_ERROR=6
uint8 status
# TRACK_LOST may contain predictions for the remaining observed IDs.
uint32[] missing_ids
PedestrianPrediction[] predictions
