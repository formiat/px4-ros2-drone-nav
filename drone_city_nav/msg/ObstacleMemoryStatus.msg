std_msgs/Header header
uint64 producer_instance_id
uint64 sequence
uint64 occupied_cell_count
bool raw_snapshot_published
bool raw_delta_published
bool full_snapshot_published
# The autopilot's estimate reset counters the memory had seen when it posed
# the newest scan of this update (specification K77).
uint8 autopilot_xy_reset_counter
uint8 autopilot_z_reset_counter
