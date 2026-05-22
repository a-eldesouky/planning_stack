# A place ahead of the ego where it must be stopped.

string REASON_TRAFFIC_LIGHT = "traffic_light"
string REASON_LEAD_VEHICLE = "lead_vehicle"

float32 distance   # distance from the ego center along the path [m]
string reason      # source of the stop, one of the REASON_* constants
