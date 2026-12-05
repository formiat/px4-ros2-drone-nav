# The bodies the obstacle memory follows moving, published with every scan it
# integrates (roadmap item 21, specification K66), stamped with the scan's
# acquisition time; an empty list says the memory follows none.
std_msgs/Header header
uint64 sequence
MovingBody3D[] bodies
# The places of the clusters the scan saw stepping that the memory does not
# read as bodies and the thermal core's frame did not hold, where a turn of
# the heading would bring them into it (specification K87): the look they are
# owed, and no body to the planner's law.
geometry_msgs/Point[] unread_places
