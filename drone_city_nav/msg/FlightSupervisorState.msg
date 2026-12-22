# The flight supervisor's declaration (specification K104): the rung of the
# failsafe ladder (K90) it asks for and what asks it: the watched process whose
# silence does, or the safety area the vehicle is outside (K131). Published
# every 250 ms and at once on a change, so the topic is also the supervisor's
# own heartbeat: the executor reads its silence as a rung.
uint8 CAUSE_NONE=0
uint8 CAUSE_PLANNER=1
uint8 CAUSE_OFFBOARD=2
uint8 CAUSE_OBSTACLE_MEMORY=3
uint8 CAUSE_ESTIMATOR=4
uint8 CAUSE_MISSION_MONITOR=5
uint8 CAUSE_AREA=6

builtin_interfaces/Time stamp
# 0: none; 1: hover; 2: the landing where the vehicle stands; 3: the landing
# without an estimate.
uint8 rung
uint8 cause
