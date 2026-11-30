# Reliable, ordered planner -> server protocol. COMMIT/CANCEL carry only ids.
uint8 OFFER=0
uint8 COMMIT=1
uint8 CANCEL=2
uint8 ACTIVATE=3
uint8 action
int64 previous_id
Bspline trajectory
