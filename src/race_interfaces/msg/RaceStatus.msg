builtin_interfaces/Time stamp
string state            # WAITING | COUNTDOWN | RACING | FINISHED
int32 countdown         # 3,2,1,0 during COUNTDOWN
int32 total_laps
float32 elapsed
string winner           # empty until someone finishes
race_interfaces/CarStanding[] standings
