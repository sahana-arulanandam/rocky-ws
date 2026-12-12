std_msgs/Header header
string state                    # IDLE PREFLIGHT INITIAL_OBSERVATION EXPLORING PAUSED VERIFYING_COMPLETION
                                # RETURNING_TO_START STOPPING AWAITING_REVIEW AWAITING_FILENAME SAVING
                                # AWAITING_TRANSFER DONE CANCELLED
string sub_state
string mode                     # global | room
string last_event
float32 elapsed_s
float32 explored_area_m2
float32 boundary_closure        # 0..1 share of the explored outline that is wall (not open frontier)
float32 distance_travelled_m
uint16 frontiers_eligible
uint16 frontiers_blacklisted
uint16 frontiers_unreachable
uint16 goals_sent
uint16 goals_succeeded
uint16 goals_failed
geometry_msgs/PoseStamped current_goal
int16 current_room_id           # -1 when not applicable
RoomInfo[] rooms
string outcome                  # empty until exploration has ended
string outcome_reason
string return_status            # NOT_REQUESTED | REACHED | FAILED | PENDING | SKIPPED
string saved_map_name
string saved_map_directory
bool transferred
