# 对应 common/types/trajectory_state.h 的 TrajectoryState
std_msgs/Header header
geometry_msgs/Pose real_time_point
uint8 real_sensor_on_flag
uint8 real_forklift_up_flag
uint8 real_arrive_goal_pose
uint8 align_failed_flag   # 对准失败标志（0正常，1对准失败/放弃）
uint8 idx_in_global
