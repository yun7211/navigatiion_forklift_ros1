# 对应 common/types/local_trajectory_points.h 的 LocalTrajectory
std_msgs/Header header
TrajectoryPoint[] trajectory
uint8 task_type       # 0正常跟踪 1局部对准
int64 points_cnt
float64 step_length
int64 replan_counter
uint8 plan_state      # 0未规划完成 1规划完成
