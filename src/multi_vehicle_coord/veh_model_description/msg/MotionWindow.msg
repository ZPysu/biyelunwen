# 机体系同一时间窗内的运动测量。所有时间使用同一 ROS 时钟。
builtin_interfaces/Time start
builtin_interfaces/Time finish
builtin_interfaces/Time stamp
builtin_interfaces/Time published
string frame_id
string source
float64 duration_s
float64 speed_mps
float64 speed_variance
float64 accel_mps2
float64 gyro_radps
bool has_wheel_yaw
float64 wheel_yaw_radps
