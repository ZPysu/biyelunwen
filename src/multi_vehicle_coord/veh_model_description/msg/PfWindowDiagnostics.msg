# 窗末时间。下列三元素计数按 GPS、激光、深度相机排列，每次发布后清零。
builtin_interfaces/Time stamp
# used 只计独立 PF，避免双 PF 重复计数。late 含已过期及窗口缺口，overflow 为队列淘汰。
uint32[3] used
uint32[3] late
uint32[3] overflow
uint32 camera_rejected
uint32 camera_points
string wheel_source
float64 speed_mps
float64 gyro_radps
float64 accel_mps2
# 判据和实际更新可能选用不同的测距时刻。无共同观测时 decision_ns 为 0。
string decision
int64 decision_ns
string candidate
uint32 confirmations
string downweighted_peer
# 每条实际采用的测距占一个元素，状态时差等于邻车状态时刻减测距时刻。
string[] peers
int64[] range_ns
int64[] state_offset_ns
float64[] weights
