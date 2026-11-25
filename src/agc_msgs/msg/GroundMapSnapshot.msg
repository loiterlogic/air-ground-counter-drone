# 风险图及同一快照中的自车遮挡证据（ADR-0063）。
# 每个候选粗格的位图按细格列优先、行递增编码，置位表示归属自车（车体或其误差带）。
# 未置位的子格有自由证据。消费者须用当前车体重新验证置位子格。
nav_msgs/OccupancyGrid map
builtin_interfaces/Time odom_stamp
builtin_interfaces/Time observation_stamp
float64 half_length_m
float64 half_width_m
# 车体外的量化与定位误差带（与规划器 footprint_margin 同源）；0 = 仅车体。
float64 margin_m
uint8 fine_factor
uint32[] coarse_indices
uint64[] self_masks
