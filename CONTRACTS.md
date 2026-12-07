# GNSS 能力约定 v1

定位、状态和地速来自 Robonix 中央契约。`rtk_status_json` 随 G70 原语提供。
默认使用框架的共享生命周期 `robonix/lifecycle/driver`。

| 约定 | mode / transport | 类型 | 固定端点 |
| --- | --- | --- | --- |
| `robonix/primitive/gnss/fix` | topic_out / ros2 | sensor_msgs/msg/NavSatFix | /gps/fix |
| `robonix/primitive/gnss/rtk_status` | topic_out / ros2 | gnss/msg/GnssStatus | /gps/gnss_status |
| `robonix/primitive/gnss/velocity` | topic_out / ros2 | geometry_msgs/msg/TwistStamped | /gps/velocity |
| `robonix/primitive/gnss/rtk_status_json` | topic_out / ros2 | std_msgs/msg/String | /gps/rtk_status |

## fix

直接绑定现有驱动发布的话题，不复制或改写消息。位置为 GNSS 天线的 WGS 84
经纬度，高程为椭球高，单位米；保留原始 header、status、协方差及其类型。
不是 base_link 位姿，不包含航向、杆臂补偿、地图 datum 或 ENU 转换。
G70 驱动会将 GGA 海拔高与大地水准面差相加得到椭球高。
NavSatFix.status 不能单独区分 RTK FIX 与 FLOAT，须结合 RTK 状态。

## RTK 状态

中央契约的标准状态使用 `gnss/msg/GnssStatus`。构建读取 Robonix 的 GNSS 原语契约，并用 colcon 生成消息。外部驱动模式需同时提供表中的两种状态话题，启动时按各自类型检查。

标准状态的 `fix_stamp` 和协方差来源对应实际发布的最近一条 `NavSatFix`。失锁时，驱动继续发布无解位置和状态。NAV-PVT 无效解不产生地速，`velocity_age_s` 随最近实际地速样本的时间继续增长。标准消息的 `receiver_quality` 来自 GGA，UBX 解算状态由 `state` 表达。

以下兼容 JSON 字段属于 `rtk_status_json`，其中保留了接收机历元和 UBX 测速精度。

`String.data` 为 G70 驱动的 JSON 对象。下列字段是 v1 接口组成部分，原样透传；
允许未来增加字段，消费者应忽略未知字段。不可将此 JSON 直接当其他厂商的通用 RTK IDL。

| 字段 | JSON 类型 | 语义 |
| --- | --- | --- |
| state | string | 接收机解算状态；当前值包括 NO_DATA、STALE、NO_FIX、SINGLE、DGPS、PPS、RTK_FIXED、RTK_FLOAT、DEAD_RECKONING、MANUAL、SIMULATION、UNKNOWN_QUALITY；消费者应容忍未知值 |
| receiver_quality | integer 或 null | GGA quality，4 为固定解，5 为浮点解，0 为无解 |
| rtk_fixed | boolean | 驱动确认数据新鲜、有效且 quality=4 |
| fix_age_s | number 或 null | 距离最近解析 GGA 的秒数 |
| measurement_age_s | number 或 null | 距离最近变化的测量时刻的秒数，防止重复 GGA 被误认为新测量 |
| serial_state | string | 驱动串口状态，OPEN 表示已打开 |
| serial_error | string | 最近串口诊断信息 |
| bad_nmea | integer | 错误 NMEA 数量 |
| ntrip | object | 差分连接状态及接收统计；含 rtcm_age_s（number/null）和 corrections_fresh（boolean） |
| satellites | integer，可省略 | 最近 GGA 的卫星数 |
| hdop | number/null，可省略 | 最近 GGA 的 HDOP |
| differential_age_s | number/null，可省略 | GGA 差分龄期，秒 |
| utc_time | string，可省略 | GGA 原始 UTC 时间字段 |

只有收到新数据时才能更新消费者的接收时刻；两个话题分别检查接收超时，
RTK JSON 的龄期也须检查。STALE、NO_DATA、NO_FIX、未知状态或无效坐标不得
当作有效测量。FLOAT 是否可用由上层定位策略决定。
`rtk_fixed=true` 也不替代应用对差分新鲜度、坐标有效性、时间一致性和精度的判断。

## 接收机地速与位置协方差

中央 `robonix/primitive/gnss/velocity` 使用 ROS 2 `geometry_msgs/TwistStamped`，端点 `/gps/velocity`。
frame `gnss_enu`，linear.x=东速、linear.y=北速（m/s）。来源为校验后的 RMC 地速和真航迹，或 UBX NAV-PVT 的水平地速。
RMC 相同 UTC 的重复数据不刷新测量时间，不提供虚假的速度精度。RTK JSON 新增 `velocity`：source、fresh、age_s、utc_time、stamp_s、reference_frame、covariance_known=false；同时新增 `fix_stamp_s` 以关联两个标准 ROS 消息。
同 UTC 的 GST 提供 latitude/longitude/altitude sigma（m），转换为 NavSatFix 对角协方差；保留对应 GGA 的原 header，不把 GST 后到当成新定位。没有有效 GST 时仍标 UNKNOWN，不从 HDOP 猜精度。
`require_velocity=true` 使激活探测同时要求速度流，用于定位服务；默认 false 保留仅位置的旧用途。必须使用含该扩展的原语版本；实机是否已有 RMC/GST 输出尚未验证，不自动修改接收机配置。
