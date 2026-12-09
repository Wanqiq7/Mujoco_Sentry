#include "DmImu.hpp"

// Exercise both XRobot's default-constructor form and designated Param fields.
void InstantiateDmImu(LibXR::CAN& can) {
  DmImu default_imu(can);
  DmImu::Param param{.rotation = {1.0F, 0.0F, 0.0F, 0.0F},
                     .gyro_topic_name = "gyro",
                     .accl_topic_name = "accl",
                     .quaternion_topic_name = "quaternion",
                     .euler_topic_name = "euler",
                     .temperature_topic_name = "temperature",
                     .can_id = 0x70U,
                     .mst_id = 0x71U,
                     .poll_period_ms = 0U,
                     .online_timeout_ms = 100U,
                     .attitude_source = DmImu::AttitudeSource::QUATERNION};
  DmImu configured_imu(can, param);
  default_imu.OnMonitor();
  configured_imu.Update();
}
