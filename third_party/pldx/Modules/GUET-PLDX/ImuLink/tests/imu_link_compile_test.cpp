#include "ImuLink.hpp"
[[maybe_unused]] void InstantiateImuLink(LibXR::CAN& can) {
  ImuLink link(can);
  link.OnMonitor();
}
