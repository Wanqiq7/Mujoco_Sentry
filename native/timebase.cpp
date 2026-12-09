#include "timebase.hpp"

#include "linux_timebase.hpp"
#include "runtime.hpp"
namespace LibXR {
LinuxTimebase::LinuxTimebase() {
  ConfigureWrapRange(UINT64_MAX, UINT32_MAX);
  SetReady();
}
MicrosecondTimestamp Timebase::GetMicroseconds() {
  auto* runtime = sentry::Runtime::active();
  return MicrosecondTimestamp(runtime ? runtime->now() : 1000);
}
MillisecondTimestamp Timebase::GetMilliseconds() {
  return MillisecondTimestamp(static_cast<uint32_t>(uint64_t(GetMicroseconds()) / 1000));
}
}  // namespace LibXR
