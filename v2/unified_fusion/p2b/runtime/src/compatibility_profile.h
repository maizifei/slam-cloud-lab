#pragma once
#include "gnss_quality.h"
#include <stdexcept>
#include <string_view>

namespace unified_fusion {
// Behavior profiles, NOT dataset-specific implementation branches.
// Explicitly declared at admission; no measured-cadence inference or fallback.
struct CompatibilityProfile {
  std::string_view name;
  double rate_hz, continuity_s, hold_outage_s, healthy_state_s, healthy_report_s;
  rtk_quality::Profile quality;
};
inline CompatibilityProfile select(std::string_view name, double rate) {
  using P=rtk_quality::Profile;
  if(name=="native_10hz" && rate==10.)
    return {"native_10hz",10.,.25,.5,.1,.3,P::Native10Hz};
  if(name=="msn_1hz_legacy" && rate==1.)
    return {"msn_1hz_legacy",1.,1.5,1.5,1.,1.2,P::Msn1HzLegacy};
  throw std::invalid_argument("unsupported explicit unified compatibility profile/rate");
}
}
