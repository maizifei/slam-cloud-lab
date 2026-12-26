#pragma once
#include "gnss_quality.h"
#include <stdexcept>
#include <string_view>

namespace unified_fusion {
// Explicit compatibility behavior, never inferred from dataset or cadence.
// Legacy transport is deliberately retained during the old-HF parity stage.
enum class FixEvidence { PrequalifiedFix, ValidStatusAndCovariance, StandaloneCovariance };
enum class Transport { ReliableReceipt, LegacyBestEffort };
struct CompatibilityProfile {
  std::string_view name;
  double rate_hz, continuity_s, hold_outage_s, healthy_state_s, healthy_report_s;
  rtk_quality::Profile quality;
  double continuity_distance_m;
  FixEvidence evidence;
  Transport transport;
  std::string_view factor_label; // legacy diagnostic label, not algorithm selector
};
inline CompatibilityProfile select(std::string_view name, double rate) {
  using P=rtk_quality::Profile; using E=FixEvidence; using T=Transport;
  if(name=="native_10hz" && rate==10.)
    return {"native_10hz",10.,.25,.5,.1,.3,P::Native10Hz,2.,E::PrequalifiedFix,T::ReliableReceipt,"GNSS_fixed"};
  if(name=="msn_1hz_legacy" && rate==1.)
    return {"msn_1hz_legacy",1.,1.5,1.5,1.,1.2,P::Msn1HzLegacy,2.,E::PrequalifiedFix,T::ReliableReceipt,"GNSS_fixed"};
  if(name=="i2nav_1hz_legacy" && rate==1.)
    return {"i2nav_1hz_legacy",1.,1.6,.5,.1,.3,P::I2nav1HzLegacy,8.,E::ValidStatusAndCovariance,T::LegacyBestEffort,"OEM7_position"};
  if(name=="recorded_2hz" && rate==2.)
    return {"recorded_2hz",2.,.75,.75,.5,.7,P::Recorded2Hz,2.,E::PrequalifiedFix,T::ReliableReceipt,"GNSS_fixed"};
  if(name=="synthetic_5hz" && rate==5.)
    return {"synthetic_5hz",5.,.35,.5,.2,.4,P::Synthetic5Hz,2.,E::PrequalifiedFix,T::ReliableReceipt,"GNSS_fixed"};
  if(name=="standalone_1hz" && rate==1.)
    return {"standalone_1hz",1.,2.5,2.5,1.,1.2,P::Standalone1Hz,0.,E::StandaloneCovariance,T::ReliableReceipt,"GNSS_standalone"};
  throw std::invalid_argument("unsupported explicit unified compatibility profile/rate");
}
}
