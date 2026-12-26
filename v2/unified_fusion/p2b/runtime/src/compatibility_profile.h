#pragma once
#include "gnss_quality.h"
#include <stdexcept>
#include <string_view>

namespace unified_fusion {
// Explicit compatibility behavior, never inferred from dataset or cadence.
// Legacy transport is deliberately retained during the old-HF parity stage.
enum class FixEvidence { PrequalifiedFix, ValidStatusAndCovariance };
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
  throw std::invalid_argument("unsupported explicit unified compatibility profile/rate");
}
}
