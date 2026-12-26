#pragma once
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace unified_fusion {
// The old HF API is used for i2Nav parity first. New optional fields default
// to their historical disabled values; requesting an unsupported feature fails.
// This is an API capability boundary, not a second estimator or graph policy.
template<class T,class=void> struct HasGravityWalk : std::false_type {};
template<class T> struct HasGravityWalk<T,std::void_t<decltype(std::declval<T&>().gravityAlignedReferenceWalk)>>:std::true_type{};
template<class T,class=void> struct HasPhaseShift : std::false_type {};
template<class T> struct HasPhaseShift<T,std::void_t<decltype(std::declval<T&>().referenceAlignmentPhaseShiftS)>>:std::true_type{};
template<class T,class=void> struct HasForceKey : std::false_type {};
template<class T> struct HasForceKey<T,std::void_t<decltype(std::declval<T&>().forceReferenceKeyframe)>>:std::true_type{};

template<class T> void setReferenceOptions(T& obs,bool gravity,double phase,bool force){
  if constexpr(HasGravityWalk<T>::value) obs.gravityAlignedReferenceWalk=gravity;
  else if(gravity) throw std::runtime_error("HF API does not provide gravity-aligned walk");
  if constexpr(HasPhaseShift<T>::value) obs.referenceAlignmentPhaseShiftS=phase;
  else if(phase!=0.) throw std::runtime_error("HF API does not provide phase shift");
  if constexpr(HasForceKey<T>::value) obs.forceReferenceKeyframe=force;
  else if(force) throw std::runtime_error("HF API does not provide forced reference keyframe");
}
}
