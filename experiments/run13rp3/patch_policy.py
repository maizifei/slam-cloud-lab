#!/usr/bin/env python3
"""One opt-in change: reuse the existing soft-recovery robust scale floor
for admitted recovered/ramp observations. Does not alter admission or Hold."""
from pathlib import Path
def change(p,a,b):
    p=Path(p);s=p.read_text()
    assert s.count(a)==1,(p,a)
    p.write_text(s.replace(a,b))
base=Path('adapter/rtk_hf_adapter/src')
change(base/'gnss_quality.h','struct Gate {','''// Preserve the legacy scale for all modes unless explicitly enabled.
// At a recovery transition, high prediction covariance can make a metre-scale
// residual pass NIS despite small measurement noise. Reuse the existing
// soft-recovery residual floor so the initial measurement is not overconfident.
inline V3 recoverySigma(const V3& raw,const Decision& d,double residual,bool extend){
  if(!d.accept)return raw;
  V3 sigma=raw*d.scale;
  const std::string_view reason(d.reason);
  if(reason=="soft_recovery" || (extend && (reason=="recovered" || reason=="ramp")))
    sigma=sigma.cwiseMax(V3::Constant(residual/3.));
  return sigma;
}
struct Gate {''')
change(base/'gnss_quality.h','#include <limits>','#include <limits>\n#include <string_view>')
change(base/'gnss_quality.h','  const M3 S=.1*M3::Identity();','''  const M3 S=.1*M3::Identity();
  const V3 raw(.03,.03,.06);
  Decision w; w.accept=true; w.scale=3.; w.reason="recovered";
  if((recoverySigma(raw,w,1.5,false)-3.*raw).norm()>1e-12)return false;
  if((recoverySigma(raw,w,1.5,true)-V3::Constant(.5)).norm()>1e-12)return false;
  w.reason="ramp";w.scale=2.;
  if((recoverySigma(raw,w,1.5,true)-V3::Constant(.5)).norm()>1e-12)return false;
  if((recoverySigma(raw,w,.03,true)-2.*raw).norm()>1e-12)return false;
  w.reason="innovation_pass";w.scale=1.;
  if((recoverySigma(raw,w,1.5,true)-raw).norm()>1e-12)return false;
  w.reason="soft_recovery";w.scale=3.;
  if((recoverySigma(raw,w,1.5,false)-recoverySigma(raw,w,1.5,true)).norm()>1e-12)return false;
  w.accept=false;
  if((recoverySigma(raw,w,1.5,true)-raw).norm()>1e-12)return false;''')
change(base/'estimator.cpp','    const auto hold_clock_mode=declare_parameter','''    recovery_residual_floor_=declare_parameter("adapter.recovery_residual_floor",false);
    if(recovery_residual_floor_ && quality_.mode!=rtk_quality::Mode::Recovery)
      throw std::runtime_error("recovery residual floor requires recovery quality mode");
    const auto hold_clock_mode=declare_parameter''')
change(base/'estimator.cpp','''        if(q.accept){
          sigma*=q.scale;
          if(std::string(q.reason)=="soft_recovery") sigma=sigma.cwiseMax(V3::Constant((z-w).norm()/3.));
        }''','''        sigma=rtk_quality::recoverySigma(sigma,q,(z-w).norm(),recovery_residual_floor_);''')
change(base/'estimator.cpp','  rtk_quality::Gate quality_;','  rtk_quality::Gate quality_;\n  bool recovery_residual_floor_=false;')
# Existing render overlay has already added E2C; these two have exactly C01 parameters.
change('scripts/render_params.py',"elif variant=='rigid_walk':",'''elif variant in ('rp3_control','rp3_floor'):
    walk=[.005,.005,.001,.03,.03,.05]
    params['adapter']['walk']=walk
    params['adapter']['post_lock_walk']=list(walk)
    params['adapter']['alignment_policy']='hold'
    params['adapter']['gnss_quality_mode']='recovery'
    params['adapter']['hold_clock_mode']='raw_entry_trusted_exit'
    params['adapter']['c1_diagnostics']=True
    params['adapter']['factor_delay_s']=.080
    params['adapter']['recovery_residual_floor']=variant=='rp3_floor'
    params.setdefault('sensor_params',{})['createStateEveryNthImuMeasurement']=4
elif variant=='rigid_walk':''')
