#!/usr/bin/env python3
"""Generate isolated 1 Hz quality-screening ablations. Never change RTK-SLAM source."""
import pathlib,runpy
runpy.run_path('i2nav/prepare_hf_adapter.py',run_name='__main__')
root=pathlib.Path('i2nav_hf_overlay/src/rtk_hf_adapter/src')
def edit(p,a,b):
    s=p.read_text()
    assert s.count(a)==1,(p,a,s.count(a))
    p.write_text(s.replace(a,b))
p=root/'estimator.cpp'
edit(p,'    const auto quality_mode=declare_parameter("adapter.gnss_quality_mode",std::string("off"));',
'''    strict_cov_=declare_parameter("adapter.i2nav_strict_cov",false);
    quality_.nominal_period=1.0;
    const auto quality_mode=declare_parameter("adapter.gnss_quality_mode",std::string("off"));''')
edit(p,'      double ts=stamp(m->header.stamp);if(ts<=last_fix_)return;',
'''      if(locked_ && strict_cov_ && (C(0,0)>.25 || C(1,1)>.25 || C(2,2)>1.)){
        ++gnss_rejected_;++strict_rejected_;return;
      }
      double ts=stamp(m->header.stamp);if(ts<=last_fix_)return;''')
edit(p,'  size_t gnss_seen_=0,gnss_rejected_=0,gnss_waiting_=0,gnss_admitted_=0,gnss_matched_=0;',
'''  bool strict_cov_=false;
  size_t strict_rejected_=0;
  size_t gnss_seen_=0,gnss_rejected_=0,gnss_waiting_=0,gnss_admitted_=0,gnss_matched_=0;''')
edit(p,'<<gnss_matched_<<"}\\n";','<<gnss_matched_<<",\\"strict_rejected\\":"<<strict_rejected_<<"}\\n";')
p=root/'gnss_quality.h'
edit(p,'  Mode mode=Mode::Off;','  Mode mode=Mode::Off;\n  double nominal_period=.1; // unchanged default for existing 10 Hz tests')
edit(p,'    if(gap>.5)trusted=false;','''    const bool one_hz=nominal_period>.5;
    const double gap_limit=one_hz?1.6:.5;
    const double step_limit=one_hz?1.6:.25;
    const double relative_limit=one_hz?.75:.30;
    const double ramp_s=one_hz?5.:2.;
    if(gap>gap_limit)trusted=false;''')
edit(p,'step>.25 || step<=0. || d.relative_error>.30','step>step_limit || step<=0. || d.relative_error>relative_limit')
edit(p,'trusted&&normal&&d.relative_error<=.30','trusted&&normal&&d.relative_error<=relative_limit')
edit(p,'t-ramp_start<2.){d.scale=1.+2.*(1.-(t-ramp_start)/2.);','t-ramp_start<ramp_s){d.scale=1.+2.*(1.-(t-ramp_start)/ramp_s);')
edit(p,'    if(n<10 || t-first<.9-1e-6)', '    if(n<(one_hz?5:10) || t-first<(one_hz?3.9:.9-1e-6))')
edit(p,'  return true;\n}\n}', '''  // Synthetic one-Hz recovery: globally displaced observations must not
  // move the trusted bridge; five coherent good fixes permit recovery.
  Gate one;one.mode=Mode::Recovery;one.nominal_period=1.;one.seed(0,V3::Zero(),V3::Zero());
  for(int i=0;i<8;++i) if(one.evaluate(10+i,V3(15,0,0),V3(6,0,0),V3(6,0,0),S).accept)return false;
  for(int i=0;i<5;++i)d=one.evaluate(20+i,V3(6,0,0),V3(6,0,0),V3(6,0,0),S);
  if(!d.accept||!one.trusted)return false;
  return true;
}
}''')
print('Generated strict covariance / innovation / 1 Hz recovery policy overlay')
