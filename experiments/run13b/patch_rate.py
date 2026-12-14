"""Opt-in dataset-rate adapter; default 10 Hz behavior remains identical."""
from pathlib import Path
def edit(p,repls):
    p=Path(p);s=p.read_text()
    for a,b in repls:
        if s.count(a)!=1:raise ValueError(f"{p}: expected exactly one {a!r}, got {s.count(a)}")
        s=s.replace(a,b)
    p.write_text(s)
base=Path('adapter/rtk_hf_adapter/src')
edit(base/'hold_clock.h',[('Mode mode=Mode::Legacy;','Mode mode=Mode::Legacy;\n  double outage_s=.5;'),('t-last>.5','t-last>outage_s'),('  return true;\n}\n}', '''  Clock slow; slow.outage_s=1.5; slow.configure("legacy",{});
  if(slow.outage(10.,9.,9.) || !slow.outage(10.6,9.,9.)) return false;
  return true;
}
}''')])
edit(base/'gnss_quality.h',[('  double last=-1.', '  double max_gap=.5, max_step=.25, recovery_window=.9; int recovery_samples=10;\n  double last=-1.'),('if(gap>.5)','if(gap>max_gap)'),('step>.25','step>max_step'),('if(n<10 || t-first<.9-1e-6)','if(n<recovery_samples || t-first<recovery_window-1e-6)'),('  // Left tangent covariance consistency','''  Gate slow;slow.mode=Mode::Recovery;slow.max_gap=1.5;slow.max_step=1.5;slow.recovery_samples=3;slow.recovery_window=2.;
  slow.seed(0,V3::Zero(),V3::Zero());
  if(!slow.evaluate(1,V3::Zero(),V3::Zero(),V3::Zero(),S).accept) return false;
  if(slow.evaluate(5,V3::Zero(),V3::Zero(),V3::Zero(),S).accept) return false;
  if(slow.evaluate(6,V3::Zero(),V3::Zero(),V3::Zero(),S).accept) return false;
  if(!slow.evaluate(7,V3::Zero(),V3::Zero(),V3::Zero(),S).accept) return false;
  // Left tangent covariance consistency''')])
edit(base/'estimator.cpp',[('    recovery_=declare_parameter("adapter.recovery",3);','''    recovery_=declare_parameter("adapter.recovery",3);
    gnss_rate_=declare_parameter("adapter.gnss_rate_hz",10.0);
    if(gnss_rate_!=10.0 && gnss_rate_!=1.0) throw std::runtime_error("unsupported audited GNSS rate");
    if(gnss_rate_==1.0){
      gnss_continuity_s_=1.5;hold_clock_.outage_s=1.5;
      quality_.max_gap=1.5;quality_.max_step=1.5;quality_.recovery_samples=3;quality_.recovery_window=2.0;
    }'''),('ts-last_fix_<=.25','ts-last_fix_<=gnss_continuity_s_'),('t<=last_reliable_fix_+0.1 && report_t-last_reliable_fix_<=0.3','t<=last_reliable_fix_+1./gnss_rate_ && report_t-last_reliable_fix_<=1./gnss_rate_+.2'),('obs("GNSS_fixed",10,','obs("GNSS_fixed",static_cast<int>(gnss_rate_),'),('  double last_opt_=-1.','  double gnss_rate_=10.,gnss_continuity_s_=.25;\n  double last_opt_=-1.')])
# The healthy-epoch timing keeps the original exact 0.1/0.3 constants at 10 Hz.
p=base/'estimator.cpp';s=p.read_text().replace('t<=last_reliable_fix_+1./gnss_rate_ && report_t-last_reliable_fix_<=1./gnss_rate_+.2','t<=last_reliable_fix_+(gnss_rate_==10.0?0.1:1.0) && report_t-last_reliable_fix_<=(gnss_rate_==10.0?0.3:1.2)');p.write_text(s)
# Render dataset rate only when explicitly specified.
edit('scripts/render_params.py',[('variant=sys.argv[4]', '''if 'rate_hz' in g and g['rate_hz']!=10.0:
    params['adapter']['gnss_rate_hz']=float(g['rate_hz'])
variant=sys.argv[4]''')])
