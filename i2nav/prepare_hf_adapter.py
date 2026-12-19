#!/usr/bin/env python3
"""Generate isolated i2Nav 1 Hz adapter overlay from existing RTK-SLAM source."""
import pathlib,shutil,sys
src=pathlib.Path('adapter/rtk_hf_adapter')
dst=pathlib.Path('i2nav_hf_overlay/src/rtk_hf_adapter')
shutil.copytree(src,dst,dirs_exist_ok=True)
p=dst/'src/estimator.cpp'
s=p.read_text()
def replace(a,b):
    global s
    assert s.count(a)==1,(a,s.count(a))
    s=s.replace(a,b)
replace('gnss_sub_=create_subscription<Fix>("/rtk/fixed",','gnss_sub_=create_subscription<Fix>("/rtk/fixed",')  # retain ROS remap point
replace('if(!std::isfinite(m->latitude)||!std::isfinite(m->longitude)||!std::isfinite(m->altitude))return;',
'''++gnss_seen_;
      if(m->status.status<0 || !std::isfinite(m->latitude)||!std::isfinite(m->longitude)||!std::isfinite(m->altitude)
          ||std::abs(m->latitude)>90 ||std::abs(m->longitude)>180){
        ++gnss_rejected_; return;
      }
      Eigen::Matrix3d C;
      for(int i=0;i<3;i++)for(int j=0;j<3;j++)C(i,j)=m->position_covariance[3*i+j];
      if(m->position_covariance_type==Fix::COVARIANCE_TYPE_UNKNOWN || !C.allFinite()){
        ++gnss_rejected_; return;
      }
      C=(.5*(C+C.transpose())).eval();
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(C);
      if(eig.info()!=Eigen::Success || eig.eigenvalues().minCoeff()<=0.
          || C(0,0)>25. || C(1,1)>25. || C(2,2)>100.){
        ++gnss_rejected_; return;
      }''')
replace('bool continuous=ts-last_fix_<=.25 && (enu-last_enu_).norm()<2.;','bool continuous=ts-last_fix_<=1.6 && (enu-last_enu_).norm()<8.;')
replace('if(consecutive_<recovery_)return;', 'if(consecutive_<recovery_){++gnss_waiting_;return;} ++gnss_admitted_;')
replace('V3 w=P*antenna_;','V3 w=P*antenna_; ++gnss_matched_;')
replace('UnaryMeasurementXDAbsolute<V3,3> obs("GNSS_fixed",10,',
        'UnaryMeasurementXDAbsolute<V3,3> obs("OEM7_position",1,')
replace('size_t lio_count_=0,lio_submitted_=0,gnss_submitted_=0,global_count_=0;',
        'size_t lio_count_=0,lio_submitted_=0,gnss_submitted_=0,global_count_=0;\n  size_t gnss_seen_=0,gnss_rejected_=0,gnss_waiting_=0,gnss_admitted_=0,gnss_matched_=0;')
replace('<<(locked_?"true":"false")<<"}\\n";','''<<(locked_?"true":"false")<<",\\"gnss_seen\\":"<<gnss_seen_<<",\\"gnss_rejected\\":"<<gnss_rejected_<<",\\"gnss_waiting\\":"<<gnss_waiting_<<",\\"gnss_admitted\\":"<<gnss_admitted_<<",\\"gnss_matched\\":"<<gnss_matched_<<"}\\n";''')
p.write_text(s)
print("Generated isolated 1 Hz OEM7 adapter:",p)
