#include <cpu_bbs3d/bbs3d.hpp>
#include <Eigen/Geometry>
#include <random>
#include <cmath>
#include <iostream>
#include <iomanip>
int main(){
  std::mt19937 gen(42);std::uniform_real_distribution<double> u(-1,1);
  std::vector<Eigen::Vector3d> q,m;
  Eigen::Matrix3d R=Eigen::AngleAxisd(M_PI/3,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Eigen::Vector3d t(2.,-1.,0.5);
  for(int i=0;i<480;i++){Eigen::Vector3d v(4*u(gen),2.5*u(gen),1.4*u(gen));q.push_back(v);m.push_back(R*v+t);}
  for(int i=0;i<100;i++)m.emplace_back(7+u(gen),5+u(gen),u(gen));
  cpu::BBS3D solver;
  solver.set_tar_points(m,0.25,3);
  solver.set_trans_search_range(m);
  solver.set_src_points(q);
  solver.set_angular_search_range(Eigen::Vector3d(0,0,-M_PI),Eigen::Vector3d(0,0,M_PI));
  solver.set_num_threads(2);solver.set_score_threshold_percentage(0.35);
  solver.enable_timeout();solver.set_timeout_duration_in_msec(12000);
  solver.localize();
  auto T=solver.get_global_pose();
  bool ok=solver.has_localized() && T.allFinite();
  double te=ok?(T.block<3,1>(0,3)-t).norm():-1;
  double re=ok?std::acos(std::clamp(( (R.transpose()*T.block<3,3>(0,0)).trace()-1)/2.,-1.,1.))*180/M_PI:-1;
  std::cout<<std::boolalpha<<std::setprecision(12)<<"GLOC_JSON {\"localized\":"<<ok<<",\"timed_out\":"<<solver.has_timed_out()<<",\"score\":"<<solver.get_best_score_percentage()<<",\"elapsed_native\":"<<solver.get_elapsed_time()<<",\"translation_error_m\":"<<te<<",\"rotation_error_deg\":"<<re<<",\"pose\":[";
  for(int r=0;r<4;r++)for(int c=0;c<4;c++){if(r||c)std::cout<<",";std::cout<<(ok?T(r,c):0.);}
  std::cout<<"],\"synthetic_gate\":"<<(ok&&te<0.75&&re<12)<<"}"<<std::endl;
  return ok&&te<0.75&&re<12?0:2;
}
