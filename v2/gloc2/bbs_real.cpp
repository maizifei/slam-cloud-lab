#include <cpu_bbs3d/bbs3d.hpp>
#include <Eigen/Geometry>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <chrono>
#include <stdexcept>
#include <cmath>
static std::vector<Eigen::Vector3d> read(const char *p){
  std::ifstream f(p); if(!f)throw std::runtime_error(p);
  std::vector<Eigen::Vector3d> v;double x,y,z;while(f>>x>>y>>z)v.emplace_back(x,y,z);
  if(v.empty())throw std::runtime_error("empty points");
  return v;
}
int main(int argc,char **argv){
  if(argc!=3)return 2;
  auto m=read(argv[1]),q=read(argv[2]);auto t0=std::chrono::steady_clock::now();
  cpu::BBS3D s;s.set_tar_points(m,.5,5);s.set_trans_search_range(m);s.set_src_points(q);
  s.set_angular_search_range(Eigen::Vector3d(-M_PI/6,-M_PI/6,-M_PI),Eigen::Vector3d(M_PI/6,M_PI/6,M_PI));
  s.set_num_threads(2);s.set_score_threshold_percentage(.35);s.enable_timeout();s.set_timeout_duration_in_msec(20000);
  double index_sec=std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();
  s.localize();bool ok=s.has_localized();Eigen::Matrix4d T=Eigen::Matrix4d::Identity();if(ok)T=s.get_global_pose();ok=ok&&T.allFinite();
  std::cout<<std::boolalpha<<std::setprecision(12)<<"GLOC_JSON {\"localized\":"<<ok<<",\"timed_out\":"<<s.has_timed_out()<<",\"score\":"<<s.get_best_score_percentage()<<",\"search_ms\":"<<s.get_elapsed_time()<<",\"index_seconds\":"<<index_sec<<",\"pose\":[";
  for(int r=0;r<4;r++)for(int c=0;c<4;c++){if(r||c)std::cout<<",";std::cout<<(ok?T(r,c):0.);}
  std::cout<<"]}"<<std::endl;
}
