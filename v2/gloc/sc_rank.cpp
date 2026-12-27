#include "Scancontext.h"
#include <fstream>
#include <tuple>
#include <iomanip>
Eigen::MatrixXd desc(SCManager& s,const char* path){
  std::ifstream f(path);if(!f)throw std::runtime_error(path);
  pcl::PointCloud<SCPointType> p;SCPointType v;
  while(f>>v.x>>v.y>>v.z){v.intensity=0;p.push_back(v);}
  if(p.empty())throw std::runtime_error("empty point cloud");
  return s.makeScancontext(p);
}
int main(int argc,char**argv){
  if(argc<3)return 2;SCManager s;auto q=desc(s,argv[1]);
  std::vector<std::tuple<double,int,int>> ranks;
  for(int i=2;i<argc;i++){auto d=desc(s,argv[i]);auto [score,shift]=s.distanceBtnScanContext(q,d);if(std::isfinite(score))ranks.emplace_back(score,i-2,shift);}
  std::sort(ranks.begin(),ranks.end());
  for(auto [score,i,shift]:ranks)std::cout<<"GLOC_RANK "<<i<<" "<<std::setprecision(12)<<score<<" "<<shift<<"\n";
  return ranks.empty()?2:0;
}
