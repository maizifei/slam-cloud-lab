// Retain original P09B geometry, clipping, pose conventions and unit test.
#define main c1_fixture_main
#include "../map/map_match_c1.cpp"
#undef main
#include "kernels.hpp"
#include <pcl/search/kdtree.h>
#include <sys/resource.h>
#include <ctime>
#include <sstream>
#include <Eigen/Cholesky>
using KD=pcl::KdTreeFLANN<pcl::PointXYZ>;
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point a) {
  return std::chrono::duration<double,std::milli>(Clock::now()-a).count();
}
double cpu_ms(){
  timespec t;
  clock_gettime(CLOCK_PROCESS_CPUTIME_ID,&t);
  return 1000.*t.tv_sec+t.tv_nsec/1.e6;
}
XYZ xyz(const Cloud& c) {
  XYZ v;v.reserve(c.size());
  for(const auto& p:c)v.emplace_back(p.x,p.y,p.z);
  return v;
}
struct Plane {
  XYZ points,normals;
  Plane(const Cloud& c,KD& kd):points(xyz(c)) {
    std::vector<int> ind(12);std::vector<float> d(12);
    for(const auto& p:c) {
      require(kd.nearestKSearch(p,12,ind,d)==12,"target normals");
      Eigen::Vector3d mid=Eigen::Vector3d::Zero();
      for(int j:ind)mid+=points[j];
      mid/=12.;
      Eigen::Matrix3d cov=Eigen::Matrix3d::Zero();
      for(int j:ind){Eigen::Vector3d z=points[j]-mid;cov.noalias()+=z*z.transpose();}
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
      require(es.info()==Eigen::Success,"target normal eigensolve");
      normals.push_back(es.eigenvectors().col(0));
    }
  }
  Match fit(const XYZ& src,KD& kd,T x,bool robust) const {
    std::vector<int> idx(1);std::vector<float> dist(1);
    for(int it=1;it<=35;++it) {
      Mat6 H=Mat6::Identity()*1e-7;
      Eigen::Matrix<double,6,1> b=Eigen::Matrix<double,6,1>::Zero();
      int count=0;
      for(auto& p:src) {
        Eigen::Vector3d rp=x.linear()*p,z=rp+x.translation();
        if(kd.nearestKSearch(pcl::PointXYZ(z[0],z[1],z[2]),1,idx,dist)!=1 || dist[0]>1.f)continue;
        auto& n=normals[idx[0]];
        double e=n.dot(z-points[idx[0]]);
        double w=robust && std::abs(e)>.1?.1/std::abs(e):1.;
        Eigen::Matrix<double,6,1> J;J<<n,rp.cross(n);
        H.noalias()+=w*J*J.transpose();b.noalias()-=w*J*e;++count;
      }
      if(count<50)return {x,false,it};
      Eigen::Matrix<double,6,1> step=H.ldlt().solve(b);
      if(!step.allFinite())return {x,false,it};
      x.translation()+=step.head<3>();
      double a=step.tail<3>().norm();
      if(a>1e-14)x.linear()=Eigen::AngleAxisd(a,step.tail<3>()/a).toRotationMatrix()*x.linear();
      if(a<.0002 && step.head<3>().norm()<.001)return {x,true,it};
    }
    return {x,false,35};
  }
};
int main(int argc,char**argv){
 try{
  if(argc==2 && std::string(argv[1])=="--self-test")return c1_fixture_main(argc,argv);
  require(argc==3||(argc==4&&std::string(argv[3])=="--leaf10"),"usage: match K1|K2|K3|K4|K5P|K5V map.pcd [--leaf10] < requests");
  const float leaf=argc==4?.1f:.2f;
  std::string mode(argv[1]);
  auto start=Clock::now();
  auto target=load(argv[2],leaf);
  KD kd;kd.setInputCloud(target);
  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree;
  std::unique_ptr<Plane> plane;
  std::unique_ptr<Kernel> alg,coarse;
  const bool cascade=mode=="K5P"||mode=="K5V";
  if(cascade)coarse=ndt_backend(xyz(*target));
  if(mode=="K0"){tree.reset(new pcl::search::KdTree<pcl::PointXYZ>);tree->setInputCloud(target);}
  else if(mode=="K1"||mode=="K1plain"||mode=="K5P")plane=std::make_unique<Plane>(*target,kd);
  else if(mode=="K2"||mode=="K3"||mode=="K5V")alg=small_backend(xyz(*target),mode!="K2");
  else if(mode=="K4")alg=ndt_backend(xyz(*target));
  else throw std::invalid_argument(mode);
  double setup_ms=elapsed(start);
  std::cout<<"case_id,ns,points,converged,it,finite,overlap,rmse_m,shift_m,angle_deg,planes,ratio,basic,accepted,read_voxel_ms,fit_ms,gate_ms,wall_ms,cpu_ms,x,y,z,qx,qy,qz,qw,coarse_attempt,coarse_ok,coarse_it,coarse_ms,coarse_shift_m,coarse_angle_deg,fine_attempt\n"<<std::setprecision(17);
  long long ns;std::string id,path;
  int rows=0;
  double x,y,z,qx,qy,qz,qw;
  while(std::cin>>id>>ns>>path>>x>>y>>z>>qx>>qy>>qz>>qw) {
    T seed=pose(x,y,z,qx,qy,qz,qw);
    auto t0=Clock::now();double c0=cpu_ms();
    auto src=load(path,leaf);
    auto t1=Clock::now();
    Match m{seed,false,-1};
    int coarse_attempt=0,coarse_ok=0,coarse_it=-1,fine_attempt=0;
    double coarse_ms=0,coarse_shift=0,coarse_angle=0;
    if(cascade){
      coarse_attempt=1;
      auto cstart=Clock::now();
      Match c=coarse->solve(xyz(*src),seed);
      coarse_ms=elapsed(cstart);coarse_it=c.iterations;
      bool cvalid=c.X.matrix().allFinite() && std::abs(c.X.linear().determinant()-1)<.01 &&
        (c.X.linear().transpose()*c.X.linear()-Eigen::Matrix3d::Identity()).norm()<.01;
      if(cvalid){
        coarse_shift=(c.X.translation()-seed.translation()).norm();
        coarse_angle=Eigen::AngleAxisd(seed.linear().transpose()*c.X.linear()).angle()*180./M_PI;
      }
      if(cvalid && c.converged){
        coarse_ok=1;fine_attempt=1;
        if(plane)m=plane->fit(xyz(*src),kd,c.X,true);
        else m=alg->solve(xyz(*src),c.X);
      }
    }else if(tree){
      pcl::IterativeClosestPoint<pcl::PointXYZ,pcl::PointXYZ> icp;
      icp.setInputSource(src);icp.setInputTarget(target);icp.setSearchMethodTarget(tree,true);
      icp.setMaxCorrespondenceDistance(1.0);icp.setMaximumIterations(35);
      icp.setTransformationEpsilon(1e-7);icp.setEuclideanFitnessEpsilon(1e-5);
      Cloud aligned;icp.align(aligned,seed.matrix().cast<float>());
      m.X.matrix()=icp.getFinalTransformation().cast<double>();m.converged=icp.hasConverged();
    }else if(plane)m=plane->fit(xyz(*src),kd,seed,mode=="K1");
    else m=alg->solve(xyz(*src),seed);
    auto t2=Clock::now();
    bool valid=m.X.matrix().allFinite() && std::abs(m.X.linear().determinant()-1)<.01 &&
         (m.X.linear().transpose()*m.X.linear()-Eigen::Matrix3d::Identity()).norm()<.01;
    if(!valid)m.X=seed;
    Eigen::Quaterniond q(m.X.linear());q.normalize();m.X.linear()=q.toRotationMatrix();
    double shift=(m.X.translation()-seed.translation()).norm();
    double angle=Eigen::AngleAxisd(seed.linear().transpose()*m.X.linear()).angle()*180./M_PI;
    Cloud moved;pcl::transformPointCloud(*src,moved,m.X.matrix().cast<float>());
    std::vector<int> idx(1);std::vector<float> dist(1);size_t n=0;double ss=0.;
    for(auto& p:moved)if(kd.nearestKSearch(p,1,idx,dist)==1 && dist[0]<=.25f){n++;ss+=dist[0];}
    double overlap=double(n)/src->size(),rmse=n?std::sqrt(ss/n):-1.;
    auto g=geometry(moved,*target,kd,m.X);
    bool basic=valid&&m.converged&&overlap>=.45&&rmse>=0&&rmse<=.30&&shift<=2.&&angle<=15.;
    bool accepted=basic&&geometry_ok(g);
    double gate=elapsed(t2),wall=elapsed(t0),cpu=cpu_ms()-c0;
    auto ms=[](auto dt){return std::chrono::duration<double,std::milli>(dt).count();};
    std::cout<<id<<","<<ns<<","<<src->size()<<","<<m.converged<<","<<m.iterations<<","<<valid<<","<<overlap<<","<<rmse<<","<<shift<<","<<angle<<","<<g.planes<<","<<g.ratio<<","<<basic<<","<<accepted<<","<<ms(t1-t0)<<","<<ms(t2-t1)<<","<<gate<<","<<wall<<","<<cpu;
    for(int i=0;i<3;i++)std::cout<<","<<m.X.translation()[i];
    std::cout<<","<<q.x()<<","<<q.y()<<","<<q.z()<<","<<q.w()<<","<<coarse_attempt<<","<<coarse_ok<<","<<coarse_it<<","<<coarse_ms<<","<<coarse_shift<<","<<coarse_angle<<","<<fine_attempt<<"\n";
    ++rows;
  }
  require(std::cin.eof()&&rows>0,"bad input");
  rusage u{};getrusage(RUSAGE_SELF,&u);
  std::cerr<<"RECEIPT "<<mode<<" "<<rows<<" "<<target->size()<<" "<<setup_ms<<" "<<u.ru_maxrss<<"\n";
  return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}
}
