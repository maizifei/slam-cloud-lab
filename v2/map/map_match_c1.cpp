// A2-B2-C1 experimental reliability gate. Derived from the frozen B2-B matcher; local LIO is immutable.
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>
#include <Eigen/Eigenvalues>
#include <deque>
#include <array>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/transforms.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <pcl/common/point_tests.h>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
using Cloud=pcl::PointCloud<pcl::PointXYZ>;
using T=Eigen::Isometry3d;
void require(bool ok,const char* s){if(!ok)throw std::runtime_error(s);}
T pose(double x,double y,double z,double qx,double qy,double qz,double qw){
  Eigen::Quaterniond q(qw,qx,qy,qz);require(std::isfinite(q.norm())&&std::abs(q.norm()-1)<.002,"invalid quaternion");
  T p=T::Identity();p.linear()=q.normalized().toRotationMatrix();p.translation()<<x,y,z;require(p.matrix().allFinite(),"invalid pose");return p;
}
Cloud::Ptr load(const std::string& p,float leaf){
  Cloud::Ptr raw(new Cloud),out(new Cloud);require(pcl::io::loadPCDFile(p,*raw)==0,"PCD unreadable");
  raw->is_dense=false;std::vector<int> idx;pcl::removeNaNFromPointCloud(*raw,*raw,idx);
  pcl::VoxelGrid<pcl::PointXYZ> v;v.setInputCloud(raw);v.setLeafSize(leaf,leaf,leaf);v.filter(*out);require(out->size()>=50,"too few cloud points");return out;
}
// Preserve the gravity-aligned LIO roll and pitch, replacing only its yaw
// with the map prior. Equivalent to prior_rotation * Rz(-local_yaw) * R_O_I.
T gravity_seed(const T& seed,const T& local){
  const double yaw=std::atan2(local.linear()(1,0),local.linear()(0,0));
  T a=seed;
  a.linear()=seed.linear()*Eigen::AngleAxisd(-yaw,Eigen::Vector3d::UnitZ()).toRotationMatrix()*local.linear();
  return a;
}
using Mat6=Eigen::Matrix<double,6,6>;
struct Geometry {int planes=0; double ratio=0; std::array<double,6> spectrum{};};
Geometry geometry(const Cloud& aligned,const Cloud& target,pcl::KdTreeFLANN<pcl::PointXYZ>& kd,const T& result){
  Mat6 H=Mat6::Zero();Geometry g;
  std::vector<int> idx(8);std::vector<float> d(8);
  for(const auto& p:aligned){
    if(!pcl::isFinite(p)||kd.nearestKSearch(p,8,idx,d)!=8||d[0]>.25f||d[7]>.64f)continue;
    Eigen::Vector3d mean=Eigen::Vector3d::Zero();
    for(int j:idx){const auto& v=target[j];mean+=Eigen::Vector3d(v.x,v.y,v.z);}mean/=8.;
    Eigen::Matrix3d C=Eigen::Matrix3d::Zero();
    for(int j:idx){const auto& v=target[j];Eigen::Vector3d q=Eigen::Vector3d(v.x,v.y,v.z)-mean;C+=q*q.transpose();}
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(C);
    if(es.info()!=Eigen::Success||es.eigenvalues().sum()<=0||es.eigenvalues()[0]/es.eigenvalues().sum()>.08||es.eigenvalues()[1]<.002)continue;
    Eigen::Vector3d n=es.eigenvectors().col(0),q=Eigen::Vector3d(p.x,p.y,p.z)-result.translation();
    Eigen::Matrix<double,6,1> J;J.head<3>()=n;J.tail<3>()=q.cross(n)/10.;
    H+=J*J.transpose();++g.planes;
  }
  if(g.planes){Eigen::SelfAdjointEigenSolver<Mat6> es(H/g.planes);
    if(es.info()==Eigen::Success&&es.eigenvalues()[5]>0){
      for(int i=0;i<6;++i)g.spectrum[i]=std::max(0.,es.eigenvalues()[i]);
      g.ratio=g.spectrum[0]/g.spectrum[5];
    }}
  return g;
}
bool geometry_ok(const Geometry& g){return g.planes>=100&&g.ratio>=.001;}
Cloud::Ptr voxel(const Cloud::Ptr& raw){Cloud::Ptr out(new Cloud);pcl::VoxelGrid<pcl::PointXYZ> v;v.setInputCloud(raw);v.setLeafSize(.20f,.20f,.20f);v.filter(*out);return out;}
int main(int argc,char**argv){
 try{
  if(argc==2&&std::string(argv[1])=="--self-test"){
    T a=T::Identity(),b=T::Identity();a.translation()<<1,2,3;
    b.linear()=(Eigen::AngleAxisd(.3,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(-.33,Eigen::Vector3d::UnitY())).toRotationMatrix();
    T g=gravity_seed(a,b);require((g.linear()-Eigen::AngleAxisd(-.33,Eigen::Vector3d::UnitY()).toRotationMatrix()).norm()<1e-12,"gravity seed fixture");
    require((g.translation()-a.translation()).norm()<1e-12,"translation fixture");
    Cloud::Ptr plane(new Cloud);
    for(int x=-6;x<=6;++x)for(int y=-6;y<=6;++y){pcl::PointXYZ p;p.x=x*.2f;p.y=y*.2f;p.z=0;plane->push_back(p);}
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;tree.setInputCloud(plane);
    Geometry h=geometry(*plane,*plane,tree,T::Identity());
    require(h.planes>=100&&h.ratio<1e-8&&!geometry_ok(h),"single plane degeneracy fixture");
    Geometry count;count.planes=99;count.ratio=.1;require(!geometry_ok(count),"sparse geometry gate");
    count.planes=100;count.ratio=.001;require(geometry_ok(count),"inclusive geometry gate");
    std::cout<<"gravity seed and planar degeneracy PASS\n";return 0;
  }
  require(argc==6,"usage: matcher map packet-dir seed arm output");
  auto target=load(argv[1],.20f);pcl::KdTreeFLANN<pcl::PointXYZ> kd;kd.setInputCloud(target);
  std::ifstream packets(std::string(argv[2])+"/packets.txt"),seed(argv[3]);std::ofstream out(argv[5]);require(packets&&seed&&out,"input/output missing");
  double x,y,z,rx,ry,rz;require(bool(seed>>x>>y>>z>>rx>>ry>>rz),"seed");
  constexpr double d=3.14159265358979323846/180.;T initial=T::Identity();
  initial.linear()=(Eigen::AngleAxisd(rz*d,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(ry*d,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(rx*d,Eigen::Vector3d::UnitX())).toRotationMatrix();initial.translation()<<x,y,z;
  std::string name;int64_t ns;double qx,qy,qz,qw;T M_O=T::Identity();unsigned i=0;int64_t last=0;std::string arm=argv[4];require(arm=="gravity","C1 only supports same single-scan gravity arm");
  const bool accum=arm!="gravity",coarse=arm=="ndt"||arm=="ndt_drop";
  std::deque<std::pair<T,Cloud::Ptr>> past;
  pcl::NormalDistributionsTransform<pcl::PointXYZ,pcl::PointXYZ> ndt;
  if(coarse){ndt.setResolution(1.0);ndt.setMaximumIterations(25);ndt.setTransformationEpsilon(1e-4);ndt.setInputTarget(target);}
  out<<"stamp_ns,accepted,reason,points,overlap,rmse_m,shift_m,angle_deg,fit_ms,x,y,z,qx,qy,qz,qw,map_odom_x,map_odom_y,map_odom_z,map_odom_qx,map_odom_qy,map_odom_qz,map_odom_qw,window_scans,registration_points,ndt_converged,plane_count,plane_ratio,eig0,eig1,eig2,eig3,eig4,eig5,candidate_valid,pre_geometry_accept,observation_valid,state_x,state_y,state_z,state_qx,state_qy,state_qz,state_qw\n"<<std::setprecision(17);
  while(packets>>name>>ns>>x>>y>>z>>qx>>qy>>qz>>qw){
    require(ns>last&&name.find('/')==std::string::npos&&name.find("..")==std::string::npos,"bad packet");last=ns;
    T local=pose(x,y,z,qx,qy,qz,qw);if(i==0)M_O=gravity_seed(initial,local)*local.inverse();T guess=M_O*local;
    // A missing manifest entry explicitly contains no cloud. Do not open it or run registration.
    bool fault=name=="-";Cloud::Ptr single(new Cloud);
    if(!fault)single=load(std::string(argv[2])+"/"+name,.20f);Cloud::Ptr src=single;Cloud aligned;
    // Missing packet is absent from the matcher and accumulation history.
    if(!fault){past.emplace_back(local,single);while(past.size()>3)past.pop_front();}
    else past.clear();
    if(accum&&!fault){Cloud::Ptr merged(new Cloud);
      for(const auto& item:past){Cloud tmp;Eigen::Matrix4f relative=(local.inverse()*item.first).matrix().cast<float>();pcl::transformPointCloud(*item.second,tmp,relative);*merged+=tmp;}src=voxel(merged);}
    Geometry geom;bool ndt_ok=false;
    pcl::IterativeClosestPoint<pcl::PointXYZ,pcl::PointXYZ> icp;
    if(!fault){icp.setInputSource(src);icp.setInputTarget(target);}
    icp.setMaxCorrespondenceDistance(1.0);icp.setMaximumIterations(35);icp.setTransformationEpsilon(1e-7);icp.setEuclideanFitnessEpsilon(1e-5);
    bool good=false,candidate_valid=false,pre_geometry_accept=false;std::string reason="forced_missing";double overlap=0,rmse=-1,shift=-1,angle=-1,ms=0;T result=guess;
    if(!fault){
      auto s=std::chrono::steady_clock::now();Eigen::Matrix4f start=guess.matrix().cast<float>();
      if(coarse){ndt.setInputSource(src);Cloud tmp;ndt.align(tmp,start);ndt_ok=ndt.hasConverged()&&ndt.getFinalTransformation().allFinite();if(ndt_ok)start=ndt.getFinalTransformation();}
      icp.align(aligned,start);ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-s).count();
      Eigen::Matrix4d m=icp.getFinalTransformation().cast<double>();
      if(m.allFinite()&&std::abs(m.block<3,3>(0,0).determinant()-1)<.01){
        candidate_valid=true;Eigen::Quaterniond q(m.block<3,3>(0,0));result=T::Identity();result.linear()=q.normalized().toRotationMatrix();result.translation()=m.block<3,1>(0,3);
        shift=(guess.translation()-result.translation()).norm();
        angle=Eigen::AngleAxisd(guess.linear().transpose()*result.linear()).angle()/d;
        std::size_t in=0;double sum=0;std::vector<int> idx(1);std::vector<float> dist(1);
        // Acceptance score always uses the same current single scan, not the accumulated source.
        Cloud gate_cloud;Eigen::Matrix4f fit=result.matrix().cast<float>();pcl::transformPointCloud(*single,gate_cloud,fit);
        for(const auto& p:gate_cloud)if(pcl::isFinite(p)&&kd.nearestKSearch(p,1,idx,dist)==1&&dist[0]<=.25f){++in;sum+=dist[0];}
        geom=geometry(gate_cloud,*target,kd,result);
        overlap=double(in)/single->size();if(in)rmse=std::sqrt(sum/in);
        good=icp.hasConverged()&&overlap>=.45&&rmse>=0&&rmse<=.30&&shift<=2&&angle<=15;
        reason=good?"accepted":!icp.hasConverged()?"not_converged":overlap<.45?"low_overlap":rmse<0||rmse>.30?"residual":"correction";
        pre_geometry_accept=good;
        if(good&&!geometry_ok(geom)){good=false;reason=geom.planes<100?"low_plane_count":"degenerate_geometry";}
      }else reason="nonfinite_or_rotation";
    }
    if(good)M_O=result*local.inverse(); // local state is const, rejected observations never change transform.
    T state=M_O*local;Eigen::Quaterniond q(result.linear()),mq(M_O.linear()),sq(state.linear());
    out<<ns<<","<<good<<","<<reason<<","<<single->size()<<","<<overlap<<","<<rmse<<","<<shift<<","<<angle<<","<<ms<<","<<result.translation().x()<<","<<result.translation().y()<<","<<result.translation().z()<<","<<q.x()<<","<<q.y()<<","<<q.z()<<","<<q.w()<<","<<M_O.translation().x()<<","<<M_O.translation().y()<<","<<M_O.translation().z()<<","<<mq.x()<<","<<mq.y()<<","<<mq.z()<<","<<mq.w()<<","<<(fault?0:1)<<","<<src->size()<<","<<ndt_ok<<","<<geom.planes<<","<<geom.ratio;
    for(double e:geom.spectrum)out<<","<<e;
    out<<","<<candidate_valid<<","<<pre_geometry_accept<<","<<good<<","<<state.translation().x()<<","<<state.translation().y()<<","<<state.translation().z()<<","<<sq.x()<<","<<sq.y()<<","<<sq.z()<<","<<sq.w()<<"\n";
    ++i;
  }
  require(i>=30&&out.good(),"insufficient packets");return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 2;}
}
