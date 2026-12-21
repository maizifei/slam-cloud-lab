// Independent offline scan-to-prior-map candidate. Never modifies/publishes local LIO.
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/icp.h>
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
int main(int argc,char**argv){
 try{
  require(argc==6,"usage: matcher map packet-dir seed arm output");
  auto target=load(argv[1],.20f);pcl::KdTreeFLANN<pcl::PointXYZ> kd;kd.setInputCloud(target);
  std::ifstream packets(std::string(argv[2])+"/packets.txt"),seed(argv[3]);std::ofstream out(argv[5]);require(packets&&seed&&out,"input/output missing");
  double x,y,z,rx,ry,rz;require(bool(seed>>x>>y>>z>>rx>>ry>>rz),"seed");
  constexpr double d=3.14159265358979323846/180.;T initial=T::Identity();
  initial.linear()=(Eigen::AngleAxisd(rz*d,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(ry*d,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(rx*d,Eigen::Vector3d::UnitX())).toRotationMatrix();initial.translation()<<x,y,z;
  std::string name;int64_t ns;double qx,qy,qz,qw;T M_O=T::Identity();unsigned i=0;int64_t last=0;std::string arm=argv[4];require(arm=="nominal"||arm=="drop","unknown arm");
  out<<"stamp_ns,accepted,reason,points,overlap,rmse_m,shift_m,angle_deg,fit_ms,x,y,z,qx,qy,qz,qw,map_odom_x,map_odom_y,map_odom_z,map_odom_qx,map_odom_qy,map_odom_qz,map_odom_qw\n"<<std::setprecision(17);
  while(packets>>name>>ns>>x>>y>>z>>qx>>qy>>qz>>qw){
    require(ns>last&&name.find('/')==std::string::npos&&name.find("..")==std::string::npos,"bad packet");last=ns;
    T local=pose(x,y,z,qx,qy,qz,qw);if(i==0)M_O=initial*local.inverse();T guess=M_O*local;
    auto src=load(std::string(argv[2])+"/"+name,.20f);Cloud aligned;
    pcl::IterativeClosestPoint<pcl::PointXYZ,pcl::PointXYZ> icp;icp.setInputSource(src);icp.setInputTarget(target);
    icp.setMaxCorrespondenceDistance(1.0);icp.setMaximumIterations(35);icp.setTransformationEpsilon(1e-7);icp.setEuclideanFitnessEpsilon(1e-5);
    bool fault=arm=="drop"&&i>=15&&i<25;bool good=false;std::string reason="forced_missing";double overlap=0,rmse=-1,shift=-1,angle=-1,ms=0;T result=guess;
    if(!fault){
      auto s=std::chrono::steady_clock::now();icp.align(aligned,guess.matrix().cast<float>());ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-s).count();
      Eigen::Matrix4d m=icp.getFinalTransformation().cast<double>();
      if(m.allFinite()&&std::abs(m.block<3,3>(0,0).determinant()-1)<.01){
        Eigen::Quaterniond q(m.block<3,3>(0,0));result=T::Identity();result.linear()=q.normalized().toRotationMatrix();result.translation()=m.block<3,1>(0,3);
        shift=(guess.translation()-result.translation()).norm();
        angle=Eigen::AngleAxisd(guess.linear().transpose()*result.linear()).angle()/d;
        std::size_t in=0;double sum=0;std::vector<int> idx(1);std::vector<float> dist(1);
        for(const auto& p:aligned)if(pcl::isFinite(p)&&kd.nearestKSearch(p,1,idx,dist)==1&&dist[0]<=.25f){++in;sum+=dist[0];}
        overlap=double(in)/src->size();if(in)rmse=std::sqrt(sum/in);
        good=icp.hasConverged()&&overlap>=.45&&rmse>=0&&rmse<=.30&&shift<=2&&angle<=15;
        reason=good?"accepted":!icp.hasConverged()?"not_converged":overlap<.45?"low_overlap":rmse<0||rmse>.30?"residual":"correction";
      }else reason="nonfinite_or_rotation";
    }
    if(good)M_O=result*local.inverse(); // local state is const, rejected observations never change transform.
    Eigen::Quaterniond q(result.linear()),mq(M_O.linear());
    out<<ns<<","<<good<<","<<reason<<","<<src->size()<<","<<overlap<<","<<rmse<<","<<shift<<","<<angle<<","<<ms<<","<<result.translation().x()<<","<<result.translation().y()<<","<<result.translation().z()<<","<<q.x()<<","<<q.y()<<","<<q.z()<<","<<q.w()<<","<<M_O.translation().x()<<","<<M_O.translation().y()<<","<<M_O.translation().z()<<","<<mq.x()<<","<<mq.y()<<","<<mq.z()<<","<<mq.w()<<"\n";
    ++i;
  }
  require(i>=30&&out.good(),"insufficient packets");return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 2;}
}
