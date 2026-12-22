#include <set>
// Reuse audited C1 geometry, voxelization, thresholds; distinct seed / dynamic target driver.
#define main original_matcher_main
#include "../map_match_c1.cpp"
#undef main
#include <pcl/search/kdtree.h>
int main(int argc,char**argv){
 try{
  if(argc==2&&std::string(argv[1])=="--self-test")return original_matcher_main(argc,argv);
  require(argc==1,"worker stdin protocol");
  std::vector<std::string> active;Cloud::Ptr target(new Cloud);pcl::KdTreeFLANN<pcl::PointXYZ> kd;pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());
  std::size_t raw_count=0;std::int64_t last=0,n=0;std::string scan;double x,y,z,qx,qy,qz,qw;
  constexpr double d=3.14159265358979323846/180.;
  std::cout<<"source_ns,accepted,reason,source_points,target_raw_points,target_points,rebuilt,load_ms,fit_ms,total_ms,overlap,rmse_m,shift_m,angle_deg,plane_count,plane_ratio,x,y,z,qx,qy,qz,qw\n"<<std::setprecision(17)<<std::flush;
  while(std::cin>>n>>scan>>x>>y>>z>>qx>>qy>>qz>>qw){
    auto total_start=std::chrono::steady_clock::now();
    require(n>last,"source order");last=n;T guess=pose(x,y,z,qx,qy,qz,qw);
    std::size_t count;require(bool(std::cin>>count)&&count>0&&count<=300,"target count");
    std::vector<std::string> paths(count);for(auto&f:paths)require(bool(std::cin>>f),"target path");require(std::set<std::string>(paths.begin(),paths.end()).size()==count,"duplicate tile");
    bool rebuilt=paths!=active;double load_ms=0;
    if(rebuilt){
      auto start=std::chrono::steady_clock::now();Cloud::Ptr raw(new Cloud);
      for(const auto& f:paths){Cloud tmp;require(pcl::io::loadPCDFile(f,tmp)==0,"target tile load");*raw+=tmp;}
      raw->is_dense=false;std::vector<int> idx;pcl::removeNaNFromPointCloud(*raw,*raw,idx);raw_count=raw->size();
      target=voxel(raw);require(target->size()>=100,"target geometry insufficient");kd.setInputCloud(target);tree.reset(new pcl::search::KdTree<pcl::PointXYZ>());tree->setInputCloud(target);active=paths;
      load_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    }
    auto src=load(scan,.20f);Cloud aligned;
    pcl::IterativeClosestPoint<pcl::PointXYZ,pcl::PointXYZ> icp;icp.setInputSource(src);icp.setInputTarget(target);icp.setSearchMethodTarget(tree,true);
    icp.setMaxCorrespondenceDistance(1.0);icp.setMaximumIterations(35);icp.setTransformationEpsilon(1e-7);icp.setEuclideanFitnessEpsilon(1e-5);
    auto start=std::chrono::steady_clock::now();icp.align(aligned,guess.matrix().cast<float>());double fit_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    Geometry geom;bool good=false;std::string reason="nonfinite_or_rotation";double overlap=0,rmse=-1,shift=-1,angle=-1;T result=guess;
    Eigen::Matrix4d m=icp.getFinalTransformation().cast<double>();
    if(m.allFinite()&&std::abs(m.block<3,3>(0,0).determinant()-1)<.01){
      Eigen::Quaterniond q(m.block<3,3>(0,0));result=T::Identity();result.linear()=q.normalized().toRotationMatrix();result.translation()=m.block<3,1>(0,3);
      shift=(guess.translation()-result.translation()).norm();angle=Eigen::AngleAxisd(guess.linear().transpose()*result.linear()).angle()/d;
      std::size_t in=0;double sum=0;std::vector<int> idx(1);std::vector<float> dist(1);Cloud gate_cloud;
      pcl::transformPointCloud(*src,gate_cloud,result.matrix().cast<float>());
      for(const auto& p:gate_cloud)if(pcl::isFinite(p)&&kd.nearestKSearch(p,1,idx,dist)==1&&dist[0]<=.25f){++in;sum+=dist[0];}
      geom=geometry(gate_cloud,*target,kd,result);overlap=double(in)/src->size();if(in)rmse=std::sqrt(sum/in);
      good=icp.hasConverged()&&overlap>=.45&&rmse>=0&&rmse<=.30&&shift<=2&&angle<=15;
      reason=good?"accepted":!icp.hasConverged()?"not_converged":overlap<.45?"low_overlap":rmse<0||rmse>.30?"residual":"correction";
      if(good&&!geometry_ok(geom)){good=false;reason=geom.planes<100?"low_plane_count":"degenerate_geometry";}
    }
    const auto total_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-total_start).count();Eigen::Quaterniond q(result.linear());
    std::cout<<n<<","<<good<<","<<reason<<","<<src->size()<<","<<raw_count<<","<<target->size()<<","<<rebuilt<<","<<load_ms<<","<<fit_ms<<","<<total_ms<<","<<overlap<<","<<rmse<<","<<shift<<","<<angle<<","<<geom.planes<<","<<geom.ratio<<","<<result.translation().x()<<","<<result.translation().y()<<","<<result.translation().z()<<","<<q.x()<<","<<q.y()<<","<<q.z()<<","<<q.w()<<"\n"<<std::flush;
  }
  require(std::cin.eof(),"invalid protocol");return 0;
 }catch(const std::exception& e){std::cerr<<"P09B_WORKER "<<e.what()<<"\n";return 2;}
}
