#include "kernels.hpp"
#include <omp.h>
#include <boost/random.hpp>
#include <pcl/common/transforms.h>
#include <pclomp/voxel_grid_covariance_omp_impl.hpp>
#include <pclomp/ndt_omp.h>
#include <pclomp/ndt_omp_impl.hpp>
namespace {
using P=pcl::PointXYZ;
using C=pcl::PointCloud<P>;
C::Ptr convert(const XYZ& pts){
  C::Ptr c(new C);
  c->reserve(pts.size());
  for(auto& p:pts)c->push_back(P(p[0],p[1],p[2]));
  return c;
}
struct NDT final:Kernel {
  pclomp::NormalDistributionsTransform<P,P> ndt;
  explicit NDT(const XYZ& pts) {
    ndt.setNumThreads(1);
    ndt.setNeighborhoodSearchMethod(pclomp::DIRECT7);
    ndt.setResolution(1.0);
    ndt.setStepSize(0.1);
    ndt.setTransformationEpsilon(0.001);
    ndt.setMaximumIterations(35);
    ndt.setInputTarget(convert(pts));
  }
  Match solve(const XYZ& src,const Pose& seed) override {
    ndt.setInputSource(convert(src));
    C output;
    ndt.align(output,seed.matrix().cast<float>());
    Pose x=Pose::Identity();
    x.matrix()=ndt.getFinalTransformation().cast<double>();
    return {x,ndt.hasConverged(),ndt.getFinalNumIteration()};
  }
};
}
std::unique_ptr<Kernel> ndt_backend(const XYZ& p){return std::make_unique<NDT>(p);}
