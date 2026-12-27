#include "kernels.hpp"
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/ann/gaussian_voxelmap.hpp>
#include <small_gicp/util/normal_estimation.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/registration/reduction_omp.hpp>
#include <small_gicp/registration/registration.hpp>
namespace sg=small_gicp;
namespace {
struct Small final:Kernel {
  using PC=sg::PointCloud;
  using Tree=sg::KdTree<PC>;
  std::shared_ptr<PC> target;
  std::shared_ptr<Tree> tree;
  std::shared_ptr<sg::GaussianVoxelMap> grid;
  Small(const XYZ& points, bool voxel) {
    target=std::make_shared<PC>(points);
    tree=std::make_shared<Tree>(target);
    sg::estimate_covariances(*target,*tree,12);
    if(voxel) {
      grid=std::make_shared<sg::GaussianVoxelMap>(0.5);
      grid->insert(*target);
      tree.reset();
      target.reset();
    }
  }
  Match solve(const XYZ& src, const Pose& seed) override {
    auto cloud=std::make_shared<PC>(src);
    Tree kd(cloud);
    sg::estimate_covariances(*cloud,kd,12);
    sg::Registration<sg::GICPFactor,sg::ParallelReductionOMP> reg;
    reg.reduction.num_threads=1;
    reg.rejector.max_dist_sq=1.0;
    reg.optimizer.max_iterations=35;
    reg.criteria.rotation_eps=0.0002;
    reg.criteria.translation_eps=0.001;
    auto r=grid?reg.align(*grid,*cloud,*grid,seed):reg.align(*target,*cloud,*tree,seed);
    return {r.T_target_source,r.converged && r.num_inliers>=50,int(r.iterations)};
  }
};
}
std::unique_ptr<Kernel> small_backend(const XYZ& p,bool v){return std::make_unique<Small>(p,v);}
