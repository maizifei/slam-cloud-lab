#pragma once
#include <Eigen/Geometry>
#include <memory>
#include <vector>
#include <string>
using XYZ = std::vector<Eigen::Vector3d>;
using Pose = Eigen::Isometry3d;
struct Match {
  Pose X;
  bool converged;
  int iterations;
};
struct Kernel {
  virtual ~Kernel()=default;
  virtual Match solve(const XYZ& src, const Pose& seed)=0;
};
std::unique_ptr<Kernel> small_backend(const XYZ&, bool voxel);
std::unique_ptr<Kernel> ndt_backend(const XYZ&);
