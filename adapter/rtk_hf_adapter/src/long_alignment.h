#pragma once
#include <Eigen/Dense>
#include <deque>
#include <vector>
#include <cmath>
#include <algorithm>
// Pairs are LIO and GNSS antenna positions in respective frames.
// Robust rigid fit on reserved GNSS fixes only; horizontal geometry guard.
// No checkpoints or future fixes enter this estimator.
struct AlignmentPair { double t; Eigen::Vector3d m,w; };
struct AlignmentFit {
  bool valid=false;
  Eigen::Matrix3d rotation=Eigen::Matrix3d::Identity();
  double span=0, minor=0, major=0, rms=0, sigma=0;
  size_t n=0;
};
inline AlignmentFit longFit(const std::deque<AlignmentPair>& data,double end,double window) {
  using V=Eigen::Vector3d; using M=Eigen::Matrix3d;
  AlignmentFit f; std::vector<AlignmentPair> p;
  for(const auto& a:data) if(a.t<=end && a.t>=end-window) p.push_back(a);
  f.n=p.size(); if(f.n<12)return f;
  V mean=V::Zero(); for(const auto& a:p)mean+=a.m;mean/=double(p.size());
  Eigen::Matrix2d xy=Eigen::Matrix2d::Zero();
  for(const auto& a:p){
    Eigen::Vector2d v=(a.m-mean).head<2>();xy+=v*v.transpose();
    f.span=std::max(f.span,(a.m-p.front().m).head<2>().norm());
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(xy/double(p.size()));
  f.minor=std::sqrt(std::max(0.,es.eigenvalues()(0)));f.major=std::sqrt(std::max(0.,es.eigenvalues()(1)));
  if(f.span<15. || f.minor<1.5 || f.minor/f.major<0.12)return f;
  std::vector<double> weights(p.size(),1.);
  V t=V::Zero();
  for(int iter=0;iter<5;++iter){
    double n=0; V m=V::Zero(),w=V::Zero();
    for(size_t i=0;i<p.size();++i){n+=weights[i];m+=weights[i]*p[i].m;w+=weights[i]*p[i].w;}
    m/=n;w/=n;M H=M::Zero();
    for(size_t i=0;i<p.size();++i)H+=weights[i]*(p[i].m-m)*(p[i].w-w).transpose();
    Eigen::JacobiSVD<M> s(H,Eigen::ComputeFullU|Eigen::ComputeFullV);
    M fix=M::Identity();fix(2,2)=(s.matrixV()*s.matrixU().transpose()).determinant()<0?-1.:1.;
    f.rotation=s.matrixV()*fix*s.matrixU().transpose();t=w-f.rotation*m;
    for(size_t i=0;i<p.size();++i){double r=(p[i].w-f.rotation*p[i].m-t).norm();weights[i]=std::min(1.,.15/std::max(1e-9,r));}
  }
  double v=0;for(const auto& a:p)v+=(a.w-f.rotation*a.m-t).squaredNorm();
  f.rms=std::sqrt(v/p.size());
  // Conservative bound: do not assume all temporally correlated fixes independent.
  f.sigma=std::clamp(std::max(.0035,f.rms/std::max(1.,f.minor*std::sqrt(4.))),.0035,.05);
  f.valid=f.rotation.allFinite() && f.rms<.20 && f.rotation(2,2)>std::cos(.15);
  return f;
}
