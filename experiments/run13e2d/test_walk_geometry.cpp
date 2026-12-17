#include "holistic_fusion/factors/gmsf_expression/GravityAlignedReferenceWalk.h"
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <Eigen/Eigenvalues>
#include <iostream>
#include <algorithm>
#include <stdexcept>
using namespace gtsam;
using namespace holistic_fusion;
void check(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
void near(double a,double b,double tol,const char* msg){check(std::abs(a-b)<=tol,msg);}
int main(){
  const Vector6 s=(Vector6()<<.0001,.0001,.01,.03,.03,.05).finished();
  const Pose3 D(Rot3::Identity(),Point3(12,-4,3));
  const Pose3 level(Rot3::Rz(.8),Point3(1,2,3));
  const Pose3 tilted(Rot3::RzRyRx(.2,.3,.8),Point3(1,2,3));
  const auto C0=gravityAlignedWalkCovariance(level,D,s);
  const Matrix6 diag=s.array().square().matrix().asDiagonal();
  check((C0-diag).norm()<1e-14,"level equivalence");
  const auto C=gravityAlignedWalkCovariance(tilted,D,s);
  check((C-C.transpose()).norm()<1e-14,"symmetry");
  Eigen::SelfAdjointEigenSolver<Matrix6> eig(C);
  check(eig.info()==Eigen::Success && eig.eigenvalues().minCoeff()>0.,"SPD");
  near(eig.eigenvalues().minCoeff(),s(0)*s(0),1e-14,"minimum eigenvalue");
  check((C.bottomRightCorner<3,3>()-diag.bottomRightCorner<3,3>()).norm()<1e-14,"translation unchanged");
  check(C.topRightCorner<3,3>().norm()==0.,"cross block unchanged");
  const auto noise=referenceWalkNoise(true,tilted,D,s);
  const auto* gauss=dynamic_cast<const noiseModel::Gaussian*>(noise.get());
  check(gauss && (gauss->covariance()-C).norm()<1e-12,"actual Gaussian covariance");
  const auto local=referenceWalkNoise(false,tilted,D,s);
  const auto* local_g=dynamic_cast<const noiseModel::Gaussian*>(local.get());
  check(local_g && (local_g->covariance()-diag).norm()<1e-12,"default diagonal unchanged");
  const Pose3 nominal=tilted*D;
  BetweenFactor<Pose3> f(1,2,D,noise), old(1,2,D,local);
  Values v;
  v.insert(1,tilted);
  v.insert(2,nominal);
  near(f.error(v),0.,1e-12,"centered displacement zero error");
  const double a=.01;
  v.update(2,Pose3(Rot3::Rz(a)*nominal.rotation(),nominal.translation()));
  near(f.error(v),.5*(a/s(2))*(a/s(2)),1e-7,"pure world yaw");
  check(old.error(v)>f.error(v)*10.,"old local walk couples yaw into tilt");
  const double t=.0002;
  v.update(2,Pose3(Rot3::Rx(t)*nominal.rotation(),nominal.translation()));
  near(f.error(v),.5*(t/s(0))*(t/s(0)),1e-7,"pure world tilt");
  const Pose3 yawShift(Rot3::Rz(.9),Point3(4,5,6));
  check((gravityAlignedWalkCovariance(yawShift*tilted,D,s)-C).norm()<1e-12,
        "invariance under global yaw and translation");
  const Pose3 Drot(Rot3::Ry(.1),D.translation());
  const Pose3 n2=tilted*Drot;
  BetweenFactor<Pose3> f2(1,2,Drot,referenceWalkNoise(true,tilted,Drot,s));
  v.update(2,Pose3(Rot3::Rz(a)*n2.rotation(),n2.translation()));
  near(f2.error(v),.5*(a/s(2))*(a/s(2)),1e-7,"general nominal relative rotation tangent");
  for(int mode=0;mode<3;++mode){
    Vector6 bad=s; bad(mode)= mode==0?0.:(mode==1?.001:-.1);
    bool rejected=false;try{gravityAlignedWalkCovariance(tilted,D,bad);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"invalid covariance input accepted");
  }
  std::cout<<"E2D geometry tests PASS: level equivalence, SPD, covariance reconstruction, "
              "centered displacement, world yaw/tilt costs, global yaw invariance, default behavior, invalid inputs\n";
  return 0;
}
