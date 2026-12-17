#!/usr/bin/env python3
"""Add opt-in gravity-aligned reference walk only to LioAbsolute; preserve all other branches."""
from pathlib import Path
import sys
import shutil
root=Path(sys.argv[1])/'holistic_fusion/include/holistic_fusion'
here=Path(__file__).resolve().parent
def edit(p,old,new):
    s=p.read_text()
    assert s.count(old)==1,(str(p),old,s.count(old))
    p.write_text(s.replace(old,new,1))
p=root/'measurements/UnaryMeasurementAbsolute.h'
edit(p,'  bool holdReferenceKeyframe = false;',
       '  bool gravityAlignedReferenceWalk = false;  // E2D opt-in\n  bool holdReferenceKeyframe = false;')
p=root/'factors/gmsf_expression/GmsfUnaryExpressionAbsolut.h'
dst=p.parent/'GravityAlignedReferenceWalk.h'
assert not dst.exists()
shutil.copyfile(here/'GravityAlignedReferenceWalk.h',dst)
edit(p,'#include "holistic_fusion/factors/gmsf_expression/GmsfUnaryExpression.h"',
       '#include "holistic_fusion/factors/gmsf_expression/GmsfUnaryExpression.h"\n#include "holistic_fusion/factors/gmsf_expression/GravityAlignedReferenceWalk.h"')
edit(p,'''          gtsam::SharedDiagonal noiseModelPtr =
              gtsam::noiseModel::Diagonal::Sigmas(gmsfUnaryAbsoluteMeasurementPtr_->se3AlignmentRandomWalk());''',
'''          const bool gravityWalk = gmsfUnaryAbsoluteMeasurementPtr_->gravityAlignedReferenceWalk;
          if (gravityWalk && (gmsfUnaryAbsoluteMeasurementPtr_->fixedFrameName() != "lio_world" ||
                             gmsfUnaryAbsoluteMeasurementPtr_->worldFrameName() != "hf_world"))
            throw std::logic_error("E2D gravity walk requires lio_world -> gravity-aligned hf_world");
          const gtsam::Vector6 sigmas = gmsfUnaryAbsoluteMeasurementPtr_->se3AlignmentRandomWalk();
          const auto noiseModelPtr = referenceWalkNoise(gravityWalk, T_W_fixedFrameOld_belief,
                                                        T_fixedFrameOld_fixedFrame, sigmas);
          if (gravityWalk) {
            const Eigen::Vector3d u = (T_W_fixedFrameOld_belief*T_fixedFrameOld_fixedFrame)
                .rotation().matrix().transpose()*Eigen::Vector3d::UnitZ();
            std::fprintf(stderr, "HF_E2D_WALK_AXIS,%llu,%llu,%.17g,%.17g,%.17g,%.17g,%.17g\\n",
                static_cast<unsigned long long>(oldGtsamKey), static_cast<unsigned long long>(graphKey.key()),
                u.x(),u.y(),u.z(),sigmas(0),sigmas(2));
          }''')
p=root/'core/optimizer/OptimizerIsam2FixedLag.hpp'
edit(p,'''        out << "\\n";
      }
      const auto payload=out.str();''','''        out << "\\n";
        // Full covariance and actual whitened residual for unconstrained random walks.
        if (!model->isConstrained()) {
          const auto* gaussian=dynamic_cast<const gtsam::noiseModel::Gaussian*>(model.get());
          if (!gaussian) throw std::runtime_error("E2D expected Gaussian reference edge");
          const auto C=gaussian->covariance();
          if (C.rows()!=6 || C.cols()!=6 || !C.allFinite())
            throw std::runtime_error("E2D invalid covariance");
          out << "HF_E2D_EDGE_COV," << c3UpdateId_ << "," << static_cast<unsigned long long>(i)
              << "," << static_cast<unsigned long long>(j) << "," << int(both);
          for(int row=0;row<6;++row) for(int col=0;col<6;++col) out << "," << C(row,col);
          out << "," << (both ? model->whiten(error).squaredNorm() : -1.) << "\\n";
        }
      }
      const auto payload=out.str();''')
p=Path('adapter/rtk_hf_adapter/src/estimator.cpp')
edit(p,'    post_lock_walk_=vec6("adapter.post_lock_walk",std::vector<double>(walk_.data(),walk_.data()+6));',
'''    post_lock_walk_=vec6("adapter.post_lock_walk",std::vector<double>(walk_.data(),walk_.data()+6));
    const auto model=declare_parameter("adapter.reference_walk_rotation_model",std::string("local_diagonal"));
    if(model!="local_diagonal" && model!="gravity_aligned") throw std::runtime_error("invalid reference walk model");
    gravity_aligned_walk_=(model=="gravity_aligned");
    if(gravity_aligned_walk_){
      for(const auto* s : {&walk_,&post_lock_walk_})
        if(!s->allFinite() || s->minCoeff()<=0. || std::abs((*s)(0)-(*s)(1))>1e-12)
          throw std::runtime_error("gravity aligned walk requires positive sigmas and isotropic tilt");
    }''')
edit(p,'    obs.referenceAlignmentPhaseShiftS=phase_shift_;','    obs.gravityAlignedReferenceWalk=gravity_aligned_walk_;\n    obs.referenceAlignmentPhaseShiftS=phase_shift_;')
edit(p,'  std::ofstream anchor_log_;std::string alignment_policy_;','  std::ofstream anchor_log_;std::string alignment_policy_;\n  bool gravity_aligned_walk_=false;')
