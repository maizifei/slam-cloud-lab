#!/usr/bin/env python3
"""Audit actual new r-r Pose3 factors and first posterior residuals, after C3-A patch.
No new constraints or solver changes. Only the experiment's adapter.walk changes.
"""
from pathlib import Path
import sys

p=Path(sys.argv[1])/'holistic_fusion/include/holistic_fusion/core/optimizer/OptimizerIsam2FixedLag.hpp'
s=p.read_text()
def edit(a,b):
    global s
    assert s.count(a)==1,(str(p),a[:120],s.count(a))
    s=s.replace(a,b)

edit('#include <gtsam/inference/Symbol.h>','#include <gtsam/inference/Symbol.h>\n#include <gtsam/slam/BetweenFactor.h>')
edit('''                      newGraphKeysTimeStampMap, c3Result, newGraphFactors.size(), depth);
    }''','''                      newGraphKeysTimeStampMap, c3Result, newGraphFactors.size(), depth);
      // Use actual factors passed to the successful update, not the requested parameter.
      recordC3BReferenceTransitions_(newGraphFactors);
    }''')
edit('''  // Optimizer itself''','''  // C3-B1: observe only newly submitted r-r BetweenFactor<Pose3> edges.
  // Read-only estimates after the successful update, not a second optimization.
  // A diagnostic failure must not cause a solver retry.
  void recordC3BReferenceTransitions_(const gtsam::NonlinearFactorGraph& factors) noexcept {
    try {
      const auto& stamps = fixedLagSmootherPtr_->timestamps();
      std::ostringstream out; out << std::setprecision(17);
      for (const auto& f : factors) {
        const auto* edge = dynamic_cast<const gtsam::BetweenFactor<gtsam::Pose3>*>(f.get());
        if (!edge || edge->keys().size()!=2) continue;
        const auto i=edge->keys()[0], j=edge->keys()[1];
        if (gtsam::Symbol(i).chr()!='r' || gtsam::Symbol(j).chr()!='r') continue;
        const auto model=edge->noiseModel();
        if (!model) throw std::runtime_error("C3B reference edge missing noise model");
        const auto sig=model->sigmas();
        if (sig.size()!=6) throw std::runtime_error("C3B reference edge not 6D");
        const auto delta=edge->measured().translation();
        const bool both=stamps.count(i)>0 && stamps.count(j)>0;
        gtsam::Vector6 error=gtsam::Vector6::Zero();
        if (both) {
          const auto a=fixedLagSmootherPtr_->calculateEstimate<gtsam::Pose3>(i);
          const auto b=fixedLagSmootherPtr_->calculateEstimate<gtsam::Pose3>(j);
          // GTSAM build uses SE(3) Expmap, so this is the unwhitened local error.
          error=gtsam::Pose3::Logmap(edge->measured().between(a.between(b)));
        }
        out << "HF_C3B_BETWEEN," << c3UpdateId_ << "," << static_cast<unsigned long long>(i) << ","
            << static_cast<unsigned long long>(j) << "," << int(model->isConstrained());
        for (int k=0;k<6;++k) out << "," << sig(k);
        for (int k=0;k<3;++k) out << "," << delta(k);
        out << "," << int(both);
        for (int k=0;k<6;++k) out << "," << error(k);
        out << "\\n";
      }
      const auto payload=out.str();
      if (!payload.empty()) std::fputs(payload.c_str(), stderr);
    } catch (...) {
      std::fprintf(stderr,"HF_C3B_DIAG_EXCEPTION,%llu\\n",c3UpdateId_);
    }
  }
  // Optimizer itself''')
p.write_text(s)
