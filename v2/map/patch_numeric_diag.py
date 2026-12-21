"""Opt-in map startup perturbation and TBB concurrency control, isolated overlay."""
import argparse, hashlib
from pathlib import Path
from patch_startup_diag import LOCKS, once, ros, observe, reloc

def perturb(s):
    s=reloc(s)
    s=once(s,'#include <iomanip>','#include <iomanip>\n#include <cstdlib>\n#include <tbb/global_control.h>')
    s=once(s,'void SuperLIOReLoc::init(){','''void SuperLIOReLoc::init(){
  const char* serial = std::getenv("MAP_DIAG_SERIAL");
  if (serial && std::string(serial) == "1") {
    static tbb::global_control serial_limit(tbb::global_control::max_allowed_parallelism, 1);
    LOG(INFO) << "MAP_DIAG_SERIAL max_allowed_parallelism=1";
  }
''')
    return once(s,'  state.p = init_guess_T.block<3, 1>(0, 3);','''  state.p = init_guess_T.block<3, 1>(0, 3);
  const char* perturb = std::getenv("MAP_DIAG_INIT_X");
  const double dx = perturb ? std::stod(perturb) : 0.0;
  if (!std::isfinite(dx) || std::abs(dx) > 0.000020001)
    throw std::runtime_error("invalid numeric diagnostic perturbation");
  const double before = state.p.x();
  state.p.x() += static_cast<scalar>(dx);
  LOG(INFO) << std::setprecision(17) << "MAP_DIAG_PERTURB requested=" << dx
            << " applied=" << (static_cast<double>(state.p.x())-before)
            << " p=" << state.p.transpose();
''')
def observe_detail(s):
    s=observe(s)
    return once(s,'              << " norm=" << pose.t_.norm();','''              << " norm=" << pose.t_.norm();
    LOG(INFO) << std::setprecision(17) << "MAP_DIAG_MATRIX stamp=" << measures_.lidar.end_time
              << " iter=" << iter_num << " info_diag=" << sum_HTVH.diagonal().transpose()
              << " rhs=" << sum_HTVr.transpose();''')
def main():
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args()
    for name,fn in zip(LOCKS,(ros,observe_detail,perturb)):
        path=a.root/name;b=path.read_bytes()
        if hashlib.sha1(b'blob '+str(len(b)).encode()+b'\0'+b).hexdigest()!=LOCKS[name]:
            raise ValueError('upstream git blob changed: '+name)
        path.write_text(fn(b.decode()))
if __name__=='__main__':main()
