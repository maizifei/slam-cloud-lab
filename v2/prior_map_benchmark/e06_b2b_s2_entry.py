"""One external initial pose through the existing native SetInitPose API.
Only the application entry changes; core algorithm files remain unchanged.
"""
import hashlib,sys
from pathlib import Path
p=Path(sys.argv[1])/'src/app/run_loc_online.cc'
s=p.read_text()
def replace(a,b):
    global s
    assert s.count(a)==1,a
    s=s.replace(a,b)
replace('#include <glog/logging.h>', '#include <glog/logging.h>\n#include <fstream>\n#include <cmath>\n#include <Eigen/Geometry>')
replace('DEFINE_string(config,', 'DEFINE_string(seed_file, "", "single initial map pose XYZ QXYZW");\nDEFINE_string(config,')
replace('    LocSystem::Options opt;', '''    std::ifstream seed(FLAGS_seed_file);
    double x,y,z,qx,qy,qz,qw;
    if (!(seed >> x >> y >> z >> qx >> qy >> qz >> qw)) {
        LOG(ERROR) << "missing seed pose";
        return 2;
    }
    Eigen::Vector3d t(x,y,z);
    Eigen::Quaterniond q(qw,qx,qy,qz);
    if (!t.allFinite() || !q.coeffs().allFinite() || std::abs(q.norm()-1.0)>0.01) {
        LOG(ERROR) << "invalid seed pose";
        return 2;
    }
    q.normalize();
    LocSystem::Options opt;''')
replace('        LOG(ERROR) << "failed to init loc";','        LOG(ERROR) << "failed to init loc";\n        return 3;')
replace('    loc.SetInitPose(SE3());','    loc.SetInitPose(SE3(q, t));')
p.write_text(s)
print('entry SHA256:',hashlib.sha256(p.read_bytes()).hexdigest())
