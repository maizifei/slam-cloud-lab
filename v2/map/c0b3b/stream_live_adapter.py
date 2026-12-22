"""L-R only: prewarm map index; defer seed to actual postapproval source.
Preserve C1 geometry and ICP configuration, reuse immutable registration target tree.
Original batch and B1R adapter are unchanged. Same-runner pose/gate regression required.
"""
import subprocess,sys
from pathlib import Path
here=Path(__file__).resolve().parent
out=Path(sys.argv[1])
subprocess.run([sys.executable,str(here/'stream_adapter.py'),str(out)],check=True)
s=out.read_text()
def change(old,new):
    global s
    assert s.count(old)==1,old
    s=s.replace(old,new,1)
change('#include <pcl/kdtree/kdtree_flann.h>','#include <pcl/kdtree/kdtree_flann.h>\n#include <pcl/search/kdtree.h>')
change('const bool streaming=std::string(argv[4])=="gravity_stream";','const bool streaming=std::string(argv[4])=="gravity_stream";\n  const bool deferred=streaming && std::string(argv[3])=="-";')
change('std::ifstream packets,seed(argv[3]);std::ofstream outfile;','std::ifstream packets,seed;std::ofstream outfile;\n  if(!deferred)seed.open(argv[3]);')
change('require((streaming||packets.good())&&seed&&out,"input/output missing");','require((streaming||packets.good())&&(deferred||seed.good())&&out,"input/output missing");')
change('double x,y,z,rx,ry,rz;require(bool(seed>>x>>y>>z>>rx>>ry>>rz),"seed");','double x,y,z,rx,ry,rz;')
change('  initial.linear()=(Eigen::AngleAxisd(rz*d,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(ry*d,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(rx*d,Eigen::Vector3d::UnitX())).toRotationMatrix();initial.translation()<<x,y,z;','''  // Construct registration's default sorted target search tree once.
  pcl::search::KdTree<pcl::PointXYZ>::Ptr registration_tree(new pcl::search::KdTree<pcl::PointXYZ>());
  registration_tree->setInputCloud(target);''')
change('out.flush(); // Header emitted only after target map and seed initialized.','''out.flush(); // Ready: immutable map and both target indices are initialized, no seed or packet read.
  std::istream& seed_input=deferred?std::cin:seed;
  require(bool(seed_input>>x>>y>>z>>rx>>ry>>rz),"seed");
  initial.linear()=(Eigen::AngleAxisd(rz*d,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(ry*d,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(rx*d,Eigen::Vector3d::UnitX())).toRotationMatrix();initial.translation()<<x,y,z;''')
change('if(!fault){icp.setInputSource(src);icp.setInputTarget(target);}','if(!fault){icp.setInputSource(src);icp.setInputTarget(target);icp.setSearchMethodTarget(registration_tree,true);}')
change('require(i>=30&&out.good(),"insufficient packets");','require((streaming?i>=1:i>=30)&&out.good(),"insufficient packets");')
out.write_text(s)
