import sys
from pathlib import Path
p=Path(sys.argv[1])/"ros/examples/anymal_estimator_graph/src/lib/AnymalStaticTransforms.cpp"
s=p.read_text()
a="  // Imu to GNSS Link ---\n  try {"
b='\n  REGULAR_COUT << GREEN_START << " Transforms looked up successfully."'
assert s.count(a)==1 and s.count(b)==1
s=s.replace(a,'  // GNSS-disabled replay: skip nonexistent GPS TF.\n  bool useGnss = true;\n  ros::param::param<bool>("~launch/usingGnssUnary", useGnss, true);\n  if (useGnss) {\n  try {')
s=s.replace(b,"\n  }\n"+b)
s=s.replace("#include <tf/transform_listener.h>","#include <tf/transform_listener.h>\n#include <ros/ros.h>")
p.write_text(s)
