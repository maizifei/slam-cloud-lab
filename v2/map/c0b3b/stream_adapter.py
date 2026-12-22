"""Derive the streaming executable from an exact frozen C1 source.
Only I/O/flush changes. Preserve matcher, acceptance and transform update.
"""
import hashlib,json,sys
from pathlib import Path
here=Path(__file__).resolve().parent.parent
req=json.loads((here/'a2c0b3b-request.json').read_text())
src=(here/'map_match_c1.cpp').read_bytes()
assert hashlib.sha256(src).hexdigest()==req['matcher_source_sha256']
s=src.decode()
def change(old,new):
    global s
    assert s.count(old)==1,old
    s=s.replace(old,new,1)
change('std::ifstream packets(std::string(argv[2])+"/packets.txt"),seed(argv[3]);std::ofstream out(argv[5]);require(packets&&seed&&out,"input/output missing");',
       '''const bool streaming=std::string(argv[4])=="gravity_stream";
  std::ifstream packets,seed(argv[3]);std::ofstream outfile;
  if(!streaming){packets.open(std::string(argv[2])+"/packets.txt");outfile.open(argv[5]);}
  std::istream& incoming=streaming?std::cin:packets;
  std::ostream& out=streaming?std::cout:outfile;
  require((streaming||packets.good())&&seed&&out,"input/output missing");''')
change('std::string arm=argv[4];require(arm=="gravity","C1 only supports same single-scan gravity arm");','std::string arm=streaming?"gravity":argv[4];require(arm=="gravity","C1 only supports same single-scan gravity arm");')
change('while(packets>>name>>ns>>x>>y>>z>>qx>>qy>>qz>>qw){','out.flush(); // Header emitted only after target map and seed initialized.\n  while(incoming>>name>>ns>>x>>y>>z>>qx>>qy>>qz>>qw){')
change('    ++i;\n','    out.flush(); // Complete one result before consuming next released scan.\n    ++i;\n')
Path(sys.argv[1]).write_text(s)
