#include "diagnostic_policy.h"
#include <cassert>
#include <iostream>
using namespace unified_fusion::map5bf;
Pose p(double x,double y=0){Pose T=Pose::Identity();T.translation()<<x,y,0.;return T;}
int main(){
 verifyScope(.5,false,false);verifyScope(2.5,false,true);verifyScope(.5,true,true);
 for(auto x:{1.,3.,2.5}){bool caught=false;try{verifyScope(x,true,false);}catch(const std::invalid_argument&){caught=true;}assert(caught);}
 Recovery r;assert(!r.evaluate(0,p(0),p(0),true,0).recovery);
 assert(!r.evaluate(35,p(1),p(3),false,0).recovery);
 assert(!r.evaluate(40,p(2),p(4),false,0).recovery);
 assert(r.evaluate(45,p(3),p(5),false,0).recovery);
 assert(!r.evaluate(50,p(4),p(4),true,0).recovery);
 assert(!r.evaluate(85,p(5),p(7),false,0).recovery);
 assert(!r.evaluate(90,p(6),p(8,3),false,0).recovery);
 assert(!r.evaluate(95,p(7),p(9),false,0).recovery);
 Recovery common;assert(!common.evaluate(35,p(1),p(4),false,0).recovery);
 assert(!common.evaluate(40,p(2),p(5),false,0).recovery);
 assert(common.evaluate(45,p(3),p(6),false,0).recovery); // common mode ambiguity must NOT be concealed
 Recovery gap;gap.evaluate(35,p(1),p(3),false,0);gap.evaluate(70,p(2),p(4),false,0);assert(!gap.evaluate(75,p(3),p(5),false,0).recovery);
 Recovery cap;for(int i=0;i<3;i++)assert(!cap.evaluate(35+5*i,p(i),p(i+9),false,0).recovery);
 std::cout<<"Map5BF exact scope, recovery three-witness, impulse, common-mode ambiguity, stale/cap verified\n";
}
