#include "recovery_policy.h"
#include <iostream>
#include <iomanip>
int main(int argc,char**argv){
 if(argc!=6)return 2;
 RecoveryPolicy p(std::stoll(argv[1]),std::stoll(argv[2]),std::stoi(argv[3]),std::stod(argv[4]),std::stod(argv[5]));
 std::int64_t t;
 while(std::cin>>t){auto d=p.observe(t);std::cout<<std::setprecision(17)<<t<<","<<d.accept<<","<<d.scale<<","<<d.phase<<","<<d.streak<<"\n";}
}
