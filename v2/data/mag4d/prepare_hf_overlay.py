"""Isolated Mag4D HF adapter, generated from audited legacy source."""
from pathlib import Path
import shutil
dst=Path('ws/src/rtk_hf_adapter')
shutil.copytree('adapter/rtk_hf_adapter',dst)
p=dst/'src/estimator.cpp';s=p.read_text()
def edit(a,b):
    global s
    assert s.count(a)==1,(a,s.count(a))
    s=s.replace(a,b)
edit('struct Pair { double t; V3 w,e; };','struct Pair { double t; V3 w,e; double sigma=1.; };')
edit('V3 w=V3::Zero(),z=V3::Zero();','V3 w=V3::Zero(),z=V3::Zero(); double sum=0.;')
edit('w+=p[i].w;z+=p[i].e;','double k=1./(p[i].sigma*p[i].sigma);w+=k*p[i].w;z+=k*p[i].e;sum+=k;')
edit('w/=double(e-b);z/=double(e-b);','w/=sum;z/=sum;')
edit('a+=x.head<2>().dot(y.head<2>()); c+=x.x()*y.y()-x.y()*y.x();','double k=1./(p[i].sigma*p[i].sigma);a+=k*x.head<2>().dot(y.head<2>()); c+=k*(x.x()*y.y()-x.y()*y.x());')
edit('err+=(p[i].e-R*p[i].w-f.trans).head<2>().squaredNorm();','err+=(p[i].e-R*p[i].w-f.trans).head<2>().squaredNorm()/(p[i].sigma*p[i].sigma);')
edit('std::sqrt(err/double(e-b))','std::sqrt(err/sum)')
edit('if(!std::isfinite(m->latitude)||!std::isfinite(m->longitude)||!std::isfinite(m->altitude))return;', '''if(m->status.status<0 || !std::isfinite(m->latitude)||!std::isfinite(m->longitude)||!std::isfinite(m->altitude)||std::abs(m->latitude)>90||std::abs(m->longitude)>180)return;
      Eigen::Matrix3d C;for(int i=0;i<3;i++)for(int j=0;j<3;j++)C(i,j)=m->position_covariance[3*i+j];
      if(m->position_covariance_type==Fix::COVARIANCE_TYPE_UNKNOWN||!C.allFinite()||!C.isApprox(C.transpose()))return;
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(C);
      if(es.info()!=Eigen::Success||es.eigenvalues().minCoeff()<=0)return;''')
edit('bool continuous=ts-last_fix_<=.25 && (enu-last_enu_).norm()<2.;','bool continuous=ts-last_fix_<=2.5;')
edit('pairs_.push_back({g.t,w,g.e});','''Eigen::Matrix3d C;for(int i=0;i<3;i++)for(int j=0;j<3;j++)C(i,j)=g.msg.position_covariance[3*i+j];
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(C.topLeftCorner<2,2>());
        pairs_.push_back({g.t,w,g.e,std::sqrt(es.eigenvalues().maxCoeff())});''')
edit('g.t-pairs_.front().t>60.','g.t-pairs_.front().t>240.')
edit('if(!f.valid||!f1.valid||!f2.valid||f.span<min_span_||f.rmse>max_rmse_','''std::vector<double> sig;V3 low=pairs_.front().e,high=low;
        for(const auto& p:pairs_){sig.push_back(p.sigma);low=low.cwiseMin(p.e);high=high.cwiseMax(p.e);}
        std::sort(sig.begin(),sig.end());double med=sig[sig.size()/2];double span=(high-low).head<2>().norm();
        if(!f.valid||!f1.valid||!f2.valid||f1.span<10.||f2.span<10.||span<min_span_||span<6.*med||f.rmse>2.*med''')
edit('C=E_W_.linear().transpose()*C*E_W_.linear();','''double p=g.msg.latitude*pi/180.,l=g.msg.longitude*pi/180.;Eigen::Matrix3d R;
          R << -sin(l),cos(l),0,-sin(p)*cos(l),-sin(p)*sin(l),cos(p),cos(p)*cos(l),cos(p)*sin(l),sin(p);
          Eigen::Matrix3d Q=geo_.R*R.transpose();C=(Q*C*Q.transpose()).eval();
          C=(E_W_.linear().transpose()*C*E_W_.linear()).eval();''')
edit('obs("GNSS_fixed",10,','obs("GNSS_standalone",1,')
edit('RobustNorm::Huber(gnss_huber_),g.t,10.,z,sigma','RobustNorm::Huber(gnss_huber_),g.t,1.,z,sigma')
p.write_text(s)
print('Generated isolated Mag4D adapter')
