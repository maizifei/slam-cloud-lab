"""Dataset-agnostic, fail-closed gate for the experimental ROS pose route.

Only a diagnostic fixed-noise candidate; no statistical covariance claim and no
HF delivery. The caller supplies the trusted sensor clock and observed local
state stamp. Approval is a separate event at/after startup completion.
"""
import math,re

def require(ok,msg):
    if not ok: raise ValueError(msg)

def stamp(s):
    require(type(s) is str and re.fullmatch(r'[1-9][0-9]{0,18}',s) is not None,'invalid_stamp')
    n=int(s);require(n//10**9<=2147483647,'ros_time_range');return n

def sha(s):
    return type(s) is str and re.fullmatch(r'[0-9a-f]{64}',s) is not None

def covariance(policy):
    require(policy['id']=='fixed-conservative-smoke-v1' and policy['mode']=='diagnostic_only','policy_not_enabled')
    a=policy['position_sigma_m'];b=policy['rotation_sigma_deg']
    require(len(a)==len(b)==3 and all(type(x) in (int,float) and math.isfinite(x) and x>0 for x in a+b),'bad_sigma')
    require(all(x>=.5 for x in a) and all(x>=10 for x in b),'smoke_floor')
    # ROS REP-103 order xyz, fixed-axis rx ry rz; variance, not sigma.
    var=[x*x for x in a]+[math.radians(x)**2 for x in b]
    require(all(math.isfinite(x) and x>0 for x in var),'invalid_variance')
    return [var[i//6] if i%7==0 else 0. for i in range(36)]

class Gate:
    def __init__(self,config,*,enable_diagnostic=False):
        self.c=config;self.enabled=enable_diagnostic
        self.approved_at=None;self.last=0
        require(config['gnss_enabled'] is False and config['promotion'] is False,'profile_not_isolated')
        self.cov=covariance(config['policy'])
        require(type(config['policy']['max_age_ns']) is int and 0<config['policy']['max_age_ns']<=250000000,'bad_age')
    def approve(self,receipt,now_ns,input_end_ns):
        require(self.approved_at is None,'duplicate_approval')
        require(receipt['approved'] is True and receipt['approved_seed_sha256']==self.c['startup_seed_sha256'] and receipt['promotion'] is False,'unapproved_seed')
        require(type(now_ns) is int and now_ns>=input_end_ns>0,'future_approval')
        self.approved_at=now_ns
    def process(self,r,now_ns,state_stamp_ns):
        """Return only an audit status on all rejection paths."""
        try:
            require(isinstance(r,dict),'invalid_record')
            n=stamp(r['stamp_ns'])
            for k,val in [('schema_version','map-observation-v0.1-offline'),('parent_frame',self.c['parent_frame']),('child_frame',self.c['child_frame']),('clock_domain',self.c['clock_domain']),('map_id',self.c['map_id']),('map_sha256',self.c['map_sha256']),('covariance_status','unqualified')]:
                require(r[k]==val,'wrong_'+k)
            require(r['fusion_eligible'] is False and type(r['observation_valid']) is bool,'input_not_offline')
            require(type(now_ns) is int and type(state_stamp_ns) is int and state_stamp_ns==n,'state_stamp_mismatch')
            require(0<=now_ns-n<=self.c['policy']['max_age_ns'],'stale_or_future')
            require(n>self.last,'duplicate_or_reordered')
            m=r['measurement'];h=r['source_cloud_sha256']
            if r['observation_valid']:
                require(r['reason']=='accepted' and sha(h) and isinstance(m,dict) and m['covariance_6x6'] is None,'invalid_candidate')
                a=m['position_m'];q=m['orientation_xyzw']
                require(len(a)==3 and len(q)==4 and all(type(x) in (float,int) and math.isfinite(x) for x in a+q) and abs(math.sqrt(sum(x*x for x in q))-1)<.002,'invalid_pose')
            else:
                require(m is None and r['reason']!='accepted' and (h is None or sha(h)),'rejected_pose')
            self.last=n
            require(self.enabled,'diagnostic_disabled')
            require(self.approved_at is not None and n>self.approved_at,'startup_withheld')
            require(r['observation_valid'],'matcher_rejected')
            return dict(reason='diagnostic_pose',stamp_ns=str(n),source_cloud_sha256=h,pose=dict(position_m=a,orientation_xyzw=q,covariance_6x6=self.cov),hf_eligible=False)
        except (ValueError,KeyError,TypeError,OverflowError) as e:
            return dict(reason=str(e),stamp_ns=r.get('stamp_ns') if isinstance(r,dict) else None,pose=None,hf_eligible=False)
