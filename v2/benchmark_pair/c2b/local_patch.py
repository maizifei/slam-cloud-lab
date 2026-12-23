"""Only widen the diagnostic transport finish gate for zero-GNSS input; no estimator changes."""
import pathlib,hashlib,sys
p=pathlib.Path(sys.argv[1]);s=p.read_text()
def once(a,b):
    global s
    if s.count(a)!=1:raise ValueError('frozen consumer anchor changed '+a[:60])
    s=s.replace(a,b,1)
once('check(lock_.at("gnss_enabled")==true&&lock_.at("map_enabled")==Json(arm!="gnss")&&lock_.at("promotion")==false,"isolated config");','check(lock_.at("gnss_enabled").is_boolean()&&lock_.at("map_enabled")==Json(arm!="gnss")&&lock_.at("promotion")==false&&(lock_.at("gnss_enabled")==true||arm=="gnss"),"isolated config");')
once('&&registered_&&ng_>0&&(arm_!="gnss"||nm_==0)','&&(lock_.at("gnss_enabled")==true?(registered_&&ng_>0):(!registered_&&ng_==0&&nfix_==0))&&(arm_!="gnss"||nm_==0)')
once('    register_sub_=create_subscription<Msg>(prefix+"/seed",q,[this](Msg::ConstSharedPtr m){onRegister(*m);});\n    fix_sub_=create_subscription<Msg>(prefix+"/gnss_enu",q,[this](Msg::ConstSharedPtr m){onFix(*m);});','    if(lock_.at("gnss_enabled")==true){\n      register_sub_=create_subscription<Msg>(prefix+"/seed",q,[this](Msg::ConstSharedPtr m){onRegister(*m);});\n      fix_sub_=create_subscription<Msg>(prefix+"/gnss_enu",q,[this](Msg::ConstSharedPtr m){onFix(*m);});\n    }')
p.write_text(s)
