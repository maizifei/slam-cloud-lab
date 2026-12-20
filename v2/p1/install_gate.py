#!/usr/bin/env python3
"""Install a versioned common gate into an already-generated, isolated adapter."""
import argparse
import difflib
import hashlib
import json
from pathlib import Path

EXPECTED = {
    "native": "50e97ae70fb6c2ca0bd49ffb6c9d2b9137c544465d7237d517a1ac1ab07fd60e",
    "run13": "cd3ec1ea54cf8f5cc04e6d00e358c2950b8c38f0c64c949079b7fced1a48970c",
    "i2nav": "c1a169494aef1db5c6fb61cf63e86e5c7b064d9c1246ffeb501c9c12fe2d62e0",
}
ESTIMATOR = {
    "native": "cfd3ca66f2330866de47ffc141c1c666e992c0848434a152c49c6c5cf9cd8905",
    "run13": "0e60867053b189bf08adf284af6cb89b9b2995c3e511809312332ac05ba64ccc",
    "i2nav": "852044e01ab1a086fd43576401be59dfedcaf02cc1b4aa7033de1da39b8fcc18",
}

REPLAY_ESTIMATOR = {
    "native": "ccc852500ce403b4a6175047373bd455295184853e08258b34e83a6f34f829f7",
    "run13": "57aea46fbbf948be134b261f82b039298355237645d1c32d027da09ebd4cd414",
    "i2nav": ESTIMATOR["i2nav"],
}

def digest(s):
    return hashlib.sha256(s.encode()).hexdigest()

def replace(s, a, b):
    if s.count(a) != 1:
        raise ValueError(f"expected exactly one adapter anchor: {a!r}, got {s.count(a)}")
    return s.replace(a,b)

def install(root, kind, evidence, stage="generated"):
    header = root/'gnss_quality.h'
    estimator = root/'estimator.cpp'
    old_header, old_cpp = header.read_text(), estimator.read_text()
    expected_cpp=(ESTIMATOR if stage=="generated" else REPLAY_ESTIMATOR)[kind]
    if digest(old_header) != EXPECTED[kind] or digest(old_cpp) != expected_cpp:
        raise ValueError(f"unexpected legacy source {kind}/{stage}: header {digest(old_header)} (expected {EXPECTED[kind]}); estimator {digest(old_cpp)} (expected {expected_cpp})")
    shared = (Path(__file__).resolve().parents[1]/'algorithm'/'gnss_quality.h').read_text()
    token = '    const auto quality_mode=declare_parameter("adapter.gnss_quality_mode",std::string("off"));'
    if kind == 'run13':
        edited = replace(old_cpp, '      quality_.max_gap=1.5;quality_.max_step=1.5;quality_.recovery_samples=3;quality_.recovery_window=2.0;', '      // GNSS Gate rate profile is set below; Hold/continuity remain local.')
        edited = replace(edited, token, '    quality_.profile=rtk_quality::selectProfile(declare_parameter("adapter.gnss_gate_profile",std::string("compat")),gnss_rate_,gnss_rate_==10.?rtk_quality::Profile::Native10Hz:rtk_quality::Profile::Msn1HzLegacy);\n'+token)
    elif kind == 'native':
        edited = replace(old_cpp, token, '    quality_.profile=rtk_quality::selectProfile(declare_parameter("adapter.gnss_gate_profile",std::string("native_10hz")),10.,rtk_quality::Profile::Native10Hz);\n'+token)
    else:
        edited = replace(old_cpp,'    quality_.nominal_period=1.0;', '    quality_.profile=rtk_quality::selectProfile(declare_parameter("adapter.gnss_gate_profile",std::string("compat")),1.,rtk_quality::Profile::I2nav1HzLegacy);')
    edited = replace(edited, '''        if(q.accept){
          sigma*=q.scale;
          if(std::string(q.reason)=="soft_recovery") sigma=sigma.cwiseMax(V3::Constant((z-w).norm()/3.));
        }''','        sigma=rtk_quality::effectiveSigma(sigma,q,(z-w).norm());')
    # Keep all non-gate code intact, including rate-specific continuity/Hold.
    evidence.mkdir(parents=True,exist_ok=True)
    (evidence/'gate-migration.patch').write_text(''.join(difflib.unified_diff(old_cpp.splitlines(True),edited.splitlines(True),fromfile='legacy/estimator.cpp',tofile='shared/estimator.cpp'))+
                    ''.join(difflib.unified_diff(old_header.splitlines(True),shared.splitlines(True),fromfile='legacy/gnss_quality.h',tofile='shared/gnss_quality.h')))
    (evidence/'gate-migration.json').write_text(json.dumps({'adapter':kind,'stage':stage,'legacy_header_sha256':digest(old_header),'shared_header_sha256':digest(shared),'legacy_estimator_sha256':digest(old_cpp),'overlay_estimator_sha256':digest(edited),'default':'compat','opt_in':'shared_1hz (1 Hz only)'},indent=2)+'\n')
    header.write_text(shared)
    estimator.write_text(edited)
    print("Installed shared GNSS Gate compatibility overlay:",kind)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--adapter',choices=EXPECTED,required=True)
    p.add_argument('--src',type=Path,required=True)
    p.add_argument('--evidence',type=Path,required=True)
    p.add_argument('--stage',choices=('generated','replay'),default='generated')
    a=p.parse_args()
    install(a.src,a.adapter,a.evidence,a.stage)
