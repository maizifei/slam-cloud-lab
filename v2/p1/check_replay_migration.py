"""Independently derive replay-stage SHA from exact frozen script adapter sections."""
import ast,sys,shutil
from pathlib import Path
from install_gate import install
def derive(src,folder,kind):
    folder.mkdir(parents=True,exist_ok=True)
    # Raw source and post-rate source input taken directly from frozen checkout.
    for name in ('estimator.cpp','gnss_quality.h'):shutil.copyfile(src/name,folder/name)
    frozen=Path(sys.argv[1])
    script=(frozen/'experiments/run13e2cr2r2/patch_startup.py').read_text()
    tree=ast.parse(script)
    fn=[n for n in tree.body if isinstance(n,ast.FunctionDef)]
    def assign(name):return next(i for i,n in enumerate(tree.body) if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id==name for t in n.targets))
    a,b=assign('adapter'),assign('replay')
    p=folder/'estimator.cpp'
    exec(compile(ast.Module(body=fn+tree.body[a+1:b],type_ignores=[]),'frozen-startup','exec'),{'Path':Path,'adapter':p})
    script=(frozen/'experiments/run13e2d/patch_gravity_aligned_walk.py').read_text()
    tree=ast.parse(script)
    a=next(i for i,n in enumerate(tree.body) if isinstance(n,ast.Assign) and ast.get_source_segment(script,n).startswith("p=Path('adapter/"))
    exec(compile(ast.Module(body=[n for n in tree.body if isinstance(n,ast.FunctionDef)]+tree.body[a+1:],type_ignores=[]),'frozen-gravity','exec'),{'Path':Path,'p':p})
    install(folder,kind,folder/'evidence',stage='replay')
derive(Path(sys.argv[2]),Path(sys.argv[4])/'native','native')
derive(Path(sys.argv[3]),Path(sys.argv[4])/'msn','run13')
