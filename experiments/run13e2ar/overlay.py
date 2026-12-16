"""Opt-in sensor timestamp delay for existing adapter queue, no estimator code or gate changes."""
from pathlib import Path
p=Path('scripts/render_params.py')
s=p.read_text()
marker="Path(sys.argv[2]).write_text("
assert s.count(marker)==1
p.write_text(s.replace(marker,"# E2A-R: same delay for all four conditions; original observation stamps preserved.\nparams['adapter']['factor_delay_s']=0.080\n"+marker))
