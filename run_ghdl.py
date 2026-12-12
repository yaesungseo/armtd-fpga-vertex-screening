from pathlib import Path
import subprocess
import sys

root=Path(__file__).resolve().parent
(root/'build').mkdir(exist_ok=True); (root/'results').mkdir(exist_ok=True)
ghdl=sys.argv[1] if len(sys.argv)>1 else 'ghdl'
steps=[
 [sys.executable,'reference.py'],[ghdl,'--version'],
 [ghdl,'-a','--std=08','--workdir=build','rtl/vertex_types.vhd','rtl/vertex_screen.vhd','tb/tb_vertex_screen.vhd'],
 [ghdl,'-e','--std=08','--workdir=build','tb_vertex_screen'],
 [ghdl,'-r','--std=08','--workdir=build','tb_vertex_screen','--assert-level=error'],
]
with (root/'results'/'ghdl.log').open('w') as log:
 for c in steps:
  p=subprocess.run(c,cwd=root,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
  print(p.stdout,end=''); log.write(' '.join(c)+'\n'+p.stdout+'\n'); log.flush()
  if p.returncode: raise SystemExit(p.returncode)
