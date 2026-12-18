"""Compile local private upper-body GLBs into a build-only guide. No shipping slot changes."""
import json, hashlib, sys
from pathlib import Path
source=Path(sys.argv[1]).resolve()
sys.path.insert(0,str(source))
from build_wall import Rig, np
out=Path(__file__).resolve().parents[2]/'build/wall/PrivateWallData.h'
out.parent.mkdir(exist_ok=True,parents=True)
tracks=['Clavicle','Biceps','Forearm','Wrist','Biceps_Twist','Biceps_Twist1','Wrist_Twist','Wrist_Twist1','Wrist_Twist2']
tracks += [n+suffix for n in ['Index','Middle','Ring','Pinky','Thumb'] for suffix in ['','1','2']]
bones=[s+'_'+b for s in 'LR' for b in tracks]
cases=json.loads((source/'result.json').read_text())['cases']
assert [c['name'] for c in cases]==['Run_L','Run_R','Sprint_L','Sprint_R']
with out.open('w') as f:
 print('#pragma once\nnamespace WallData {',file=f)
 print('inline constexpr const char* names[]={'+','.join('"'+b.lower()+'"' for b in bones)+'};',file=f)
 print('inline constexpr short keys[4][9][48][4]={',file=f)
 for c in cases:
  file=source/c['arms'];assert hashlib.sha256(file.read_bytes()).hexdigest()==c['armsSha']
  rig=Rig(file)
  print('{',file=f)
  for t in np.linspace(c['start']+4,c['plant']+4,9).round().astype(int):
   values=[np.rint(32767*rig.ls[b,'rotation'][t]).astype(int) for b in bones]
   print('{'+','.join('{'+','.join(map(str,v))+'}' for v in values)+'},',file=f)
  print('},',file=f)
 print('};\n}',file=f)
print(out)
