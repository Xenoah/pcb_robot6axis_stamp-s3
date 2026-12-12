#!/usr/bin/env python3
"""Rev E source/review ZIP; never exports unqualified fabrication data."""
from pathlib import Path
import importlib.util,json,hashlib,zipfile,sys
ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('prior',ROOT/'tools/package.py');prior=importlib.util.module_from_spec(spec);spec.loader.exec_module(prior)
def files():
 out=set(prior.files())
 for top in ['firmware12','web12','checks12','power-revE']:
  for p in (ROOT/top).rglob('*'):
   if not p.is_file():continue
   rel=p.relative_to(ROOT)
   if any(x in ['node_modules','__pycache__','host-bin'] or x.startswith('build-') for x in rel.parts[:-1]):continue
   if p.suffix in ['.bin','.elf','.map','.pdf'] or '.local.' in p.name:continue
   if top=='power-revE' and 'sources' in rel.parts and p.suffix!='.json':continue
   if p.name in ['secondary-seeds.csv','secondary-candidates.json','sdk-export.log','web-install.log']:continue
   if p.parent==ROOT/'firmware12' and p.name.startswith('sdkconfig') and p.name not in ['sdkconfig.defaults','sdkconfig.mcpwm.defaults']:continue
   out.add(p)
 return sorted(out)
if __name__=='__main__':
 dst=Path(sys.argv[1]) if len(sys.argv)>1 else ROOT.parent/'MicroRobot-6-RevE-12port-Basic-power-study.zip'
 with zipfile.ZipFile(dst,'w',zipfile.ZIP_DEFLATED,compresslevel=9) as z:
  for p in files():z.write(p,'MicroRobot-6-RevE-12port-Basic-power-study/'+str(p.relative_to(ROOT)))
 print(json.dumps({'path':str(dst),'bytes':dst.stat().st_size,'sha256':hashlib.sha256(dst.read_bytes()).hexdigest(),'files':len(files())},indent=2))
