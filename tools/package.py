#!/usr/bin/env python3
"""Create a source/evidence ZIP; exclude SDKs, caches, credentials, vendor documents."""
from pathlib import Path
import hashlib,json,zipfile,sys
ROOT=Path(__file__).resolve().parents[1]
def files():
 out=[]
 for top in ['firmware','web','docs','power','catalog','checks','sources','archive','tools']:
  for p in (ROOT/top).rglob('*'):
   if not p.is_file():continue
   rel=p.relative_to(ROOT)
   if 'node_modules' in rel.parts or '__pycache__' in rel.parts or any(x.startswith('build-') for x in rel.parts[:-1]):continue
   if p.suffix in ['.bin','.elf','.map']:continue
   if top=='sources' and p.suffix not in ['.json','.md','.txt']:continue
   if top=='checks' and p.name in ['browser-executable.txt','build-tools-install.log','web-install.log','idf-environment.log','sdk-export.log']:continue
   if p.parent==ROOT/'firmware' and p.name.startswith('sdkconfig') and p.name not in ['sdkconfig.defaults','sdkconfig.mcpwm.defaults','sdkconfig.ledc.defaults','sdkconfig.oled-study.defaults']:continue
   out.append(p)
 for f in ['README.md','AGENTS.md','.gitignore']:out.append(ROOT/f)
 return sorted(out)
if __name__=='__main__':
 dst=Path(sys.argv[1]) if len(sys.argv)>1 else ROOT.parent/'MicroRobot-6-RevD-S3A-PWM-24V-study.zip'
 with zipfile.ZipFile(dst,'w',zipfile.ZIP_DEFLATED,compresslevel=9) as z:
  for p in files():z.write(p,'MicroRobot-6-RevD-S3A-PWM-24V-study/'+str(p.relative_to(ROOT)))
 print(json.dumps({'path':str(dst),'bytes':dst.stat().st_size,'sha256':hashlib.sha256(dst.read_bytes()).hexdigest(),'files':len(files())},indent=2))
