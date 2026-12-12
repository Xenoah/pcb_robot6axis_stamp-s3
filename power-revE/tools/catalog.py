"""GET-only public JLCPCB detail audit. Never submits a design, BOM or cart action."""
from pathlib import Path
from html.parser import HTMLParser
import urllib.request,concurrent.futures,json,re,hashlib,sys
from datetime import datetime,timezone
R=Path(__file__).resolve().parents[1]
class Text(HTMLParser):
 def __init__(self):super().__init__();self.skip=0;self.out=[]
 def handle_starttag(self,t,a):
  if t in ('script','style'):self.skip+=1
 def handle_endtag(self,t):
  if t in ('script','style'):self.skip-=1
 def handle_data(self,d):
  if not self.skip and d.strip():self.out.append(d.strip())
def fetch(code):
 assert re.fullmatch(r'C\d+',code)
 url='https://jlcpcb.com/partdetail/'+code;timestamp=datetime.now(timezone.utc).isoformat()
 try:
  raw=urllib.request.urlopen(url,timeout=35).read();s=raw.decode();p=Text();p.feed(s);text=' '.join(p.out);merged={}
  for m in re.finditer(r'self\.__next_f\.push\((\[.*?\])\)</script>',s,re.S):
   try:a=json.loads(m[1])
   except Exception:continue
   if len(a)<2 or not isinstance(a[1],str):continue
   for start in re.finditer(r'"componentInfo":',a[1]):
    try:obj,_=json.JSONDecoder().raw_decode(a[1][start.end():])
    except Exception:continue
    if isinstance(obj,dict) and obj.get('componentCode')==code:
     merged.update({k:v for k,v in obj.items() if v is not None and not (isinstance(v,str) and v.startswith('$')) and not isinstance(v,(list,dict))})
  def between(start,end):
   m=re.search(re.escape(start)+r'\s+(.*?)\s+'+re.escape(end),text);return m[1] if m else None
  lib=merged.get('componentLibraryType');preferred=merged.get('preferredComponentFlag') is True or ('Promotional Extended Parts' in text)
  category='Basic' if lib=='base' else ('Promotional/Preferred Extended' if lib=='expand' and preferred else ('Extended' if lib=='expand' else 'unconfirmed'))
  out=dict(code=code,url=url,retrieved_utc=timestamp,status='verified' if merged.get('componentModelEn') else 'unconfirmed',mpn=merged.get('componentModelEn'),manufacturer=merged.get('componentBrandEn'),package=merged.get('componentSpecificationEn'),description=merged.get('describe'),classification=category,pcba_type=between('PCBA Type','MSL Level') or between('PCBA Type','Note:'),assembly_type=between('Assembly Type','PCBA Type'),stock=merged.get('overseasStockCount'),stock_field='overseasStockCount' if 'overseasStockCount' in merged else 'not retrieved',available_order_qty=merged.get('canPresaleNumber'),datasheet_url=merged.get('dataManualUrl'),official_datasheet_url=merged.get('dataManualOfficialLink'),raw_fields=merged,page_sha256=hashlib.sha256(raw).hexdigest())
  if out['pcba_type'] and len(out['pcba_type'])>120:out['pcba_type']=between('PCBA Type','Note:')
 except Exception as e:out=dict(code=code,url=url,retrieved_utc=timestamp,status='unconfirmed',error=str(e),classification='unconfirmed',stock=None)
 (R/'catalog'/f'{code}.json').write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n')
 return {k:out.get(k) for k in ['code','mpn','classification','pcba_type','assembly_type','stock','description','error']}
if __name__=='__main__':
 with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
  for r in pool.map(fetch,sys.argv[1:]):print(json.dumps(r,ensure_ascii=False),flush=True)
