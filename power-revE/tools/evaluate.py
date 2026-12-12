"""Reproducible preliminary electrical budget, not servo limits or thermal validation."""
from pathlib import Path
import json,csv,hashlib
R=Path(__file__).resolve().parents[1]
vout=5.5;low=21.6;drop=.55;logic_w=3;logic_eta=.85
rows=[]
for mode,amps,eta in [('continuous_assumption',12,.85),('short_time_assumption_duration_UNDEFINED',16,.80)]:
 pout=vout*amps; pbus=pout/eta+logic_w/logic_eta
 rows.append(dict(mode=mode,servo_w=pout,servo_efficiency_assumed=eta,logic_w=logic_w,logic_efficiency_assumed=logic_eta,input_low_v=low,path_drop_assumed_v=drop,input_a=pbus/(low-drop),source_w=low*pbus/(low-drop),converter_loss_w=pout*(1/eta-1)+logic_w*(1/logic_eta-1),input_path_loss_w=drop*pbus/(low-drop)))
shunt=[dict(a=i,legacy_10mohm_drop_v=i*.01,legacy_10mohm_loss_w=i*i*.01,ina226_overrange=i*.01>.08192) for i in [12,16]]
banks=[dict(banks=n,servos_per_bank=12//n,continuous_a=12/n,short_time_a=16/n,decision='NOT ADOPTED: imbalance, minimum limit plus ripple, inductors, OVP/cut and common 5.5 V meter unresolved') for n in [3,4,6]]
# Independent outputs cannot be combined after the converters to feed one
# series meter without parallel-connecting supplies. No such connection made.
assert rows[0]['input_a']>3.8 and rows[1]['input_a']>5.3
assert all(x['ina226_overrange'] for x in shunt)
assert banks[0]['continuous_a']>3 and banks[1]['short_time_a']>=4
res=dict(qualified=False,actual_servo_stall_upper_bound='unknown',short_time_duration_s=None,budget=rows,legacy_shunt=shunt,bank_comparison=banks,external_meter_loop_drop_budget_example_v=.1,external_meter_loop_r_max_ohm=.1/16,
 single_tps5430_example={'vin_max':26.4,'vout':5.5,'inductance_h':15e-6,'frequency_min_hz':400000,'ripple_a':5.5*(1-5.5/26.4)/(15e-6*400000),'limit_min_a':4,'notes':'Example only: 4 A load + half ripple exceeds minimum switch limit; L Isat must cover worst-case limit up to 6 A and temperature, not just nominal current.'},
 mosfet_examples=[{'part':'AO3401A','r_ohm_at_minus4V5':.06,'p_at12A_w':12**2*.06,'p_at16A_w':16**2*.06},{'part':'AO3400A','r_ohm_at4V5':.032,'p_at12A_w':12**2*.032,'p_at16A_w':16**2*.032}],
 thermal_copper_example={'thickness_m':35e-6,'length_m':.05,'width_m':.01,'copper_resistivity_20C_ohm_m':1.724e-8,'one_conductor_r_ohm':1.724e-8*.05/(.01*35e-6),'loop_loss_at16A_w':2*16**2*1.724e-8*.05/(.01*35e-6),'notes':'Illustrative positive AND return, ignores necks/vias/pads/temperature; NOT IPC ampacity or qualified PCB.'})
(R/'checks'/'power-budget.json').write_text(json.dumps(res,ensure_ascii=False,indent=2)+'\n')
# Topological check of official S3A schematic: F1 is a reciprocal PPTC,
# never a diode. A carrier series diode protects the buck, not the USB host.
paths={'carrier_5V':['module_VIN5V'],'module_VIN5V':['USB_VBUS'],'USB_VBUS':['module_VIN5V']}
def reach(a,b,seen=None):
 seen=set() if seen is None else seen
 if a==b:return True
 if a in seen:return False
 seen.add(a);return any(reach(n,b,seen) for n in paths.get(a,[]))
assert reach('carrier_5V','USB_VBUS') and not reach('USB_VBUS','carrier_5V')
(R/'checks'/'usb-path-check.json').write_text(json.dumps({'method':'directed connectivity model, NOT SPICE or measurement','source':'Sch_StampS3_v0.3.3.pdf J2 VBUS-F1-VIN_5V','carrier_diode_blocks_usb_to_buck':True,'carrier_diode_does_not_block_external_to_host':True,'approved_circuit':False},indent=2)+'\n')
parts=[]
for p in sorted((R/'catalog').glob('C*.json')):
 d=json.loads(p.read_text());parts.append({k:d.get(k) for k in ['code','mpn','manufacturer','classification','pcba_type','assembly_type','package','stock','retrieved_utc','url','page_sha256']})
with (R/'catalog'/'official-audit.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=list(parts[0]),lineterminator="\n");w.writeheader();w.writerows(parts)
print(json.dumps({'checks':'budget invariants and USB path model passed','official_parts_verified':len(parts),'input_cont_a':rows[0]['input_a'],'input_short_a':rows[1]['input_a'],'qualified':False},indent=2))
