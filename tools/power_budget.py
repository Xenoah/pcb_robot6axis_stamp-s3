#!/usr/bin/env python3
"""Engineering estimates only: no servo stall-current or thermal qualification."""
import csv,json,math
from pathlib import Path
root=Path(__file__).resolve().parents[1]
params={'vin_nominal_V':24,'vin_low_V':21.6,'vin_high_V':26.4,'servo_V':5.5,'logic_W':3.0,'input_path_drop_V':0.55,'peak_duration_ms':None,'continuous_A':6.0,'peak_A':8.0,'continuous_efficiency':0.85,'peak_efficiency':0.80,'external_meter_loop_budget_V':0.10,'shunt_ohm':0.010,'copper_thickness_m':35e-6,'rail_width_m':0.008,'rail_length_m':0.050}
rows=[]
for name,I,eff in [('continuous_target',6,.85),('short_target_duration_unqualified',8,.8)]:
 output=params['servo_V']*I;pre_or=(output+params['logic_W'])/eff
 input_i=pre_or/(params['vin_low_V']-params['input_path_drop_V'])
 rows.append({'scenario':name,'servo_A':I,'servo_W':output,'efficiency_assumed':eff,'servo_converter_loss_W':output*(1/eff-1),'logic_converter_loss_W':params['logic_W']*(1/eff-1),'input_A_at_low_line':input_i,'input_path_loss_W':input_i*params['input_path_drop_V'],'total_input_W_at_low_line':input_i*params['vin_low_V'],'shunt_loss_W':I*I*params['shunt_ohm'],'shunt_drop_V':I*params['shunt_ohm'],'external_meter_loop_max_ohm':params['external_meter_loop_budget_V']/I})
Lmin=15e-6*.8;fsmin=400e3;D=params['servo_V']/params['vin_high_V'];ripple=params['servo_V']*(1-D)/(Lmin*fsmin)
extra={'three_independent_buck_option':{'total_current_is_not_shared_rail_rating':True,'continuous_per_bank_A':2,'balanced_peak_per_bank_A':8/3,'L_nom_uH':15,'L_min_uH':12,'fs_min_Hz':fsmin,'ripple_pp_A':ripple,'peak_inductor_current_at_balanced_peak_A':8/3+ripple/2,'TPS5430_internal_peak_limit_range_A':[4,6],'require_Isat_margin_above_fault_peak_A':6,'feedback_10k_35k1_nominal_V':1.221*(1+35.1/10),'output_voltage_corner_1percent_resistors_V':[1.196*(1+35.1*.99/(10*1.01)),1.245*(1+35.1*1.01/(10*.99))]},'rail_dc_example':{'one_rail_ohm_at20C':1.72e-8*params['rail_length_m']/(params['rail_width_m']*params['copper_thickness_m']),'not_ampacity_or_thermal_validation':True},'transient_example':{'step_A':2,'response_s':.0005,'allowed_droop_V':.2,'ideal_C_F':2*.0005/.2,'excludes_ESR_and_control_stability':True}}
assert rows[1]['input_A_at_low_line']>rows[0]['input_A_at_low_line']
assert extra['three_independent_buck_option']['peak_inductor_current_at_balanced_peak_A']<4
(root/'power').mkdir(exist_ok=True)
(root/'power/budget.json').write_text(json.dumps({'assumptions':params,'results':rows,'estimates':extra},indent=2)+'\n')
with (root/'power/budget.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
print(json.dumps({'results':rows,'estimates':extra},indent=2))
