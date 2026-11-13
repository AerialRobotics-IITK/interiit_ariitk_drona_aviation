import json,sys,pandas as pd
r=json.load(open(sys.argv[1]))
d=pd.DataFrame([dict(**x['kw'],av=x['avail_pct'],xy50=x['pred_xy_mm_med_move'],xy90=x['pred_xy_mm_p90_move'],xy99=x['pred_xy_mm_p99_move'],z90=x['pred_z_mm_p90_move'],circ=x['circle_radial_std_mm_mean'],reinit=x['reinit']) for x in r])
pd.set_option('display.width',200)
print(d.sort_values('xy90').head(int(sys.argv[2]) if len(sys.argv)>2 else 20).round(1).to_string())
