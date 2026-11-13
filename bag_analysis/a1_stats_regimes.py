from common import *
oi,of,mk,dg,ro,fr,T0=load()
# regimes: initial rest period = before first motion
base=oi[oi.ts<20][['x','y']].median(); dev=np.hypot(oi.x-base.x,oi.y-base.y); t_move=oi.ts[np.where(dev>0.03)[0][0]]
print('first motion at',t_move)
# stationary windows in raw: rolling 3 s displacement small
oi['spd_f']=np.interp(oi.ts,of.ts,of.speed)
rest=oi[oi.ts<t_move-5]
print('rest n',len(rest))
rows=[]
for nm,d in [('odom_in (rest)',rest)]:
    for c in ['x','y','z','yaw']:
        r=robust(d[c]); r['signal']=f'{nm}.{c}'; rows.append(r)
frest=of[of.ts<t_move-5]
for c in ['x','y','z','yaw']:
    r=robust(frest[c]); r['signal']=f'odom_filtered (rest).{c}'; rows.append(r)
# all-run distributions
for c in ['x','y','z','yaw']:
    r=robust(oi[c]); r['signal']=f'odom_in (all).{c}'; rows.append(r)
    r=robust(of[c]); r['signal']=f'odom_filtered (all).{c}'; rows.append(r)
for c in ['vx','vy','vz','speed']:
    r=robust(of[c]); r['signal']=f'odom_filtered (all).{c}'; rows.append(r)
st=pd.DataFrame(rows).set_index('signal'); st.to_csv(f'stats/descriptive_stats{SUF}.csv'); print(st[['n','mean','median','std','variance','MAD','robust_sigma','IQR','kurtosis']].round(5).to_string())
