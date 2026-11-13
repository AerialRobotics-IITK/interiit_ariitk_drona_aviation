import os
import pandas as pd,numpy as np,matplotlib
SUF=os.environ.get('FILT_SUFFIX','')   # '_cv' = new constant-velocity filter (csv/odom_filtered_cv.csv, csv/ekf_diag_cv.csv): outputs get this suffix
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams.update({'figure.dpi':110,'savefig.dpi':130,'axes.grid':True,'grid.alpha':.25,'axes.spines.top':False,'axes.spines.right':False,
  'font.size':9,'axes.titlesize':10,'figure.constrained_layout.use':True})
C=dict(raw='#c0504d',filt='#1f6fb4',ok='#2a9d6f',bad='#d9822b',gray='#777777')
F=1360.887
def load():
    oi=pd.read_csv('csv/odom_in.csv'); of=pd.read_csv(f'csv/odom_filtered{SUF}.csv'); mk=pd.read_csv('csv/markers.csv')
    dg=pd.read_csv(f'csv/ekf_diag{SUF}.csv'); ro=pd.read_csv('csv/rosout.csv')
    oi=oi.dropna().sort_values('t').drop_duplicates('t').reset_index(drop=True)
    of=of.sort_values('t').reset_index(drop=True)
    T0=oi.bag_t.min()
    oi['ts']=oi.t-T0; of['ts']=of.t-T0; oi['tb']=oi.bag_t-T0; of['tb']=of.bag_t-T0
    mk['ts']=mk.stamp-T0; mk['tb']=mk.bag_t-T0; dg['tb']=dg.bag_t-T0; ro['tb']=ro.bag_t-T0
    for d in (oi,of):
        d['yaw']=np.degrees(2*np.arctan2(d.qz,d.qw)); d['yaw']=(d.yaw+180)%360-180
        d['speed']=np.hypot(d.vx,d.vy)
    mk['side']=np.mean([np.hypot(mk[f'u{(i+1)%4}']-mk[f'u{i}'],mk[f'v{(i+1)%4}']-mk[f'v{i}']) for i in range(4)],axis=0)
    mk['uc']=mk[[f'u{i}' for i in range(4)]].mean(axis=1); mk['vc']=mk[[f'v{i}' for i in range(4)]].mean(axis=1)
    fr=mk.groupby('stamp').agg(n=('n_markers','first'),tb=('tb','first'),ts=('ts','first')).reset_index()
    fr['miss']=fr.n==0
    for c in 'xyz': fr['f'+c]=np.interp(fr.ts,of.ts,of[c])
    fr['fs']=np.interp(fr.ts,of.ts,of.speed); fr['r']=np.hypot(fr.fx,fr.fy)
    return oi,of,mk,dg,ro,fr,T0
def robust(a):
    a=np.asarray(a,float); a=a[np.isfinite(a)]
    med=np.median(a); mad=np.median(np.abs(a-med))
    from scipy import stats
    return dict(n=len(a),mean=a.mean(),median=med,std=a.std(ddof=1),variance=a.var(ddof=1),MAD=mad,robust_sigma=1.4826*mad,
      IQR=np.subtract(*np.percentile(a,[75,25])),min=a.min(),p1=np.percentile(a,1),p5=np.percentile(a,5),p95=np.percentile(a,95),p99=np.percentile(a,99),max=a.max(),
      RMS=np.sqrt(np.mean(a**2)),skew=stats.skew(a),kurtosis=stats.kurtosis(a))
