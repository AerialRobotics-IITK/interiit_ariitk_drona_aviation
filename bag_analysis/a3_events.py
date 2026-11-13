from common import *
import json
oi,of,mk,dg,ro,fr,T0=load(); S={}
def save(n): plt.savefig(f'figs/{n}{SUF}.png'); plt.close()
# ---- circle search on raw xy (resampled 30 Hz), windows of 5 s
tg=np.arange(oi.ts.min(),oi.ts.max(),1/30); X=np.interp(tg,oi.ts,oi.x); Y=np.interp(tg,oi.ts,oi.y); Z=np.interp(tg,oi.ts,oi.z)
okg=np.interp(tg,oi.ts[1:],np.diff(oi.ts))<0.12
def fitc(x,y):
    A=np.c_[2*x,2*y,np.ones_like(x)]; b=x**2+y**2; s=np.linalg.lstsq(A,b,rcond=None)[0]; cx,cy=s[0],s[1]; r=np.sqrt(s[2]+cx**2+cy**2); return cx,cy,r
W=120; cands=[]
for i in range(0,len(tg)-W,15):
    if not okg[i:i+W].all(): continue
    x,y=X[i:i+W],Y[i:i+W]; cx,cy,r=fitc(x,y)
    if not (0.08<r<1.0): continue
    res=np.hypot(x-cx,y-cy)-r; ang=np.unwrap(np.arctan2(y-cy,x-cx)); sweep=abs(ang[-1]-ang[0])
    if sweep>2*np.pi*0.8 and res.std()/r<0.25 and np.ptp(Z[i:i+W])<0.6: cands.append((tg[i],cx,cy,r,res.std(),sweep/(2*np.pi)))
c=pd.DataFrame(cands,columns=['t','cx','cy','r','res_std','turns'])
# merge neighbouring windows
c['grp']=(c.t.diff()>8).cumsum(); circ=c.groupby('grp').agg(t0=('t','min'),t1=('t','max'),cx=('cx','median'),cy=('cy','median'),r=('r','median'),res=('res_std','median'),turns=('turns','max'))
circ['t1']+=4; print(circ.round(2)); circ.to_csv(f'stats/circle_segments{SUF}.csv')
S['n_circle_segments']=len(circ)
# analyse circles: raw vs filtered radius scatter
if len(circ):
    n=min(len(circ),6); fig,ax=plt.subplots(2,n,figsize=(3.2*n,6.6),squeeze=False); rows=[]
    for k,(g,cr) in enumerate(circ.head(n).iterrows()):
        m=(oi.ts>=cr.t0)&(oi.ts<=cr.t1); mf=(of.ts>=cr.t0)&(of.ts<=cr.t1)
        a=ax[0,k]; a.plot(oi.x[m],oi.y[m],'.',ms=2,color=C['raw'],label='raw'); a.plot(of.x[mf],of.y[mf],lw=.7,color=C['filt'],label='filtered'); a.set_aspect('equal'); a.set_title(f't={cr.t0/60:.1f} min, r≈{cr.r:.2f} m',fontsize=8)
        th=np.linspace(0,2*np.pi,100); a.plot(cr.cx+cr.r*np.cos(th),cr.cy+cr.r*np.sin(th),'k--',lw=.6)
        if k==0: a.legend(fontsize=6)
        a=ax[1,k]; a.plot(oi.ts[m]-cr.t0,oi.z[m],'.',ms=2,color=C['raw']); a.plot(of.ts[mf]-cr.t0,of.z[mf],lw=.7,color=C['filt']); a.set_title('z [m]',fontsize=8)
        for nm,d,mm in [('raw',oi,m),('filt',of,mf)]:
            cx,cy,r=fitc(d.x[mm].values,d.y[mm].values); res=np.hypot(d.x[mm]-cx,d.y[mm]-cy)-r
            rows.append(dict(seg=k,t0_min=cr.t0/60,src=nm,radius_m=r,radial_res_std_mm=res.std()*1000,radial_res_MAD_mm=1.4826*np.median(np.abs(res-np.median(res)))*1000,z_std_mm=d.z[mm].std()*1000,n=int(mm.sum())))
    fig.suptitle('Circular-motion segments auto-detected from raw XY (top: XY, bottom: z)'); save('12_circles'); cs=pd.DataFrame(rows); cs.to_csv(f'stats/circle_fit_stats{SUF}.csv',index=False); print(cs.round(3).to_string())
# ---- lift (z step) response
z=pd.Series(np.interp(tg,oi.ts,oi.z)).rolling(15,center=True,min_periods=1).median().values
ev=[]
i=0
while i<len(tg)-90:
    if z[i]<0.25 and z[i+60:i+90].mean()>0.7 and z[i:i+60].max()>0.7:
        ev.append(tg[i]); i+=900
    else: i+=1
print('lift events',[round(e) for e in ev])
fig,ax=plt.subplots(1,min(len(ev),4) or 1,figsize=(15,3.6),squeeze=False)
lags=[]
for k,e in enumerate(ev[:4]):
    a=ax[0,k]; m=(oi.ts>e-2)&(oi.ts<e+6); mf=(of.ts>e-2)&(of.ts<e+6); a.plot(oi.ts[m]-e,oi.z[m],'.',ms=3,color=C['raw'],label='raw'); a.plot(of.ts[mf]-e,of.z[mf],lw=1,color=C['filt'],label='filtered'); a.set_title(f'z step at {e/60:.1f} min'); a.set_xlabel('s')
    if k==0: a.legend()
save('13_z_step_response')
# ---- worst spikes zoom
m=of.ts>370; fe=np.sqrt((of.x-np.interp(of.ts,oi.ts,oi.x))**2+(of.y-np.interp(of.ts,oi.ts,oi.y))**2+(of.z-np.interp(of.ts,oi.ts,oi.z))**2)
idx=fe[m].sort_values(ascending=False).index[:200]; tw=sorted(set(np.round(of.ts[idx]/5)*5))
picks=[]
for t in of.ts[idx]:
    if all(abs(t-p)>10 for p in picks): picks.append(t)
    if len(picks)==3: break
fig,ax=plt.subplots(3,len(picks),figsize=(5.2*len(picks),8),squeeze=False,sharex='col')
for k,t in enumerate(picks):
    for r,c in enumerate('xyz'):
        a=ax[r,k]; mm=(oi.ts>t-2.5)&(oi.ts<t+2.5); mf=(of.ts>t-2.5)&(of.ts<t+2.5)
        a.plot(oi.ts[mm]-t,oi[c][mm],'.-',ms=3,lw=.4,color=C['raw']); a.plot(of.ts[mf]-t,of[c][mf],lw=.9,color=C['filt']); a.set_ylabel(c)
        miss=fr[(fr.ts>t-2.5)&(fr.ts<t+2.5)&fr.miss]; a.plot(miss.ts-t,np.full(len(miss),a.get_ylim()[0]),'|',color=C['bad'],ms=8)
    ax[0,k].set_title(f'worst filter excursion at {t/60:.2f} min (orange ticks = frames with no marker)',fontsize=8); ax[2,k].set_xlabel('s')
save('14_spike_zoom')
json.dump(S,open(f'stats/events{SUF}.json','w'),indent=1)
