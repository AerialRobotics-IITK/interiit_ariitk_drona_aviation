from common import *
import json
oi,of,mk,dg,ro,fr,T0=load(); S={}
def save(n): plt.savefig(f'figs/{n}{SUF}.png'); plt.close()
base=oi[oi.ts<20][['x','y']].median(); dev=np.hypot(oi.x-base.x,oi.y-base.y); t_move=oi.ts[np.where(dev>0.03)[0][0]]
of['gap_before']=of.ts.diff().fillna(0); of['seg']=(of.gap_before>0.15).cumsum()
of['t_in_seg']=of.ts-of.groupby('seg').ts.transform('min'); of['t_to_end']=of.groupby('seg').ts.transform('max')-of.ts
for c in 'xyz': of['r'+c]=of[c]-np.interp(of.ts,oi.ts,oi[c])
of['err3']=np.sqrt(of.rx**2+of.ry**2+of.rz**2)
m=of[of.ts>t_move].copy()
fig,ax=plt.subplots(2,3,figsize=(15,8))
bins=[-.01,.05,.1,.2,.3,.5,1,2,5,1000]; g=m.groupby(pd.cut(m.t_to_end,bins),observed=True).err3.agg(['median',lambda s:s.quantile(.9),'count'])
lab=[f'{i.left:g}–{i.right:g}' if i.right<100 else f'>{i.left:g}' for i in g.index]
ax[0,0].plot(lab,g['median']*100,'o-',color=C['filt'],label='median'); ax[0,0].plot(lab,g.iloc[:,1]*100,'o--',color=C['bad'],label='90th pct'); ax[0,0].legend(); ax[0,0].set_xlabel('time before filter STOPS publishing [s]'); ax[0,0].set_ylabel('|filtered − raw| 3D [cm]'); ax[0,0].set_title('Error explodes just before tracking is dropped (coasting)'); ax[0,0].tick_params(axis='x',rotation=40)
g2=m.groupby(pd.cut(m.t_in_seg,bins),observed=True).err3.agg(['median',lambda s:s.quantile(.9),'count'])
ax[0,1].plot(lab,g2['median']*100,'o-',color=C['filt']); ax[0,1].plot(lab,g2.iloc[:,1]*100,'o--',color=C['bad']); ax[0,1].set_xlabel('time since filter RESUMED publishing [s]'); ax[0,1].set_title('…and is large right after (re)initialisation'); ax[0,1].tick_params(axis='x',rotation=40)
seglen=of.groupby('seg').ts.agg(lambda s:s.max()-s.min()); pg=of[of.gap_before>0.15].gap_before
ax[0,2].hist(pg,bins=np.linspace(0,5,60),color=C['bad']); ax[0,2].set_yscale('log'); ax[0,2].set_title(f'odom_filtered silent gaps: {len(pg)} gaps, {pg.sum():.0f} s total ({pg.sum()/ (of.ts.max()-of.ts.min())*100:.1f}% of run)'); ax[0,2].set_xlabel('gap [s]')
ax[1,0].hist(seglen[seglen<30],bins=60,color=C['filt']); ax[1,0].set_yscale('log'); ax[1,0].set_title(f'Length of continuous filtered runs: {len(seglen)} runs, {(seglen<1).sum()} shorter than 1 s'); ax[1,0].set_xlabel('s')
# z bias vs z at slow speeds: filt - raw
slow=m[(m.speed<0.1)]; slow=slow.assign(raw_side=np.nan)
zb=slow.groupby(pd.cut(slow.z,[-.5,.0,.1,.2,.3,.5,.8,1.1,1.5,2.5]),observed=True).rz.agg(['median','count']); xs=[i.mid for i in zb.index]
ax[1,1].plot(xs,zb['median']*1000,'o-',color=C['filt']); ax[1,1].axhline(0,color='k',lw=.6); ax[1,1].set_xlabel('filtered z [m]'); ax[1,1].set_ylabel('median(filtered − raw) z [mm]'); ax[1,1].set_title('Systematic z offset EKF vs raw PnP (speed<0.1 m/s)')
S['z_offset_by_height_mm']={str(k):float(v*1000) for k,v in zb['median'].items()}
# z-velocity spurious: filtered vz when raw z nearly constant
ax[1,2].hist(of.vz,bins=np.linspace(-3,3,200),log=True,color=C['filt'],alpha=.7,label='vz'); ax[1,2].hist(of.vx,bins=np.linspace(-3,3,200),log=True,color=C['raw'],alpha=.5,label='vx'); ax[1,2].legend(); ax[1,2].set_title('Filtered velocity components [m/s]: z velocity has heavier tails'); 
save('15_filter_coasting_availability')
# availability
T=of.ts.max()-of.ts.min(); mv=of[of.ts>t_move]; Tm=mv.ts.max()-mv.ts.min()
gm=of[(of.gap_before>0.15)&(of.ts>t_move)].gap_before
fgm=fr[(fr.ts>t_move)]; 
S['availability']=dict(filtered_silent_s=float(pg.sum()),filtered_silent_pct_total=float(pg.sum()/T*100),filtered_silent_pct_motion=float(gm.sum()/Tm*100),
  raw_frame_miss_pct_total=float(fr.miss.mean()*100),raw_frame_miss_pct_motion=float(fgm.miss.mean()*100),n_filtered_runs=int(len(seglen)),runs_shorter_1s=int((seglen<1).sum()),max_silent_gap_s=float(pg.max()),median_silent_gap_s=float(pg.median()),motion_duration_s=float(Tm))
S['err_3d_motion_cm']=robust(m.err3*100)
S['err_vs_time_to_end']={str(k):float(v) for k,v in g['median'].items()}
S['frac_err_gt_30cm_motion_pct']=float((m.err3>.3).mean()*100); S['frac_err_gt_10cm_motion_pct']=float((m.err3>.1).mean()*100)
S['big_err_gt50cm_in_last_0.3s_before_gap_pct']=float((m[m.err3>.5].t_to_end<.3).mean()*100)
# covariance honesty (reported sigma vs actual error)
mm=m.dropna(subset=['cxx']); sx=np.sqrt(mm.cxx); S['reported_sigma_x_mm_median']=float(sx.median()*1000); S['actual_abs_err_x_mm_median']=float(mm.rx.abs().median()*1000); S['actual_abs_err_x_mm_p95']=float(mm.rx.abs().quantile(.95)*1000)
S['frac_x_err_within_1sigma_pct']=float((mm.rx.abs()<sx).mean()*100); S['frac_x_err_within_3sigma_pct']=float((mm.rx.abs()<3*sx).mean()*100)
sz=np.sqrt(mm.czz); S['frac_z_err_within_3sigma_pct']=float((mm.rz.abs()<3*sz).mean()*100); S['reported_sigma_z_mm_median']=float(sz.median()*1000)
# EKF reject/reinit per motion minute
S['rejects_per_motion_minute']=float(dg.rejected.iloc[-1]/(Tm/60)); S['reinits_per_motion_minute']=float(dg.reinits.iloc[-1]/(Tm/60))
# raw-vs-filtered tracking continuity: raw available when filter silent?
sil=[]; 
for t in of[(of.gap_before>0.15)&(of.ts>t_move)].ts:
    gb=of.ts[of.ts<t].iloc[-1]; n=((oi.ts>gb)&(oi.ts<t)).sum(); sil.append(n)
S['raw_odoms_during_filter_silence']=dict(total=int(sum(sil)),gaps=len(sil),gaps_with_raw_available=int((np.array(sil)>0).sum()))
json.dump(S,open(f'stats/filter_stats{SUF}.json','w'),indent=1,default=float); print(json.dumps(S,indent=1,default=float))
