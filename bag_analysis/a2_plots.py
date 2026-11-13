from common import *
from scipy import stats
oi,of,mk,dg,ro,fr,T0=load()
base=oi[oi.ts<20][['x','y']].median(); dev=np.hypot(oi.x-base.x,oi.y-base.y); t_move=oi.ts[np.where(dev>0.03)[0][0]]
S={}
def save(n): plt.savefig(f'figs/{n}{SUF}.png'); plt.close()

# ---- 01 overview
fig,ax=plt.subplots(5,1,figsize=(15,12),sharex=True)
for i,c in enumerate('xyz'):
    ax[i].plot(oi.ts/60,oi[c],'.',ms=1,color=C['raw'],label='odom_in (raw PnP)'); ax[i].plot(of.ts/60,of[c],lw=.5,color=C['filt'],label='odom_filtered'); ax[i].set_ylabel(c+' [m]')
ax[2].axhline(0,color='k',lw=.6)
ax[0].legend(loc='upper right',markerscale=8); ax[0].set_title('Raw vs EKF-filtered position over the whole recording (marker on the floor at start, then hand-moved)')
ax[3].plot(of.ts/60,of.speed,lw=.4,color=C['filt']); ax[3].set_ylabel('filtered speed [m/s]'); ax[3].set_ylim(0,5)
miss=fr[fr.miss]; ax[4].plot(miss.ts/60,np.ones(len(miss)),'|',color=C['bad'],ms=14,alpha=.4); ax[4].set_yticks([]); ax[4].set_ylabel('frames w/o marker'); ax[4].set_xlabel('time [min]')
for t in ro[ro.msg.str.contains('lost')].tb: ax[4].axvline(t/60,color='k',lw=.3,alpha=.3)
save('01_overview_timeseries')

# ---- 02 trajectory grid (60 s windows)
nwin=int(np.ceil(oi.ts.max()/60)); cols=9; rows=int(np.ceil(nwin/cols))
fig,axs=plt.subplots(rows,cols,figsize=(2.2*cols,2.3*rows),sharex=True,sharey=True)
for k,a in enumerate(axs.flat):
    if k>=nwin: a.axis('off'); continue
    d=of[(of.ts>=k*60)&(of.ts<(k+1)*60)]
    sc=a.scatter(d.x,d.y,c=d.z,s=.4,cmap='viridis',vmin=0,vmax=1.3); a.set_title(f'min {k}',fontsize=8); a.set_aspect('equal'); a.set_xlim(-1.4,1.4); a.set_ylim(-1.1,1.4)
    a.add_patch(plt.Rectangle((-1.5,-1.5),3,3,fill=False,ec='#e0b000',lw=.8)); a.tick_params(labelsize=6)
fig.suptitle('Filtered XY path per minute (colour = z [m]); yellow = 3x3 m room outline (partly out of view)')
save('02_trajectory_per_minute')

# ---- 03 3D + heatmap
fig=plt.figure(figsize=(14,6)); a=fig.add_subplot(121,projection='3d'); a.plot(oi.x[::3],oi.y[::3],oi.z[::3],lw=.3,color=C['raw']); a.set_xlabel('x');a.set_ylabel('y');a.set_zlabel('z'); a.set_title('Raw 3D path (z up, camera at z=3 m)')
a=fig.add_subplot(122); h=a.hist2d(oi.x,oi.y,bins=80,range=[[-1.3,1.3],[-1.1,1.3]],norm=matplotlib.colors.LogNorm(),cmap='magma'); plt.colorbar(h[3],ax=a,label='raw samples'); a.set_aspect('equal'); a.set_title('Where the marker spent time (raw)'); a.set_xlabel('x');a.set_ylabel('y')
save('03_path_3d_heatmap')

# ---- 04 timing
fig,ax=plt.subplots(2,3,figsize=(15,7))
fdt=np.diff(fr.ts)*1000; ax[0,0].hist(fdt,bins=np.linspace(0,120,121),color=C['raw']); ax[0,0].set_yscale('log'); ax[0,0].set_title(f'Camera frame interval (median {np.median(fdt):.1f} ms, mean {fdt.mean():.1f} ms)'); ax[0,0].set_xlabel('ms')
ax[0,0].axvline(33.3,color='k',ls='--',lw=.8); 
oidt=np.diff(oi.ts)*1000; ax[0,1].hist(oidt,bins=np.linspace(0,300,150),color=C['raw']); ax[0,1].set_yscale('log'); ax[0,1].set_title('odom_in interval'); ax[0,1].set_xlabel('ms')
ofdt=np.diff(of.ts)*1000; ax[0,2].hist(ofdt,bins=np.linspace(0,60,120),color=C['filt']); ax[0,2].set_yscale('log'); ax[0,2].set_title('odom_filtered interval (100 Hz nominal)'); ax[0,2].set_xlabel('ms')
lat=(oi.tb-oi.ts)*1000; ax[1,0].hist(lat,bins=100,color=C['raw']); ax[1,0].set_title(f'odom_in latency: arrival − capture stamp (median {lat.median():.0f} ms)'); ax[1,0].set_xlabel('ms')
fp=ro[ro.node=='camera1'].msg.str.extract(r'([\d.]+) fps')[0].astype(float); dp=ro[ro.node=='detector_cam1'].msg.str.extract(r'([\d.]+) frames/s')[0].astype(float)
ax[1,1].plot(ro[ro.node=='camera1'].tb/60,fp,lw=.6,color=C['gray'],label='camera driver fps'); ax[1,1].plot(ro[ro.node=='detector_cam1'].tb/60,dp,lw=.6,color=C['filt'],label='detector frames/s'); ax[1,1].axhline(30,color='k',ls='--',lw=.7); ax[1,1].legend(); ax[1,1].set_title('Reported frame rates (target 30 fps)'); ax[1,1].set_xlabel('min')
gaps=np.diff(oi.ts); gt=oi.ts[:-1][gaps>0.2]; ax[1,2].stem(gt/60,gaps[gaps>0.2],markerfmt='.',basefmt=' '); ax[1,2].set_title(f'odom_in gaps > 0.2 s: {len(gt)} gaps, total {gaps[gaps>0.2].sum():.0f} s'); ax[1,2].set_xlabel('min'); ax[1,2].set_ylabel('s')
save('04_timing')
S['frame_dt_ms']=robust(fdt); S['odom_in_dt_ms']=robust(oidt); S['odom_filt_dt_ms']=robust(ofdt); S['odom_in_latency_ms']=robust(lat)
S['n_gaps_over_0.2s']=int(len(gt)); S['gap_time_s']=float(gaps[gaps>.2].sum())
S['camera_fps']=robust(fp); S['detector_fps']=robust(dp)

# ---- 05 detection dropouts
fig,ax=plt.subplots(2,3,figsize=(15,8))
def rate(col,bins,a,xl,t):
    g=fr.groupby(pd.cut(fr[col],bins),observed=True).miss.agg(['mean','size']); x=[i.mid for i in g.index]
    a.bar(x,g['mean']*100,width=np.diff(bins)[:len(x)]*.85,color=C['bad']); a.set_xlabel(xl); a.set_ylabel('% frames with NO marker'); a.set_title(t)
    for xi,(m,n) in zip(x,g.values): a.text(xi,m*100,f'n={int(n)}',ha='center',va='bottom',fontsize=6,rotation=90)
    return g
g1=rate('fs',[0,.05,.2,.5,1,1.5,2,5],ax[0,0],'filtered speed [m/s]','Detection loss vs speed (motion blur)')
g2=rate('fz',[-3,0,.2,.5,.8,1.1,1.5,3],ax[0,1],'filtered z [m]','Detection loss vs height')
g3=rate('r',[0,.3,.6,.9,1.2,1.5,3],ax[0,2],'radius from image centre [m]','Detection loss vs radial position')
S['miss_vs_speed']=g1['mean'].to_dict() if False else {str(k):float(v) for k,v in g1['mean'].items()}
S['miss_vs_z']={str(k):float(v) for k,v in g2['mean'].items()}; S['miss_vs_r']={str(k):float(v) for k,v in g3['mean'].items()}
run=(fr.miss!=fr.miss.shift()).cumsum(); rr=fr[fr.miss].groupby(run).agg(ts=('ts','first'),n=('ts','size'))
ax[1,0].hist(rr.n,bins=np.arange(0,40),color=C['bad']); ax[1,0].set_yscale('log'); ax[1,0].set_title(f'Consecutive missed frames per dropout ({len(rr)} dropouts)'); ax[1,0].set_xlabel('frames (33 ms each)')
a=ax[1,1]; a.plot(fr[~fr.miss].fx,fr[~fr.miss].fy,',',color=C['ok'],alpha=.3); a.plot(fr[fr.miss].fx,fr[fr.miss].fy,'.',ms=2,color=C['bad'],alpha=.5); a.set_xlim(-1.4,1.6); a.set_ylim(-1.1,1.6); a.set_aspect('equal'); a.set_title('Where the marker was lost (orange)'); a.set_xlabel('x'); a.set_ylabel('y')
cnt=mk[mk.id>=0].id.value_counts().sort_index(); ax[1,2].bar(cnt.index.astype(str),cnt.values,color=[C['ok'] if i==1 else C['bad'] for i in cnt.index]); ax[1,2].set_yscale('log'); ax[1,2].set_title('Detections per marker ID (only ID 1 is real)'); ax[1,2].set_xlabel('ID')
save('05_detection_dropouts')
S['frames_total']=int(len(fr)); S['frames_missed']=int(fr.miss.sum()); S['miss_pct']=float(fr.miss.mean()*100)
S['dropout_runs']=int(len(rr)); S['dropout_len_frames']=robust(rr.n); S['false_ids']={int(k):int(v) for k,v in cnt.items() if k!=1}
S['frames_with_2_markers']=int((fr.n==2).sum())
# false-positive IDs: size/location
fp_=mk[(mk.id>=0)&(mk.id!=1)]; S['false_id_side_px']=robust(fp_.side)

# ---- 06 marker geometry & z noise
m1=mk[mk.id==1]; j=pd.merge_asof(oi,m1[['ts','side','uc','vc']].sort_values('ts'),on='ts',direction='nearest',tolerance=0.003).dropna()
A=np.c_[np.ones(len(j)),1/j.side]; cf=np.linalg.lstsq(A,j.z,rcond=None)[0]; S['z_fit']=dict(cam_height=cf[0],implied_marker_m=-cf[1]/F)
fig,ax=plt.subplots(2,3,figsize=(15,8))
ax[0,0].hist(m1.side,bins=100,color=C['raw']); ax[0,0].set_title(f'Marker side in pixels (median {m1.side.median():.1f} px; 5-6 cm marker)'); ax[0,0].set_xlabel('px')
ax[0,1].plot(j.side,j.z,',',color=C['raw'],alpha=.3); ss=np.linspace(22,110,200); ax[0,1].plot(ss,cf[0]+cf[1]/ss,'k',lw=1,label=f'z = {cf[0]:.2f} − {-cf[1]:.1f}/side'); ax[0,1].legend(); ax[0,1].set_xlabel('side [px]'); ax[0,1].set_ylabel('raw z [m]'); ax[0,1].set_title('Height is a pure function of apparent size')
ax[0,1].set_xlim(20,100)
# dz/dside sensitivity
sig_side=np.array([.1,.2,.3]); 
for sg in sig_side: ax[0,2].plot(ss,(cf[1]/ss**2*sg*1000).__abs__(),label=f'σ_side={sg} px')
ax[0,2].set_title('Predicted z noise from a given side-length noise'); ax[0,2].set_xlabel('side [px]'); ax[0,2].set_ylabel('σ_z [mm]'); ax[0,2].legend(); ax[0,2].set_xlim(22,100)
# local noise: raw minus rolling median (15 samples), vs z / radius
for c in 'xyz': oi['d'+c]=oi[c]-oi[c].rolling(9,center=True).median()
oi['r']=np.hypot(oi.x,oi.y)
sp=np.interp(oi.ts,of.ts,of.speed)
slow=sp<.1
def mad_by(col,bins,c,a,lab):
    d=oi[slow].copy(); g=d.groupby(pd.cut(d[col],bins),observed=True)['d'+c].agg(lambda s:1.4826*np.median(np.abs(s-np.median(s)))*1000)
    n=d.groupby(pd.cut(d[col],bins),observed=True).size()
    a.plot([i.mid for i in g.index],g.values,'o-',label=lab); return g
for c,lab in zip('xyz',['x','y','z']): mad_by('z',[-.1,.05,.2,.5,.8,1.1,1.5,2.5],c,ax[1,0],lab)
ax[1,0].set_title('High-pass noise (robust σ of raw − rolling median, slow samples) vs height'); ax[1,0].set_xlabel('z [m]'); ax[1,0].set_ylabel('σ [mm]'); ax[1,0].legend()
for c in 'xyz': mad_by('r',[0,.2,.4,.6,.8,1.0,1.5],c,ax[1,1],c)
ax[1,1].set_title('…vs radius from image centre'); ax[1,1].set_xlabel('r [m]'); ax[1,1].legend()
ax[1,2].hist(j.z-(cf[0]+cf[1]/j.side),bins=100,color=C['gray']); ax[1,2].set_title('z − fit residual (checks z is a function of side only)')
save('06_marker_geometry_z_noise')

# ---- 07 static noise (rest)
rest=oi[oi.ts<t_move-5]; frest=of[(of.ts<t_move-5)&(of.ts>20)]
fig,ax=plt.subplots(2,4,figsize=(16,7))
for i,c in enumerate(['x','y','z','yaw']):
    sc=1000 if c!='yaw' else 1; u='mm' if c!='yaw' else '°'
    a=ax[0,i]; r=(rest[c]-rest[c].median())*sc; f=(frest[c]-rest[c].median())*sc
    lim=np.percentile(np.r_[r,f],[.5,99.5]); bins=np.linspace(lim[0]-1,lim[1]+1,80)
    a.hist(r,bins=bins,alpha=.6,color=C['raw'],density=True,label=f'raw σ={r.std():.2f} {u}'); a.hist(f,bins=bins,alpha=.6,color=C['filt'],density=True,label=f'filt σ={f.std():.2f}, bias {f.median():.2f} {u}'); a.legend(fontsize=7); a.set_title(f'Resting {c} (marker static ~6 min), offset from raw median [{u}]')
    # Allan deviation of raw
    x=rest[c].values*sc; n=len(x); taus=[];ad=[]
    for m in [1,2,4,8,16,32,64,128,256,512,1024]:
        if n//m<4: break
        y=x[:n//m*m].reshape(-1,m).mean(axis=1); ad.append(np.sqrt(0.5*np.mean(np.diff(y)**2))); taus.append(m*np.median(np.diff(rest.ts)))
    ax[1,i].loglog(taus,ad,'o-',color=C['raw']); ax[1,i].set_title(f'Allan deviation raw {c} [{u}]'); ax[1,i].set_xlabel('τ [s]')
    S[f'rest_raw_{c}']=robust(rest[c]*sc); S[f'rest_filt_{c}']=robust(frest[c]*sc)
save('07_static_noise')
S['rest_duration_s']=float(t_move-5)
S['rest_filtered_minus_raw_bias_mm']={c:float((frest[c].median()-rest[c].median())*1000) for c in 'xyz'}

# ---- 08 raw vs filtered lag
mvm=oi.ts>t_move; tt=np.arange(t_move+5,oi.ts.max()-5,0.02)
shifts=np.arange(-0.4,0.401,0.01); res={}
for c in 'xyz':
    fi=lambda t:np.interp(t,of.ts,of[c]); rm=[]
    ri=np.interp(tt,oi.ts,oi[c]); ok=np.interp(tt,oi.ts,np.r_[0,np.diff(oi.ts)])<0.07
    for sft in shifts: rm.append(np.median(np.abs(fi(tt+sft)-ri)[ok]))
    res[c]=np.array(rm)
fig,ax=plt.subplots(1,3,figsize=(15,4.2))
for c in 'xyz': ax[0].plot(shifts*1000,res[c]*1000,label=c)
ax[0].set_xlabel('shift applied to filtered stamp [ms]'); ax[0].set_ylabel('median |filtered(t+s) − raw(t)| [mm]'); ax[0].legend(); ax[0].set_title('Time alignment of filter output vs raw (robust)')
S['best_shift_ms']={c:float(shifts[np.argmin(res[c])]*1000) for c in 'xyz'}; S['median_abs_err_at_zero_shift_mm']={c:float(res[c][40]*1000) for c in 'xyz'}; S['median_abs_err_at_best_shift_mm']={c:float(res[c].min()*1000) for c in 'xyz'}
# residual at best shift 0 for hist (use stamp-aligned: raw at its stamp vs filtered at its stamp)
rs={}
for c in 'xyz': rs[c]=(np.interp(oi.ts,of.ts,of[c])-oi[c])[oi.ts>t_move]
for c in 'xyz': ax[1].hist(rs[c]*1000,bins=np.linspace(-150,150,150),alpha=.5,label=f'{c}: MAD σ={1.4826*np.median(np.abs(rs[c]-np.median(rs[c])))*1000:.0f} mm',log=True)
ax[1].legend(); ax[1].set_title('filtered − raw at same stamp, moving part'); ax[1].set_xlabel('mm')
sp_r=np.interp(oi.ts[oi.ts>t_move],of.ts,of.speed); e=np.sqrt(rs['x']**2+rs['y']**2)*1000
g=pd.Series(e.values).groupby(pd.cut(sp_r,[0,.05,.2,.5,1,1.5,2,5]),observed=True).median(); ax[2].bar([str(i) for i in g.index],g.values,color=C['filt']); ax[2].set_title('median |filtered − raw| xy vs speed [mm]'); ax[2].set_xlabel('filtered speed m/s'); ax[2].tick_params(axis='x',rotation=30)
for c in 'xyz': S[f'resid_filt_minus_raw_{c}_mm']=robust(rs[c]*1000)
save('08_raw_vs_filtered')

# ---- 09 EKF diag
dg['rej']=dg.rejected.diff().fillna(0); dg['rein']=dg.reinits.diff().fillna(0); dg['upd']=dg.updates.diff().fillna(0)
fig,ax=plt.subplots(4,1,figsize=(15,10),sharex=True)
ax[0].semilogy(dg.tb/60,dg.nis_last.clip(lower=.01),'.',ms=2,color=C['filt']); ax[0].axhline(7.81,color='r',lw=.8,ls='--'); ax[0].set_ylabel('NIS (last)'); ax[0].set_title('EKF diagnostics, sampled every 1 s (red = χ²(3) 95 % ≈ 7.8)')
ax[1].plot(dg.tb/60,dg.pos_sigma_m*100,color=C['gray'],lw=.7); ax[1].set_ylabel('pos σ [cm]'); ax[1].set_yscale('log')
ax[2].plot(dg.tb/60,dg.rejected,color=C['bad'],label='cumulative rejected'); ax2=ax[2].twinx(); ax2.plot(dg.tb/60,dg.reinits,color='purple',label='cumulative re-inits'); ax[2].set_ylabel('rejected'); ax2.set_ylabel('reinits'); ax2.grid(False)
ax[3].bar(dg.tb/60,dg.rej/(dg.upd+dg.rej).replace(0,np.nan)*100,width=1/60,color=C['bad']); ax[3].set_ylabel('% of measurements rejected per s'); ax[3].set_xlabel('min')
save('09_ekf_diagnostics')
S['ekf_final']=dict(updates=int(dg.updates.iloc[-1]),rejected=int(dg.rejected.iloc[-1]),reinits=int(dg.reinits.iloc[-1]),reject_pct=float(dg.rejected.iloc[-1]/(dg.updates.iloc[-1]+dg.rejected.iloc[-1])*100))
S['nis']=robust(dg.nis_last); S['nis_gt_7.81_pct']=float((dg.nis_last>7.81).mean()*100); S['nis_gt_100_pct']=float((dg.nis_last>100).mean()*100)
S['nis_during_rest_median']=float(dg[dg.tb<t_move].nis_last.median()); S['nis_during_motion_median']=float(dg[dg.tb>t_move].nis_last.median())
S['pos_sigma_cm_rest']=robust(dg[dg.tb<t_move].pos_sigma_m*100); S['pos_sigma_cm_motion']=robust(dg[dg.tb>t_move].pos_sigma_m*100)
S['lost_events']=int(ro.msg.str.contains('tracking lost').sum())
# ---- 10 filtered pathologies
fig,ax=plt.subplots(2,3,figsize=(15,8))
ax[0,0].hist(of.z,bins=150,color=C['filt'],alpha=.7,label=f'filtered ({(of.z<0).mean()*100:.1f}% < 0)'); ax[0,0].hist(oi.z,bins=150,color=C['raw'],alpha=.5,label=f'raw ({(oi.z<0).mean()*100:.1f}% < 0)'); ax[0,0].axvline(0,color='k'); ax[0,0].legend(); ax[0,0].set_title('z distribution: filtered goes below the floor'); ax[0,0].set_xlabel('z [m]')
ax[0,1].plot(of.ts/60,of.z,lw=.3,color=C['filt']); ax[0,1].axhline(0,color='k',lw=.6); ax[0,1].set_title('filtered z vs time (negative = below floor, extreme spikes)'); ax[0,1].set_xlabel('min')
ax[0,2].hist(of.vz,bins=np.linspace(-3,3,200),log=True,color=C['filt']); ax[0,2].set_title(f'filtered vz [m/s]: |vz|>1.5 in {(of.vz.abs()>1.5).mean()*100:.1f}% of samples'); 
oob=(of.x.abs()>1.5)|(of.y.abs()>1.5)|(of.z>1.6)|(of.z<-.2); S['filtered_out_of_room_pct']=float(oob.mean()*100); S['filtered_z_negative_pct']=float((of.z<0).mean()*100); S['raw_z_negative_pct']=float((oi.z<0).mean()*100)
S['filtered_z_lt_-0.2_pct']=float((of.z<-.2).mean()*100); S['filtered_z_min']=float(of.z.min()); S['filtered_z_max']=float(of.z.max()); S['filtered_x_max']=float(of.x.max()); S['raw_z_min']=float(oi.z.min()); S['raw_z_max']=float(oi.z.max())
vr=np.hypot(np.diff(oi.x),np.diff(oi.y))/np.diff(oi.ts); vzr=np.diff(oi.z)/np.diff(oi.ts); ok=np.diff(oi.ts)<.1
ax[1,0].hist(vr[ok],bins=np.linspace(0,5,150),log=True,color=C['raw'],alpha=.6,label='raw xy'); ax[1,0].hist(of.speed,bins=np.linspace(0,5,150),log=True,color=C['filt'],alpha=.5,label='filtered xy'); ax[1,0].legend(); ax[1,0].set_title('speed distribution'); ax[1,0].set_xlabel('m/s')
ax[1,1].hist(np.abs(vzr[ok]),bins=np.linspace(0,8,150),log=True,color=C['raw'],alpha=.6,label='raw |vz| (finite diff)'); ax[1,1].hist(of.vz.abs(),bins=np.linspace(0,8,150),log=True,color=C['filt'],alpha=.5,label='filtered |vz|'); ax[1,1].legend(); ax[1,1].set_title('vertical speed – z is 4-10x noisier than xy'); ax[1,1].set_xlabel('m/s')
a=ax[1,2]; sc=a.scatter(of.x,of.z,c=of.ts/60,s=.3,cmap='plasma'); a.set_title('Filtered x–z (colour = min)'); a.set_xlabel('x'); a.set_ylabel('z'); a.set_ylim(-2.1,2.3)
save('10_filtered_pathologies')
S['raw_xy_speed_p99']=float(np.percentile(vr[ok],99)); S['raw_vz_abs_p99']=float(np.percentile(np.abs(vzr[ok]),99)); S['raw_vz_abs_median']=float(np.median(np.abs(vzr[ok]))); S['raw_xy_speed_median']=float(np.median(vr[ok]))
S['filt_speed_max']=float(of.speed.max()); S['filt_vz_abs_max']=float(of.vz.abs().max())

# ---- 11 yaw
fig,ax=plt.subplots(1,3,figsize=(15,4))
ax[0].plot(oi.ts/60,oi.yaw,'.',ms=1,color=C['raw']); ax[0].plot(of.ts/60,of.yaw,lw=.4,color=C['filt']); ax[0].set_title('Yaw [deg] (raw red, filtered blue)'); ax[0].set_xlabel('min')
yy=np.unwrap(np.radians(oi.yaw)); dy=np.diff(oi.yaw.values); dy=(dy+180)%360-180; ax[1].hist(dy[ok],bins=np.linspace(-30,30,200),log=True,color=C['raw']); ax[1].set_title(f'raw yaw step per frame [deg] (|step|>10°: {(np.abs(dy[ok])>10).sum()})')
ax[2].hist(rest.yaw-rest.yaw.median(),bins=60,color=C['raw']); ax[2].set_title(f'rest yaw noise σ={rest.yaw.std():.2f}°')
save('11_yaw'); S['raw_yaw_step_gt10deg']=int((np.abs(dy[ok])>10).sum()); S['raw_yaw_step']=robust(dy[ok])
import json; json.dump(S,open(f'stats/summary_stats{SUF}.json','w'),indent=1,default=float)
print(json.dumps(S,indent=1,default=float))
