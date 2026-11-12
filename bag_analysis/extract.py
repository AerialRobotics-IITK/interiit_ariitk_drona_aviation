import sqlite3,glob,csv,sys
from cdr import *
db=sqlite3.connect(glob.glob('../rosbag2_2026_11_12-19_54_20/*.db3')[0])
ids={n:i for i,n in db.execute("select id,name from topics")}
def rows(tn):
    return db.execute("select timestamp,data from messages where topic_id=? order by timestamp",(ids[tn],))
for tn,fn in [('/drone1/odom_in','odom_in'),('/drone1/odom_filtered','odom_filtered')]:
    w=None
    with open(f'csv/{fn}.csv','w',newline='') as f:
        for ts,d in rows(tn):
            o=odom(bytes(d)); o['bag_t']=ts*1e-9
            if w is None: w=csv.DictWriter(f,list(o)); w.writeheader()
            w.writerow(o)
with open('csv/markers.csv','w',newline='') as f:
    w=csv.writer(f); w.writerow(['bag_t','stamp','n_markers','exposure_s','id']+[f'{a}{i}' for i in range(4) for a in 'uv'])
    for ts,d in rows('/cam1/markers'):
        t,ci,k,ex,ms=markers(bytes(d))
        if not ms: w.writerow([ts*1e-9,t,0,ex,-1]+['']*8)
        for i,c in ms: w.writerow([ts*1e-9,t,len(ms),ex]+[i]+list(c))
with open('csv/ekf_diag.csv','w',newline='') as f:
    w=None
    for ts,d in rows('/drone1/aruco_ekf/diag'):
        t,out=diag(bytes(d)); lvl,name,msg,kv=out[0]
        r=dict(bag_t=ts*1e-9,stamp=t,level=lvl,msg=msg,**kv)
        if w is None: w=csv.DictWriter(f,list(r)); w.writeheader()
        w.writerow(r)
with open('csv/camera_info_sample.csv','w',newline='') as f:
    w=csv.writer(f); w.writerow(['bag_t','sec'])
    for i,(ts,d) in enumerate(rows('/cam1/camera_info')):
        if i%200==0: w.writerow([ts*1e-9,R(bytes(d)).hdr()[0]])
with open('csv/rosout.csv','w',newline='') as f:
    w=csv.writer(f); w.writerow(['bag_t','level','node','msg'])
    for ts,d in rows('/rosout'):
        r=R(bytes(d)); r.i32(); r.u32(); lvl=r.u8(); nm=r.st(); msg=r.st(); w.writerow([ts*1e-9,lvl,nm,msg])
# frame timing for image topics
with open('csv/debug_image_times.csv','w',newline='') as f:
    w=csv.writer(f); w.writerow(['bag_t'])
    for ts, in db.execute("select timestamp from messages where topic_id=? order by timestamp",(ids['/cam1/debug/compressed'],)): w.writerow([ts*1e-9])
