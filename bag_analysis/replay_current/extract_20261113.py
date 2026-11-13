import sqlite3, glob, csv, sys
sys.path.insert(0, __import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)), '..'))
from cdr import *
db = sqlite3.connect(glob.glob(__import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)), '../../rosbag2_2026_11_13-20_39_32/*.db3'))[0])
ids = {n: i for i, n in db.execute("select id,name from topics")}
rows = lambda tn: db.execute("select timestamp,data from messages where topic_id=? order by timestamp", (ids[tn],))
for tn, fn in [('/drone1/odom_in', 'odom_in'), ('/drone1/odom_filtered', 'odom_filtered')]:
    w = None
    with open(fn + '.csv', 'w', newline='') as f:
        for ts, d in rows(tn):
            o = odom(bytes(d)); o['bag_t'] = ts * 1e-9
            if w is None: w = csv.DictWriter(f, list(o)); w.writeheader()
            w.writerow(o)
with open('markers.csv', 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['bag_t', 'stamp', 'n_markers', 'exposure_s', 'id'] + [f'{a}{i}' for i in range(4) for a in 'uv'])
    for ts, d in rows('/cam1/markers'):
        t, ci, k, ex, ms = markers(bytes(d))
        if not ms: w.writerow([ts * 1e-9, t, 0, ex, -1] + [''] * 8)
        for i, c in ms: w.writerow([ts * 1e-9, t, len(ms), ex] + [i] + list(c))
with open('rosout.csv', 'w', newline='') as f:
    w = csv.writer(f)
    for ts, d in rows('/rosout'):
        try: w.writerow([ts * 1e-9, *rosout(bytes(d))])
        except Exception as e: w.writerow([ts * 1e-9, 'ERR', e])
