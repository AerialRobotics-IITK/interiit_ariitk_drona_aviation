"""Camera driver, mode BROWSER: the webcam is captured by a web page, for containers that cannot open /dev/videoN.

The node serves a page (default http://localhost:8080). The page captures the webcam with getUserMedia,
encodes every frame as JPEG and POSTs it back here; the node publishes it exactly like camera_driver_node (mode usb):

  <prefix>/image_raw/compressed   sensor_msgs/CompressedImage  the browser's JPEG, untouched
  <prefix>/camera_info            sensor_msgs/CameraInfo       from the calibration (intrinsics_file) or nominal (hfov_deg)
  <prefix>/image_raw              sensor_msgs/Image            only with publish_raw:=true (calibration)
(<prefix> = the parameter topic_prefix, default /real/camera)

Stamp = the frame's capture time from the browser (requestVideoFrameCallback captureTime) when it has one,
else the time the page drew it minus latency_s; plus exposure_s / 2. The browser and this node must share the
clock, i.e. open the page on the machine the container runs on (getUserMedia also needs localhost or https).

Normally started by  make camera MODE=browser  (every setting in config/camera_driver.yaml); by hand:
  ros2 run camera_driver browser_camera_driver_node --ros-args -p camera_index:=1 -p port:=8080

The browser picks the camera mode: ask for width x height, and frames of another size are refused when an
intrinsics_file of another resolution is loaded (strict), so the detector never gets a wrong K.
"""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from .common import SENSOR_QOS, make_camera_info, sec_to_stamp

MAX_FRAME_BYTES = 8 * 1024 * 1024


def frame_stamp(now_s, capture_ms, source, latency_s, exposure_s, max_skew_s=2.0):
    """Mid-exposure time of a frame (s). `capture_ms` is the browser's epoch time (ms) of the frame:
    the camera's capture time (source "camera") or when the page drew it (source "draw", minus latency_s).
    Falls back to now_s - latency_s when the browser time is missing or more than max_skew_s off this clock."""
    t = None
    if capture_ms is not None:
        t = capture_ms / 1000.0
        if source != "camera":
            t -= latency_s
        if abs(now_s - t) > max_skew_s:
            t = None
    if t is None:
        t = now_s - latency_s
    return t + exposure_s / 2.0


PAGE = r"""<!doctype html>
<html><head><meta charset="utf-8"><title>cam%(idx)d - browser webcam</title>
<style>
 body{font-family:sans-serif;background:#111;color:#ddd;margin:16px}
 video{max-width:640px;width:100%%;background:#000;display:block;margin:8px 0}
 button,select{font-size:15px;padding:4px 10px}
 #stat{font-family:monospace;white-space:pre}
 .bad{color:#f66}.ok{color:#6f6}
</style></head><body>
<h3>cam%(idx)d &rarr; ROS <code>%(prefix)s/image_raw/compressed</code></h3>
<p>Keep this tab open and visible while flying (background tabs are throttled).</p>
<select id="dev"><option value="">default camera</option></select>
<button id="go">Start</button> <button id="stop" disabled>Stop</button>
<video id="v" autoplay muted playsinline></video>
<div id="stat">idle</div>
<script>
const W=%(w)d, H=%(h)d, FPS=%(fps)d, Q=%(q)s, EXPOSURE=%(exposure)d;
const v=document.getElementById('v'), stat=document.getElementById('stat');
const sel=document.getElementById('dev'), go=document.getElementById('go'), stopb=document.getElementById('stop');
let stream=null, running=false, busy=false, sent=0, t0=performance.now(), info='', lastErr='';
const canvas=document.createElement('canvas'), ctx=canvas.getContext('2d');

function show(extra){ stat.innerHTML=info+(extra||'')+(lastErr?'\n<span class="bad">'+lastErr+'</span>':''); }

async function listDevices(){
  const devs=(await navigator.mediaDevices.enumerateDevices()).filter(d=>d.kind==='videoinput');
  const cur=sel.value; sel.innerHTML='<option value="">default camera</option>';
  for(const d of devs){ const o=document.createElement('option'); o.value=d.deviceId; o.text=d.label||d.deviceId; sel.add(o); }
  sel.value=cur;
}

async function lockControls(track){
  // best effort: fixed focus and exposure like the V4L2 node (Chrome on Linux; others ignore it)
  const caps=track.getCapabilities?track.getCapabilities():{}, adv={}, done=[];
  if(caps.focusMode&&caps.focusMode.includes('manual')){ adv.focusMode='manual'; done.push('focus manual'); }
  if(caps.exposureMode&&caps.exposureMode.includes('manual')&&caps.exposureTime){
    adv.exposureMode='manual'; adv.exposureTime=Math.min(Math.max(EXPOSURE,caps.exposureTime.min),caps.exposureTime.max);
    done.push('exposure '+adv.exposureTime);
  }
  if(caps.whiteBalanceMode&&caps.whiteBalanceMode.includes('manual')){ adv.whiteBalanceMode='manual'; done.push('wb manual'); }
  if(done.length){ try{ await track.applyConstraints({advanced:[adv]}); }catch(e){ return 'controls: '+e; } }
  return done.length?'locked: '+done.join(', '):'controls: browser cannot lock focus/exposure';
}

async function start(){
  if(!navigator.mediaDevices){ lastErr='getUserMedia unavailable: open this page as http://localhost:'+location.port+' (or https)'; show(); return; }
  const c={width:{ideal:W},height:{ideal:H},frameRate:{ideal:FPS}};
  if(sel.value) c.deviceId={exact:sel.value};
  try{ stream=await navigator.mediaDevices.getUserMedia({video:c,audio:false}); }
  catch(e){ lastErr='camera: '+e; show(); return; }
  await listDevices();
  const track=stream.getVideoTracks()[0];
  v.srcObject=stream; await v.play();
  const s=track.getSettings(), ctl=await lockControls(track);
  info=track.label+'\n'+s.width+'x'+s.height+' @ '+(s.frameRate||'?')+' fps (asked '+W+'x'+H+' @ '+FPS+')'
       +((s.width!==W||s.height!==H)?' <span class="bad">size differs</span>':'')+'\n'+ctl+'\n';
  running=true; go.disabled=true; stopb.disabled=false; lastErr=''; sent=0; t0=performance.now();
  schedule();
}

function stop(){
  running=false; if(stream) stream.getTracks().forEach(t=>t.stop()); stream=null;
  go.disabled=false; stopb.disabled=true; show('stopped');
}

function schedule(){
  if(!running) return;
  if(v.requestVideoFrameCallback) v.requestVideoFrameCallback((now,meta)=>onFrame(meta));
  else requestAnimationFrame(()=>onFrame(null));
}

function onFrame(meta){
  if(!running) return;
  if(busy){ schedule(); return; }          // one frame in flight: drop instead of queueing (fresh frames only)
  const w=v.videoWidth, h=v.videoHeight;
  if(!w){ schedule(); return; }
  let cap=Date.now(), src='draw';
  if(meta&&meta.captureTime){ cap=performance.timeOrigin+meta.captureTime; src='camera'; }
  canvas.width=w; canvas.height=h; ctx.drawImage(v,0,0,w,h);
  busy=true;
  canvas.toBlob(async blob=>{
    try{
      const r=await fetch('/frame',{method:'POST',body:blob,headers:{'Content-Type':'image/jpeg',
        'X-Width':w,'X-Height':h,'X-Capture-Ms':cap.toFixed(3),'X-Capture-Source':src}});
      if(r.ok){ sent++; lastErr=''; } else { lastErr='node: '+r.status+' '+(await r.text()); }
    }catch(e){ lastErr='node unreachable: '+e; }
    busy=false;
    const dt=(performance.now()-t0)/1000;
    if(dt>1){ show('sending '+(sent/dt).toFixed(1)+' fps, '+(blob.size/1024).toFixed(0)+' kB/frame, time: '+src); sent=0; t0=performance.now(); }
    schedule();
  },'image/jpeg',Q);                      // the next frame is scheduled once this one is sent
}

go.onclick=start; stopb.onclick=stop;
document.addEventListener('visibilitychange',()=>{ if(document.hidden&&running) lastErr='tab hidden: the browser throttles it, keep it visible'; });
if(navigator.mediaDevices) listDevices();
</script></body></html>
"""


class BrowserCameraDriverNode(Node):
    def __init__(self):
        super().__init__("camera_driver")
        decl = self.declare_parameter
        decl("camera_index", 1)
        decl("topic_prefix", "/real/camera")
        decl("host", "0.0.0.0")
        decl("port", 8080)
        decl("width", 1920)            # what the page asks the browser for
        decl("height", 1080)
        decl("fps", 30)
        decl("jpeg_quality", 90)
        decl("intrinsics_file", "")
        decl("hfov_deg", 70.4)
        decl("latency_s", 0.100)       # draw time -> exposure, when the browser has no captureTime
        decl("exposure_s", 0.005)
        decl("exposure_time_absolute", 50)   # asked of the browser (100 us units), best effort
        decl("publish_raw", False)
        decl("strict", True)           # refuse frames whose size does not match the calibration

        g = lambda n: self.get_parameter(n).value
        self.idx = int(g("camera_index"))
        self.want_w, self.want_h, self.fps = int(g("width")), int(g("height")), int(g("fps"))
        self.quality = int(g("jpeg_quality"))
        self.intrinsics = g("intrinsics_file")
        self.hfov = float(g("hfov_deg"))
        self.latency = float(g("latency_s"))
        self.exposure = float(g("exposure_s"))
        self.exposure_abs = int(g("exposure_time_absolute"))
        self.publish_raw = bool(g("publish_raw"))
        self.strict = bool(g("strict"))

        self.prefix = str(g("topic_prefix")).rstrip("/")
        self.pub_c = self.create_publisher(CompressedImage, self.prefix + "/image_raw/compressed", SENSOR_QOS)
        self.pub_i = self.create_publisher(CameraInfo, self.prefix + "/camera_info", 1)
        self.pub_r = self.create_publisher(Image, self.prefix + "/image_raw", SENSOR_QOS) if self.publish_raw else None

        self.lock = threading.Lock()
        self.info = None
        self.size = None             # (w, h) the current info was made for
        self.size_error = None       # why frames of `size` are refused
        self.n = 0
        self.t_last = None
        self.t0 = time.monotonic()

        self.server = ThreadingHTTPServer((g("host"), int(g("port"))), self._handler())
        self.server.daemon_threads = True
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.get_logger().info("cam%d: open http://localhost:%d in a browser on this machine and press Start"
                               % (self.idx, int(g("port"))))
        self.create_timer(5.0, self._report)

    # ---- frames -------------------------------------------------------------------------------
    def _info_for(self, w, h):
        """CameraInfo for a frame size (made once per size); None + reason when refused."""
        if self.size != (w, h):
            self.size = (w, h)
            self.size_error = None
            if (w, h) != (self.want_w, self.want_h):
                self.get_logger().warn("browser sends %dx%d, asked %dx%d" % (w, h, self.want_w, self.want_h))
            self.info = make_camera_info(self.idx, w, h, self.intrinsics, self.hfov, self.get_logger())
            if self.info is None:
                if self.strict:
                    self.size_error = "%dx%d does not match the calibration %s" % (w, h, self.intrinsics)
                else:
                    self.info = make_camera_info(self.idx, w, h, "", self.hfov, self.get_logger())
        return self.info, self.size_error

    def handle_frame(self, data, w, h, capture_ms, source):
        """Publish one JPEG; returns an error string or None."""
        if w <= 0 or h <= 0:
            return "missing X-Width / X-Height"
        with self.lock:
            info, err = self._info_for(w, h)
            if err:
                return err
            now = self.get_clock().now().nanoseconds * 1e-9
            t = frame_stamp(now, capture_ms, source, self.latency, self.exposure)
            if self.t_last is not None and t <= self.t_last:     # keep stamps increasing for the EKF
                t = self.t_last + 1e-6
            self.t_last = t
            c = CompressedImage()
            sec_to_stamp(c.header.stamp, t)
            c.header.frame_id = info.header.frame_id
            c.format = "jpeg"
            c.data = data
            self.pub_c.publish(c)
            info.header.stamp = c.header.stamp
            self.pub_i.publish(info)
            if self.pub_r is not None:
                img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                if img is not None:
                    m = Image()
                    m.header = c.header
                    m.height, m.width, m.encoding, m.step = img.shape[0], img.shape[1], "bgr8", img.shape[1] * 3
                    m.data = img.tobytes()
                    self.pub_r.publish(m)
            self.n += 1
        return None

    def page(self):
        return (PAGE % {"idx": self.idx, "prefix": self.prefix, "w": self.want_w, "h": self.want_h, "fps": self.fps,
                        "q": "%.2f" % (self.quality / 100.0), "exposure": self.exposure_abs}).encode()

    def _handler(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                pass

            def _send(self, code, body, ctype="text/plain"):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path in ("/", "/index.html"):
                    self._send(200, node.page(), "text/html; charset=utf-8")
                elif self.path == "/status":
                    body = json.dumps({"camera": node.idx, "size": node.size, "error": node.size_error,
                                       "frames": node.n}).encode()
                    self._send(200, body, "application/json")
                else:
                    self._send(404, b"not found")

            def do_POST(self):
                if self.path != "/frame":
                    self._send(404, b"not found")
                    return
                try:
                    n = int(self.headers.get("Content-Length", "0"))
                    if not 0 < n <= MAX_FRAME_BYTES:
                        self._send(413, b"bad frame size")
                        return
                    data = self.rfile.read(n)
                    w = int(self.headers.get("X-Width", "0"))
                    h = int(self.headers.get("X-Height", "0"))
                    cap = self.headers.get("X-Capture-Ms")
                    cap = float(cap) if cap else None
                    src = self.headers.get("X-Capture-Source", "draw")
                except (ValueError, OSError) as e:
                    self._send(400, str(e).encode())
                    return
                try:
                    err = node.handle_frame(data, w, h, cap, src)
                except Exception as e:  # noqa: BLE001  keep serving; the page shows the error
                    node.get_logger().error("frame: %r" % e)
                    self._send(500, repr(e).encode())
                    return
                self._send(409 if err else 204, (err or "").encode())

        return Handler

    def _report(self):
        dt = time.monotonic() - self.t0
        with self.lock:
            n, self.n = self.n, 0
        self.t0 = time.monotonic()
        if n == 0:
            self.get_logger().warn("cam%d: no frames from the browser (page open, Start pressed, tab visible?)%s"
                                   % (self.idx, " - " + self.size_error if self.size_error else ""))
        else:
            self.get_logger().info("cam%d: %.1f fps from the browser (%dx%d)" % (self.idx, n / dt, *self.size))

    def destroy_node(self):
        self.server.shutdown()
        self.server.server_close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BrowserCameraDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
