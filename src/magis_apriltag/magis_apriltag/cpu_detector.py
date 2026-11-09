"""cpu_detector: a CPU tag36h11 detector that publishes the SAME /tag_detections message as the Isaac
ROS AprilTag node, for machines where Docker cannot use the NVIDIA GPU (fallback: `detector:=cpu`).

Isaac ROS (GPU) is the real thing and the default; this is slower and less precise, but lets you try the
whole chain (camera, tag_bridge, odometry) on any PC, with the simulated or the real RealSense.

  image_raw (rgb8 / bgr8 / mono8) + camera_info  ->  /tag_detections  (isaac_ros_apriltag_interfaces)
                                                     + camera_info_rect (like Isaac's Rectify node: D = 0)
Corner and centre pixels, and the pose, refer to the UNDISTORTED image (K of camera_info_rect), as with Isaac.

Pose of the tag in the camera optical frame, AprilTag convention: x right, y down, z INTO the tag.
Uses OpenCV's tag36h11 dictionary and a planar PnP on the four corners of the black square.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

from magis_apriltag import core, tag_detect
from magis_apriltag.params import number


class CpuDetector(Node):
    def __init__(self):
        super().__init__("cpu_apriltag")
        self.declare_parameter("image_topic", "/ceiling_cam/color/image_raw")
        self.declare_parameter("info_topic", "/ceiling_cam/color/camera_info")
        self.declare_parameter("detections_topic", "/tag_detections")
        self.declare_parameter("info_rect_topic", "/ceiling_cam/color/camera_info_rect")
        import cv2
        from isaac_ros_apriltag_interfaces.msg import AprilTagDetection, AprilTagDetectionArray
        self.cv2 = cv2
        self.Det, self.DetArray = AprilTagDetection, AprilTagDetectionArray
        self.dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        self.params = cv2.aruco.DetectorParameters_create()
        # Corners: OpenCV's refinements are not good enough for the SIZE of the tag, which is what gives the depth
        # (measured at 4 m: CORNER_REFINE_SUBPIX +8.5 % too large, the others snap to whole pixels: up to 3 % = 0.1 m).
        # So detect coarsely, then fit the four edges ourselves to ~0.05 px (_refine).
        self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE
        s = number(self, "size", 0.12) / 2.0                          # black square edge, m
        # tag frame: x right, y down, z into the tag; corners clockwise from the top left
        self.obj = np.array([[-s, -s, 0.0], [s, -s, 0.0], [s, s, 0.0], [-s, s, 0.0]], dtype=np.float64)
        self.K = self.D = None
        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(AprilTagDetectionArray, self.get_parameter("detections_topic").value, 10)
        self.pub_info = self.create_publisher(CameraInfo, self.get_parameter("info_rect_topic").value, 5)
        self.create_subscription(CameraInfo, self.get_parameter("info_topic").value, self._info, qos)
        self.create_subscription(Image, self.get_parameter("image_topic").value, self._image, qos)
        self.get_logger().info("CPU tag36h11 detector (fallback for Isaac ROS), tag size %.3f m" % (2 * s))

    def _refine(self, gray, c):
        """Sub-pixel corners of a detected tag: along the normal of each edge, find where the intensity crosses
        half way between the black border and the white margin, fit a line through those points, and intersect
        neighbouring lines. Needs the white margin around the tag (all tag36h11 prints and the sim tag have it)."""
        cv2 = self.cv2
        g = gray.astype(np.float32)
        centre = c.mean(axis=0)
        # The profile must stay inside the black border (inwards) and the white margin (outwards): each is ONE tag
        # cell wide (the tag is 8 cells, the margin 1 more), so the window scales with the tag's size in pixels.
        lines = []
        for i in range(4):
            a, b = c[i], c[(i + 1) % 4]
            edge = b - a
            length = np.linalg.norm(edge)
            if length < 8:
                return c
            d = edge / length
            nrm = np.array([d[1], -d[0]])
            if np.dot(nrm, a - centre) < 0:
                nrm = -nrm                                     # outwards
            offs = np.linspace(-0.85, 0.85, 29) * (length / 8.0)   # px across the edge, + = outwards
            ts = np.linspace(0.2, 0.8, 13) * length
            pts = []
            for tpos in ts:
                p0 = a + d * tpos
                xs = (p0[0] + nrm[0] * offs).astype(np.float32)
                ys = (p0[1] + nrm[1] * offs).astype(np.float32)
                prof = cv2.remap(g, xs.reshape(1, -1), ys.reshape(1, -1), cv2.INTER_LINEAR,
                                 borderMode=cv2.BORDER_REPLICATE).ravel()
                lo, hi = prof[:5].mean(), prof[-5:].mean()     # inside = black, outside = white
                if hi - lo < 40:
                    continue
                mid = 0.5 * (lo + hi)
                k = np.where((prof[:-1] < mid) & (prof[1:] >= mid))[0]
                if len(k) == 0:
                    continue
                k = k[np.argmin(np.abs(offs[k]))]
                f = (mid - prof[k]) / (prof[k + 1] - prof[k])
                o = offs[k] + f * (offs[k + 1] - offs[k])
                pts.append(p0 + nrm * o)
            if len(pts) < 6:
                return c
            vx, vy, x0, y0 = cv2.fitLine(np.array(pts, dtype=np.float32), cv2.DIST_L2, 0, 0.01, 0.01).ravel()
            lines.append((np.array([x0, y0], dtype=np.float64), np.array([vx, vy], dtype=np.float64)))
        out = np.zeros((4, 2))
        for i in range(4):
            (p1, d1), (p2, d2) = lines[(i - 1) % 4], lines[i]           # edges ending and starting at corner i
            m = np.array([[d1[0], -d2[0]], [d1[1], -d2[1]]])
            if abs(np.linalg.det(m)) < 1e-6:
                return c
            s = np.linalg.solve(m, p2 - p1)
            out[i] = p1 + d1 * s[0]
        return out if np.max(np.abs(out - c)) < 3.0 else c            # a wild result: keep the coarse corners

    def _info(self, m):
        self.K = np.array(m.k, dtype=np.float64).reshape(3, 3)
        self.D = np.array(m.d, dtype=np.float64) if len(m.d) else np.zeros(5)
        r = CameraInfo()                                   # the rectified image: same K, no distortion
        r.header, r.width, r.height = m.header, m.width, m.height
        r.distortion_model = "plumb_bob"
        r.d = [0.0] * 5
        r.k = list(m.k)
        r.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        r.p = [m.k[0], 0.0, m.k[2], 0.0, 0.0, m.k[4], m.k[5], 0.0, 0.0, 0.0, 1.0, 0.0]
        self.pub_info.publish(r)

    def _image(self, m):
        if self.K is None:
            return
        cv2 = self.cv2
        buf = np.frombuffer(m.data, dtype=np.uint8)
        if m.encoding in ("rgb8", "bgr8"):
            img = buf.reshape(m.height, m.step // 3 if m.step else m.width, 3)[:, :m.width]
            gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY if m.encoding == "rgb8" else cv2.COLOR_BGR2GRAY)
        elif m.encoding == "mono8":
            gray = buf.reshape(m.height, m.step)[:, :m.width]
        else:
            self.get_logger().warn("unsupported image encoding %s" % m.encoding, throttle_duration_sec=5.0)
            return
        out = self.DetArray()
        out.header = m.header
        for i, c4 in tag_detect.detect(cv2, gray, self.dict, self.params):      # + rescue of small tags (tag_detect.py)
            pts = self._refine(gray, c4)
            if np.any(self.D):                                  # to the undistorted image (K, D = 0)
                pts = cv2.undistortPoints(pts.reshape(-1, 1, 2), self.K, self.D, P=self.K).reshape(4, 2)
            n, rvecs, tvecs, errs = cv2.solvePnPGeneric(self.obj, pts, self.K, None, flags=cv2.SOLVEPNP_IPPE)
            if not n:
                continue
            k = int(np.argmin(np.ravel(errs)))          # planar PnP has two solutions: keep the better fit
            R, _ = cv2.Rodrigues(rvecs[k])
            if tvecs[k][2] <= 0:
                continue
            d = self.Det()
            d.family = "tag36h11"
            d.id = int(i)
            d.center.x, d.center.y = float(pts[:, 0].mean()), float(pts[:, 1].mean())
            for j in range(4):
                d.corners[j].x, d.corners[j].y = float(pts[j, 0]), float(pts[j, 1])
            d.pose.header = m.header
            d.pose.pose.pose.position.x, d.pose.pose.pose.position.y, d.pose.pose.pose.position.z = (
                float(v) for v in tvecs[k].ravel())
            q = core.R_to_quat(R)
            (d.pose.pose.pose.orientation.x, d.pose.pose.pose.orientation.y,
             d.pose.pose.pose.orientation.z, d.pose.pose.pose.orientation.w) = q
            out.detections.append(d)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CpuDetector()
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
