#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.duration import Duration
from rclpy.time import Time
import numpy as np
import cv2
from cv_bridge import CvBridge
from ultralytics import YOLO
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped, Pose, Point, Quaternion, TransformStamped, PoseStamped
from visualization_msgs.msg import Marker
from std_msgs.msg import Header
from ament_index_python.packages import get_package_share_directory
import os
from std_srvs.srv import Empty

# -------------- helpers --------------

def ellipse_center_subpix(gray_roi, canny1=50, canny2=150, min_perimeter=20):
    h, w = gray_roi.shape
    edges = cv2.Canny(gray_roi, canny1, canny2, L2gradient=True)
    cnts, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    best = None
    best_score = -1
    for c in cnts:
        if len(c) < min_perimeter:
            continue
        try:
            ellipse = cv2.fitEllipse(c)
        except:
            continue
        (cx, cy), (ma, mi), angle = ellipse
        circ = min(ma, mi) / max(ma, mi + 1e-6)
        center_bias = 1.0 - (abs(cx - w/2)/(w/2 + 1e-6) +
                             abs(cy - h/2)/(h/2 + 1e-6)) / 2.0
        score = 0.6*circ + 0.4*center_bias
        if score > best_score:
            best_score = score
            best = (cx, cy)
    if best is not None:
        return np.array(best, dtype=np.float32)

    # Fallback 1: moments over edges
    m = cv2.moments(edges, binaryImage=True)
    if m["m00"] > 0:
        cx = m["m10"]/m["m00"]
        cy = m["m01"]/m["m00"]
        return np.array([cx, cy], dtype=np.float32)

    # Fallback 2: ROI center
    return np.array([w/2.0, h/2.0], dtype=np.float32)


def bilateral_depth(zin, d=5, sigma_color=0.05, sigma_space=3.0):
    z = zin.astype(np.float32).copy()
    mask_bad = ~np.isfinite(z) | (z <= 0)
    if np.all(mask_bad):
        return z
    med = float(np.median(z[~mask_bad]))
    z[mask_bad] = med
    zf = cv2.bilateralFilter(z, d, sigma_color, sigma_space)
    zf[~np.isfinite(zf)] = med
    return zf


def fit_plane_ransac(XYZ, thresh=0.004, max_iters=100, min_inliers=30):
    N = XYZ.shape[0]
    if N < 3:
        return None, None, np.zeros(N, dtype=bool)
    rng = np.random.default_rng(42)
    best_inliers = np.zeros(N, dtype=bool)
    for _ in range(max_iters):
        idx = rng.choice(N, 3, replace=False)
        P = XYZ[idx]
        n = np.cross(P[1]-P[0], P[2]-P[0])
        n_norm = np.linalg.norm(n)
        if n_norm < 1e-8:
            continue
        n = n / n_norm
        d = -np.dot(n, P[0])
        dist = np.abs(XYZ.dot(n) + d)
        inliers = dist < thresh
        if inliers.sum() > best_inliers.sum():
            best_inliers = inliers
    if best_inliers.sum() < max(3, min_inliers):
        inliers = np.ones(N, dtype=bool)
    else:
        inliers = best_inliers

    P = XYZ[inliers]
    centroid = P.mean(axis=0)
    U, S, Vt = np.linalg.svd(P - centroid)
    n = Vt[-1, :]
    n = n / (np.linalg.norm(n) + 1e-12)
    d = -np.dot(n, centroid)
    return n, d, inliers

class Lettuce3DNode(Node):
    def __init__(self):
        super().__init__("lettuce_3d_estimator")
        self.bridge = CvBridge()
        self.latest_rgb_bgr = None
        self.latest_rgb_header = None
        self.info_logged_rgb = False
        self.info_logged_dep = False
        self.info_logged_ci = False
        self.detection_triggered = False
        self.depth = None
        self.caminfo = None
        self.last_depth_header = None
        self.frame_count = 0


        # Declare parameters
        self.declare_parameter("model_path", "best_hydro_plants")
        self.declare_parameter("class_whitelist", ["0"])
        self.declare_parameter("conf", 0.5)
        self.declare_parameter("patch", 16)
        self.declare_parameter("z_min", 0.15)
        self.declare_parameter("z_max", 5.0)
        self.declare_parameter("sigma_px", 0.5)
        self.declare_parameter("ransac_thresh", 0.004)
        # self.declare_parameter("fx_override", 0.0)
        # self.declare_parameter("fy_override", 0.0)
        # self.declare_parameter("force_optical_frame", True)
        self.declare_parameter("debug_every_n_frames", 10)

        self.declare_parameter("rgb_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_rect_raw")
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")
        self.declare_parameter("optical_frame", "camera_color_optical_frame")


        # Get parameters
       # model_path = self.get_parameter("model_path").value
        self.conf = self.get_parameter("conf").value
        classes = self.get_parameter("class_whitelist").value
        self.patch = self.get_parameter("patch").value
        self.z_min = self.get_parameter("z_min").value
        self.z_max = self.get_parameter("z_max").value
        self.sigma_px = self.get_parameter("sigma_px").value
        self.ransac_thresh = self.get_parameter("ransac_thresh").value
        # self.fx_override = self.get_parameter("fx_override").value
        # self.fy_override = self.get_parameter("fy_override").value
        # self.force_optical = self.get_parameter("force_optical_frame").value
        self.debug_every_n = self.get_parameter("debug_every_n_frames").value
        rgb_topic = self.get_parameter("rgb_topic").value
        depth_topic = self.get_parameter("depth_topic").value
        caminfo_topic = self.get_parameter("camera_info_topic").value
        pkg_share = get_package_share_directory('pose_estimator')
        weights_path = os.path.join(pkg_share, 'weights', 'best_hydro_plants.pt')
        self.model = YOLO(weights_path)
        self.optical = self.get_parameter("optical_frame").value
        
        
        # Before loading the YOLO model or somewhere after initializing it
        self.get_logger().info(f"Using weights from: {weights_path}")

        self.keep_labels = set(classes)
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.rgb_sub = self.create_subscription(
            Image, rgb_topic, self.rgb_cb, sensor_qos)
        self.depth_sub = self.create_subscription(
            Image, depth_topic, self.depth_cb, sensor_qos)
        self.cam_sub = self.create_subscription(
            CameraInfo, caminfo_topic, self.caminfo_cb, sensor_qos)

        self.pub_img = self.create_publisher(Image, "/lettuce/annotated", 10)
        self.pub_pt_cam = self.create_publisher(PointStamped, "/lettuce/point", 10)
        self.pub_pose = self.create_publisher(Pose, "/lettuce/pose_predicted", 10)


        # self.pub_pt_map = self.create_publisher(PointStamped, "/bolt/point_map", 10)
        # self.pub_pose_world = self.create_publisher(PoseWithCovarianceStamped, "/bolt/pose_world", 10)
        # self.pub_marker = self.create_publisher(Marker, "/bolt/marker", 10)

        self.srv_start = self.create_service(Empty, "/lettuce_task_planner/trigger_execution/enable", self.handle_enable_execution)
        self.srv_stop = self.create_service(Empty, "/lettuce_task_planner/trigger_execution/stop", self.stop_detection_cb)

        # self.create_timer(2.0, self._slow_diagnostics)

    # --- callbacks ---
    def stop_detection_cb(self, request, response):
        self.get_logger().info("Detection STOP triggered")
        self.detection_triggered = False
        return response
    
    def handle_enable_execution(self, request, response):
        self.get_logger().info("\n\nTRIGGER RECEIVED")
        self.get_logger().info("RUN POSE ESTIMATION\n\n")
        self.detection_triggered = True
        self.run_detection()
        return response


    def caminfo_cb(self, msg):
        # if not self.detection_triggered:
        #     return
        if not self.info_logged_ci:
            self.get_logger().info("RECEIVED CAMERA_INFO")
            self.info_logged_ci = True

        self.caminfo = msg
        self.try_run_detection()
        #self.get_logger().info(
            # f"[CAMINFO] frame_id='{msg.header.frame_id}', K=[{', '.join(f'{k:.2f}' for k in msg.k)}]",
            # throttle_duration_sec=5.0)

    def depth_cb(self, msg):
        # if not self.detection_triggered:
        #     return
        try:
            if not self.info_logged_dep:
                self.get_logger().info("RECEIVED DEPTH")
                self.info_logged_dep = True
            self.depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            self.last_depth_header = msg.header
            self.try_run_detection()
        except Exception as e:
            self.get_logger().error(f"[DEPTH] convert error: {e}")


    def rgb_cb(self, msg):
        """Store latest RGB frame only — no processing here."""
        # if not self.detection_triggered:
        #     return
        try:
            if not self.info_logged_rgb:
                self.get_logger().info("RECEIVED IMAGE")
                self.info_logged_rgb = True
            self.latest_rgb_bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            self.latest_rgb_header = msg.header
            self.try_run_detection()
        except Exception as e:
            self.get_logger().error(f"[RGB] convert error: {e}")

    def try_run_detection(self):
        """Run the detection once all frames are received and service is triggered"""
        if self.latest_rgb_bgr is not None and self.depth is not None and self.caminfo is not None:
            # All frames are available, run the detection pipeline
            self.run_detection()

    # --- helpers ---

    def _ray_at_depth(self, u0, v0, z, fx, fy, cx, cy, sigmaZ=0.02):
        X0 = (u0 - cx) * z / fx
        Y0 = (v0 - cy) * z / fy
        est_optical = np.array([X0, Y0, z], dtype=np.float32)
        normal_optical = np.array([0, 0, 1], dtype=np.float32)
        #self.get_logger().info(f"[RAY] Using z≈{z:.3f} -> XYZ=({X0:.4f},{Y0:.4f},{z:.4f})")
        return est_optical, normal_optical, sigmaZ


    def run_detection_pipeline(self, bgr, header):
        """The full original rgb_cb() detection logic."""
        # ------------------------
        # Sync check (frame_count optional)
        # ------------------------

        self.frame_count += 1

        if self.depth is None or self.caminfo is None:
            if self.depth is None:
                self.get_logger().warn(
                    "[WAIT] Waiting for /depth/image_raw (aligned to color) ...",
                    throttle_duration_sec=1.0)
            if self.caminfo is None:
                self.get_logger().warn(
                    "[WAIT] Waiting for /rgb/camera_info ...",
                    throttle_duration_sec=1.0)
            return

        # ------------------------
        # Frame timing debug
        # ------------------------
        if self.last_depth_header is not None:
            rgb_time = header.stamp.sec + header.stamp.nanosec * 1e-9
            depth_time = self.last_depth_header.stamp.sec + self.last_depth_header.stamp.nanosec * 1e-9
            dt = rgb_time - depth_time
            # Debug comments preserved but disabled

        # ------------------------
        # Depth sanity
        # ------------------------
        df = self.depth.astype(np.float32)
        num_total = df.size
        num_nan = int(np.count_nonzero(~np.isfinite(df)))
        num_pos = int(np.count_nonzero(np.isfinite(df) & (df > 0)))

        # ------------------------
        # Convert RGB to RGB format expected by YOLO
        # ------------------------
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        H, W = rgb.shape[:2]

        # ------------------------
        # Intrinsics
        # ------------------------
        K = self.caminfo.k
        fx = float(K[0])
        fy = float(K[4])
        cx, cy = float(K[2]), float(K[5])

        # ------------------------
        # YOLO inference
        # ------------------------
        res = self.model.predict(rgb, conf=self.conf, verbose=False)[0]
        # if len(res.boxes) == 0:
        #     self.get_logger().info("No detections found!")
        # else:
        #     self.get_logger().info(f"Found {res.boxes} , {len(res.boxes)} detections.")

        dets = []
        for b in res.boxes:
            cls = int(b.cls[0])
            label = self.model.names[cls]
            conf = float(b.conf[0])
            if self.keep_labels and label not in self.keep_labels:
                continue
            x1, y1, x2, y2 = map(int, b.xyxy[0])
            x1 = max(0, x1); y1 = max(0, y1); x2 = min(W-1, x2); y2 = min(H-1, y2)
            if x2 <= x1 or y2 <= y1:
                continue
            dets.append((label, conf, (x1, y1, x2, y2)))

        # ------------------------
        # Choose nearest detection by median bottom-band depth
        # ------------------------
        best, best_mz = None, np.inf
        for label, conf, (x1, y1, x2, y2) in dets:
            xs = np.arange(x1, x2 + 1)
            ys = np.full_like(xs, y2)
            Zs = self.depth[ys, xs].astype(np.float32)/1000
            Zs = Zs[np.isfinite(Zs) & (Zs > 0)]
            if Zs.size == 0:
                continue
            mz = float(np.median(Zs))
            if self.z_min <= mz <= self.z_max and mz < best_mz:
                best_mz = mz
                best = (label, conf, (x1, y1, x2, y2), mz)

        if best is None:
            self.pub_img.publish(
                self.bridge.cv2_to_imgmsg(bgr, encoding="bgr8"))
            return


        label, conf, (x1, y1, x2, y2), z_approx = best
        cv2.rectangle(bgr, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(bgr, f"{label} {conf:.2f}", (x1, max(0, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        # ------------------------
        # Subpixel ellipse keypoint
        # ------------------------
        roi = bgr[y1:y2+1, x1:x2+1]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        kp = ellipse_center_subpix(gray)
        u0 = x1 + float(kp[0])
        v0 = y1 + float(kp[1])
        u0i, v0i = int(round(u0)), int(round(v0))
        cv2.circle(bgr, (u0i, v0i), 4, (0, 0, 255), -1)

        # ------------------------
        # Ring-based depth refinement
        # ------------------------
        max_rad = 25
        found = False
        z_candidates = []

        for rad in range(4, max_rad + 1, 2):
            umin, umax = max(0, u0i - rad), min(W-1, u0i + rad)
            vmin, vmax = max(0, v0i - rad), min(H-1, v0i + rad)
            UU, VV = np.meshgrid(np.arange(umin, umax+1),
                                np.arange(vmin, vmax+1))
            R2 = (UU - u0i)**2 + (VV - v0i)**2
            ring = (R2 >= (rad - 1)**2) & (R2 <= (rad + 1)**2)
            Zring = self.depth[VV[ring], UU[ring]].astype(np.float32)
            Zring = Zring[np.isfinite(Zring) & (Zring > 0)]
            Zring = Zring[(Zring >= self.z_min) & (Zring <= self.z_max)]
            if Zring.size >= 10:
                z_candidates.append(float(np.percentile(Zring, 10)))
                found = True
                if Zring.size > 40:
                    break

        if found:
            z_approx = float(np.median(z_candidates))


        # ------------------------
        # Depth patch extraction
        # ------------------------
        P = max(self.patch, 20)
        u1, u2 = max(0, u0i - P), min(W-1, u0i + P)
        v1, v2 = max(0, v0i - P), min(H-1, v0i + P)
        raw = self.depth[v1:v2+1, u1:u2+1].astype(np.float32)

        finite_vals = raw[np.isfinite(raw) & (raw > 0)]
        if finite_vals.size > 0 and np.median(finite_vals) > 50.0:
            raw = raw / 1000.0

        mask_bad = ~np.isfinite(raw) | (raw <= 0)
        if np.any(mask_bad):
            z_med = float(np.median(raw[~mask_bad])) if np.any(~mask_bad) else z_approx
            Zn = raw.copy()
            Zn[mask_bad] = 0.0
            Zn = cv2.normalize(Zn, None, 0, 1.0, cv2.NORM_MINMAX)
            mask8 = (mask_bad.astype(np.uint8) * 255)
            Zinpaint = cv2.inpaint(Zn.astype(np.float32), mask8, 3, cv2.INPAINT_TELEA)
            depth_patch = Zinpaint * max(z_med, 1e-6)
        else:
            depth_patch = raw

        if depth_patch.size == 0:
            self.pub_img.publish(self.bridge.cv2_to_imgmsg(bgr, encoding="bgr8"))
            return

        finite = np.isfinite(depth_patch) & (depth_patch > 0)

        if not np.any(finite):
            est_optical, normal_optical, sigmaZ = self._ray_at_depth(
                u0, v0, z_approx, fx, fy, cx, cy, sigmaZ=0.02)
            self._publish_all(header, bgr, est_optical, normal_optical, sigmaZ, u0, v0)
            return

        depth_patch = bilateral_depth(depth_patch)

        # ------------------------
        # Plane fitting
        # ------------------------
        us = np.arange(u1, u2+1, dtype=np.float32)
        vs = np.arange(v1, v2+1, dtype=np.float32)
        UU2, VV2 = np.meshgrid(us, vs)
        Z = depth_patch

        mask_gate = None
        for gate in (0.05, 0.08, 0.12):
            mask_gate = np.isfinite(Z) & (Z > 0) & (np.abs(Z - z_approx) <= gate)
            if np.any(mask_gate):
                break

        if not np.any(mask_gate):
            est_optical, normal_optical, sigmaZ = self._ray_at_depth(
                u0, v0, z_approx, fx, fy, cx, cy, sigmaZ=0.03)
            self._publish_all(header, bgr, est_optical, normal_optical, sigmaZ, u0, v0)
            return

        valid = mask_gate & (Z >= self.z_min) & (Z <= self.z_max)
        if not np.any(valid):
            est_optical, normal_optical, sigmaZ = self._ray_at_depth(
                u0, v0, z_approx, fx, fy, cx, cy, sigmaZ=0.02)
            self._publish_all(header, bgr, est_optical, normal_optical, sigmaZ, u0, v0)
            return

        uu = UU2[valid]; vv = VV2[valid]; zz = Z[valid]
        X = (uu - cx) * zz / fx
        Y = (vv - cy) * zz / fy
        XYZ = np.stack([X, Y, zz], axis=1)

        n, d, inl = fit_plane_ransac(XYZ,
                                    thresh=self.ransac_thresh,
                                    max_iters=150,
                                    min_inliers=50)

        if n is None:
            Z0 = float(np.median(zz))
            est_optical = np.array([(u0 - cx)*Z0/fx, (v0 - cy)*Z0/fy, Z0], dtype=np.float32)
            normal_optical = np.array([0,0,1], dtype=np.float32)
            sigmaZ = float(np.std(zz)) if zz.size > 1 else 0.01
        else:
            ray_dir = np.array([(u0 - cx)/fx, (v0 - cy)/fy, 1.0], dtype=np.float64)
            ray_dir /= np.linalg.norm(ray_dir)
            denom = float(np.dot(n, ray_dir))
            if abs(denom) < 1e-9:
                Z0 = float(np.median(zz))
                est_optical = np.array([(u0 - cx)*Z0/fx, (v0 - cy)*Z0/fy, Z0], dtype=np.float32)
                normal_optical = n.astype(np.float32)
                sigmaZ = float(np.std(zz)) if zz.size > 1 else 0.01
            else:
                t = -d / denom
                est_optical = (t * ray_dir).astype(np.float32)
                normal_optical = n.astype(np.float32)
                resid = np.abs((XYZ[inl] @ n + d)) if np.any(inl) else np.abs((XYZ @ n + d))
                sigmaZ = float(np.std(resid)) if resid.size > 3 else 0.003

        # ------------------------
        # Final publish
        # ------------------------
        # self.get_logger().info("\Finish detection and start to publish...\n")
        self._publish_all(header, bgr, est_optical, normal_optical, sigmaZ, u0, v0)


    def _publish_all(self, msg, bgr, est_optical, normal_optical, sigmaZ, u0, v0):
        # Covariance (diag approx via Jacobian)
        # optical_frame = self._optical_frame_name(self.caminfo.header.frame_id)

        # self.get_logger().info("\nPUBLISHING...\n")

        optical_frame =self.optical
        K = self.caminfo.k
        fx = float(K[0])
        fy = float(K[4])
        cx, cy = float(K[2]), float(K[5])

        u_c = float(u0 - cx)
        v_c = float(v0 - cy)
        J = np.array([[est_optical[2]/fx, 0.0, u_c/fx],
                      [0.0, est_optical[2]/fy, v_c/fy],
                      [0.0, 0.0, 1.0]], dtype=np.float64)
        Sigma_img = np.diag([self.sigma_px**2, self.sigma_px**2, sigmaZ**2])
        Sigma_xyz = J @ Sigma_img @ J.T
        #self.get_logger().info(f"[COV] sigma_px={self.sigma_px:.3f} px, sigmaZ≈{sigmaZ*1000:.1f} mm, diag_xyz=({Sigma_xyz[0,0]:.6f},{Sigma_xyz[1,1]:.6f},{Sigma_xyz[2,2]:.6f})")

        # # Header stamped in OPTICAL frame (REP-103)
        # header_optical = Header()

        # header_optical.stamp = msg.header.stamp

        # header_optical.frame_id = optical_frame

        pt_optical = PointStamped()

        # pt_optical.header = header_optical
        pt_optical.point = Point(x=float(est_optical[0]), y=float(est_optical[1]), z=float(est_optical[2]))
        self.pub_pt_cam.publish(pt_optical)

        # pose_ = Pose()
        # pose_.position = Point(x=float(est_optical[0]), y=float(est_optical[1]), z=float(est_optical[2]))
        # pose_.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)  
        # self.pub_pose.publish(pose_)

        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = msg.stamp           # Same timestamp
        pose_stamped.header.frame_id = self.optical       # Camera frame
        pose_stamped.pose.position = Point(
            x=float(est_optical[0]),
            y=float(est_optical[1]),
            z=float(est_optical[2])
        )
        pose_stamped.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)  # Default orientation
        self.pub_pose.publish(pose_stamped)
        
        
        # pwc.header = header_optical
        # self.get_logger().info("it is found 4head7777770!")

        # pwc.pose.pose = Pose()
        # pwc.pose.pose.position = Point(x=float(est_optical[0]), y=float(est_optical[1]), z=float(est_optical[2]))
        # pwc.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        # cov = np.zeros((6, 6), dtype=np.float64)
        # cov[:3, :3] = Sigma_xyz
        # pwc.pose.covariance = cov.reshape(-1).tolist()


        # self.pub_pose_cov.publish(pwc)


        # pose_stamped = PoseStamped()
        # pose_stamped.header = pwc.header
        # pose_stamped.pose = pwc.pose.pose
        # self.get_logger().info("it is found 7hedea770!")

        # m = Marker()
        # # m.header = header_optical
        # m.ns = "bolt_est"
        # m.id = 0
        # m.type = Marker.SPHERE
        # m.action = Marker.ADD
        # m.pose.position = Point(x=float(est_optical[0]), y=float(est_optical[1]), z=float(est_optical[2]))
        # m.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        # m.scale.x = m.scale.y = m.scale.z = 0.02
        # m.color.r, m.color.g, m.color.b, m.color.a = (0.0, 1.0, 0.0, 1.0)
        # self.pub_marker.publish(m)

        # m2 = Marker()
        # # m2.header = header_optical
        # m2.ns = "bolt_est"
        # m2.id = 1
        # m2.type = Marker.ARROW
        # m2.action = Marker.ADD
        # p_end = est_optical + 0.05 * normal_optical
        # m2.points = [
        #     Point(x=float(est_optical[0]), y=float(est_optical[1]), z=float(est_optical[2])),
        #     Point(x=float(p_end[0]), y=float(p_end[1]), z=float(p_end[2]))
        # ]
        # m2.scale.x = 0.005
        # m2.scale.y = 0.01
        # m2.scale.z = 0.01
        # m2.color.r, m2.color.g, m2.color.b, m2.color.a = (0.0, 0.5, 1.0, 1.0)
        # self.pub_marker.publish(m2)

        # Overlay
        # cv2.circle(bgr, (int(round(u0)), int(round(v0))), 5, (0, 0, 255), 2)
        # cv2.putText(bgr, f"Zσ~{sigmaZ*1000:.1f}mm", (max(0, int(u0)-40), min(bgr.shape[0]-5, int(v0)+18)),
        #             cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
        # cv2.putText(bgr, f"frame={header_optical.frame_id}", (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        self.pub_img.publish(self.bridge.cv2_to_imgmsg(bgr, encoding="bgr8"))
        # self.get_logger().info("after publish")

    def run_detection(self):

        # Run the detection pipeline
        try:
            self.run_detection_pipeline(
                self.latest_rgb_bgr,
                self.latest_rgb_header
            )
            self.get_logger().info("DETECTION RUNNING")
        except Exception as e:
            self.get_logger().error(f"DETECTION FAILED: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = Lettuce3DNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
