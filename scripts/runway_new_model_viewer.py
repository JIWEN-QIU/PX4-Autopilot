#!/usr/bin/python3
from __future__ import annotations

import threading
import time

from cv_bridge import CvBridge, CvBridgeError
import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String

from runway_inference import RunwayInferenceConfig, RunwayInferenceEngine


class RunwayNewModelViewer:
    def __init__(self) -> None:
        self.bridge = CvBridge()
        self.image_topic = str(rospy.get_param("~image_topic", "/front_camera/image_raw"))
        self.max_fps = float(rospy.get_param("~max_fps", 5.0))
        self.publish_overlay = bool(rospy.get_param("~publish_overlay", True))
        self.publish_mask = bool(rospy.get_param("~publish_mask", True))

        cfg = RunwayInferenceConfig(
            checkpoint_path=str(rospy.get_param("~checkpoint", "/mnt/hgfs/vm_share/best.pt")),
            config_path=self._optional_str_param("~config"),
            device=self._optional_str_param("~device"),
            threshold=self._optional_float_param("~threshold"),
            mask_cleaning=str(rospy.get_param("~mask_cleaning", "bottom_anchor")),
            mask_anchor_row_ratio=float(rospy.get_param("~mask_anchor_row_ratio", 0.65)),
            mask_bottom_row_ratio=float(rospy.get_param("~mask_bottom_row_ratio", 0.98)),
            temporal_smoothing=bool(rospy.get_param("~temporal_smoothing", False)),
            control_row_ratio=float(rospy.get_param("~control_row_ratio", 0.82)),
            search_radius=int(rospy.get_param("~search_radius", 16)),
            prefer_observed_span_for_lateral=bool(
                rospy.get_param("~prefer_observed_span_for_lateral", True)
            ),
        )
        self.engine = RunwayInferenceEngine(cfg)

        self.pending_lock = threading.Lock()
        self.pending_msg: Image | None = None
        self.pending_frame_bgr = None
        self.running = True
        self.last_accept_time = 0.0

        self.overlay_pub = rospy.Publisher("~overlay_image", Image, queue_size=1) if self.publish_overlay else None
        self.mask_pub = rospy.Publisher("~debug_mask", Image, queue_size=1) if self.publish_mask else None
        self.inference_ms_pub = rospy.Publisher("~inference_ms", Float32, queue_size=1)
        self.heading_pub = rospy.Publisher("~heading_error_deg", Float32, queue_size=1)
        self.lateral_pub = rospy.Publisher("~lateral_error_runway_half_width", Float32, queue_size=1)
        self.confidence_pub = rospy.Publisher("~confidence", Float32, queue_size=1)
        self.geometry_source_pub = rospy.Publisher("~geometry_source", String, queue_size=1)
        self.lateral_source_pub = rospy.Publisher("~lateral_source", String, queue_size=1)

        self.image_sub = rospy.Subscriber(
            self.image_topic,
            Image,
            self.image_callback,
            queue_size=1,
            buff_size=2**24,
            tcp_nodelay=True,
        )
        self.worker = threading.Thread(target=self.worker_loop, daemon=True)
        self.worker.start()
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo(
            "runway_new_model_viewer listening on %s, publishing overlay on %s/overlay_image",
            self.image_topic,
            rospy.get_name(),
        )

    def image_callback(self, msg: Image) -> None:
        if not self.should_accept_frame():
            return
        try:
            frame_bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            rospy.logwarn_throttle(5.0, "cv_bridge conversion failed: %s", exc)
            return

        with self.pending_lock:
            self.pending_msg = msg
            self.pending_frame_bgr = frame_bgr

    def worker_loop(self) -> None:
        while self.running and not rospy.is_shutdown():
            msg = None
            frame_bgr = None
            with self.pending_lock:
                if self.pending_msg is not None and self.pending_frame_bgr is not None:
                    msg = self.pending_msg
                    frame_bgr = self.pending_frame_bgr
                    self.pending_msg = None
                    self.pending_frame_bgr = None

            if msg is None or frame_bgr is None:
                time.sleep(0.002)
                continue

            try:
                result = self.engine.infer(frame_bgr)
            except Exception as exc:  # pragma: no cover - ROS runtime guard
                rospy.logerr_throttle(2.0, "new model runway inference failed: %s", exc)
                self.engine.reset_temporal_state()
                continue

            self.publish_result(msg, result)

    def publish_result(self, msg: Image, result: dict[str, object]) -> None:
        if self.overlay_pub is not None and result.get("overlay_bgr") is not None:
            overlay_msg = self.bridge.cv2_to_imgmsg(result["overlay_bgr"], encoding="bgr8")
            overlay_msg.header = msg.header
            self.overlay_pub.publish(overlay_msg)

        if self.mask_pub is not None and result.get("mask") is not None:
            mask_msg = self.bridge.cv2_to_imgmsg(result["mask"], encoding="mono8")
            mask_msg.header = msg.header
            self.mask_pub.publish(mask_msg)

        timing = result.get("timing") or {}
        control = result.get("control") or {}
        self.inference_ms_pub.publish(Float32(float(timing.get("inference_ms", 0.0))))
        self.heading_pub.publish(Float32(self.to_float(control.get("heading_error_deg"))))
        self.lateral_pub.publish(Float32(self.to_float(control.get("lateral_error_runway_half_width"))))
        self.confidence_pub.publish(Float32(float(control.get("confidence", 0.0))))
        self.geometry_source_pub.publish(String(str(control.get("geometry_source") or "")))
        self.lateral_source_pub.publish(String(str(control.get("lateral_source") or "")))

    def should_accept_frame(self) -> bool:
        if self.max_fps <= 0.0:
            return True
        now = time.time()
        if now - self.last_accept_time < 1.0 / self.max_fps:
            return False
        self.last_accept_time = now
        return True

    def shutdown(self) -> None:
        self.running = False

    def _optional_str_param(self, name: str) -> str | None:
        if not rospy.has_param(name):
            return None
        value = rospy.get_param(name)
        if value in (None, ""):
            return None
        return str(value)

    def _optional_float_param(self, name: str) -> float | None:
        if not rospy.has_param(name):
            return None
        value = rospy.get_param(name)
        if value in (None, ""):
            return None
        return float(value)

    def to_float(self, value: object) -> float:
        if value is None:
            return float("nan")
        return float(value)


def main() -> None:
    rospy.init_node("runway_new_model_viewer")
    RunwayNewModelViewer()
    rospy.spin()


if __name__ == "__main__":
    main()
