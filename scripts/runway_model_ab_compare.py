#!/usr/bin/python3
from __future__ import annotations

import threading
import time
from typing import Any

from cv_bridge import CvBridge, CvBridgeError
import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String

from runway_inference import RunwayInferenceConfig, RunwayInferenceEngine


class RunwayModelABCompare:
    def __init__(self) -> None:
        self.bridge = CvBridge()
        self.image_topic = str(rospy.get_param("~image_topic", "/front_camera/image_raw"))
        self.max_fps = float(rospy.get_param("~max_fps", 1.0))

        old_checkpoint = str(
            rospy.get_param(
                "~old_checkpoint",
                "/home/raychill/PX4-Autopilot/fixed_wing_vm_bundle_20260416/"
                "outputs/runway_unet_baseline/all_data/20260416_005032/checkpoints/best_old.pt",
            )
        )
        new_checkpoint = str(
            rospy.get_param(
                "~new_checkpoint",
                "/home/raychill/PX4-Autopilot/fixed_wing_vm_bundle_20260416/"
                "outputs/runway_unet_baseline/all_data/20260416_005032/checkpoints/best.pt",
            )
        )
        device = self._optional_str_param("~device") or "cpu"

        common_cfg = {
            "device": device,
            "threshold": self._optional_float_param("~threshold"),
            "mask_cleaning": str(rospy.get_param("~mask_cleaning", "bottom_anchor")),
            "mask_anchor_row_ratio": float(rospy.get_param("~mask_anchor_row_ratio", 0.65)),
            "mask_bottom_row_ratio": float(rospy.get_param("~mask_bottom_row_ratio", 0.98)),
            "temporal_smoothing": bool(rospy.get_param("~temporal_smoothing", False)),
            "control_row_ratio": float(rospy.get_param("~control_row_ratio", 0.82)),
            "search_radius": int(rospy.get_param("~search_radius", 16)),
            "prefer_observed_span_for_lateral": bool(
                rospy.get_param("~prefer_observed_span_for_lateral", True)
            ),
        }
        self.old_engine = RunwayInferenceEngine(
            RunwayInferenceConfig(checkpoint_path=old_checkpoint, **common_cfg)
        )
        self.new_engine = RunwayInferenceEngine(
            RunwayInferenceConfig(checkpoint_path=new_checkpoint, **common_cfg)
        )

        self.pending_lock = threading.Lock()
        self.pending_msg: Image | None = None
        self.pending_frame_bgr = None
        self.last_accept_time = 0.0
        self.running = True

        self.old_overlay_pub = rospy.Publisher("~old_overlay_image", Image, queue_size=1)
        self.new_overlay_pub = rospy.Publisher("~new_overlay_image", Image, queue_size=1)
        self.old_mask_pub = rospy.Publisher("~old_debug_mask", Image, queue_size=1)
        self.new_mask_pub = rospy.Publisher("~new_debug_mask", Image, queue_size=1)
        self.summary_pub = rospy.Publisher("~summary", String, queue_size=1)
        self.old_pipeline_ms_pub = rospy.Publisher("~old_pipeline_ms", Float32, queue_size=1)
        self.new_pipeline_ms_pub = rospy.Publisher("~new_pipeline_ms", Float32, queue_size=1)
        self.delta_heading_pub = rospy.Publisher("~delta_heading_deg", Float32, queue_size=1)
        self.delta_lateral_pub = rospy.Publisher("~delta_lateral_hw", Float32, queue_size=1)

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
        rospy.loginfo("runway_model_ab_compare listening on %s at %.2f fps", self.image_topic, self.max_fps)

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
                old_start = time.perf_counter()
                old_result = self.old_engine.infer(frame_bgr)
                old_ms = 1000.0 * (time.perf_counter() - old_start)
                new_start = time.perf_counter()
                new_result = self.new_engine.infer(frame_bgr)
                new_ms = 1000.0 * (time.perf_counter() - new_start)
            except Exception as exc:  # pragma: no cover - ROS runtime guard
                rospy.logerr_throttle(2.0, "A/B inference failed: %s", exc)
                self.old_engine.reset_temporal_state()
                self.new_engine.reset_temporal_state()
                continue

            self.publish_debug_images(msg, old_result, new_result)
            self.publish_summary(old_result, new_result, old_ms, new_ms)

    def publish_debug_images(self, msg: Image, old_result: dict[str, Any], new_result: dict[str, Any]) -> None:
        old_overlay = self.bridge.cv2_to_imgmsg(old_result["overlay_bgr"], encoding="bgr8")
        old_overlay.header = msg.header
        self.old_overlay_pub.publish(old_overlay)

        new_overlay = self.bridge.cv2_to_imgmsg(new_result["overlay_bgr"], encoding="bgr8")
        new_overlay.header = msg.header
        self.new_overlay_pub.publish(new_overlay)

        old_mask = self.bridge.cv2_to_imgmsg(old_result["mask"], encoding="mono8")
        old_mask.header = msg.header
        self.old_mask_pub.publish(old_mask)

        new_mask = self.bridge.cv2_to_imgmsg(new_result["mask"], encoding="mono8")
        new_mask.header = msg.header
        self.new_mask_pub.publish(new_mask)

    def publish_summary(
        self,
        old_result: dict[str, Any],
        new_result: dict[str, Any],
        old_ms: float,
        new_ms: float,
    ) -> None:
        old_control = old_result["control"]
        new_control = new_result["control"]
        old_heading = self.to_float(old_control.get("heading_error_deg"))
        new_heading = self.to_float(new_control.get("heading_error_deg"))
        old_lateral = self.to_float(old_control.get("lateral_error_runway_half_width"))
        new_lateral = self.to_float(new_control.get("lateral_error_runway_half_width"))

        delta_heading = new_heading - old_heading
        delta_lateral = new_lateral - old_lateral
        self.old_pipeline_ms_pub.publish(Float32(float(old_ms)))
        self.new_pipeline_ms_pub.publish(Float32(float(new_ms)))
        self.delta_heading_pub.publish(Float32(float(delta_heading)))
        self.delta_lateral_pub.publish(Float32(float(delta_lateral)))

        summary = (
            f"old: ms={old_ms:.1f} valid={int(bool(old_control.get('interface_valid')))} "
            f"head={old_heading:+.3f} lat={old_lateral:+.3f} "
            f"geom={old_control.get('geometry_source') or '--'} "
            f"lat_src={old_control.get('lateral_source') or '--'} "
            f"conf={float(old_control.get('confidence') or 0.0):.3f} | "
            f"new: ms={new_ms:.1f} valid={int(bool(new_control.get('interface_valid')))} "
            f"head={new_heading:+.3f} lat={new_lateral:+.3f} "
            f"geom={new_control.get('geometry_source') or '--'} "
            f"lat_src={new_control.get('lateral_source') or '--'} "
            f"conf={float(new_control.get('confidence') or 0.0):.3f} | "
            f"delta: head={delta_heading:+.3f} lat={delta_lateral:+.3f}"
        )
        self.summary_pub.publish(String(summary))
        rospy.loginfo_throttle(0.5, summary)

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
    rospy.init_node("runway_model_ab_compare")
    RunwayModelABCompare()
    rospy.spin()


if __name__ == "__main__":
    main()
