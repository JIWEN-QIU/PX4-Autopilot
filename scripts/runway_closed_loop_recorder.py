#!/usr/bin/env python3
from __future__ import annotations

import csv
from pathlib import Path
import re
import time

import rospy
from std_msgs.msg import Bool, Float32, String


REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_OUTPUT_DIR = REPO_ROOT / "fixed_wing_vm_bundle_20260416" / "outputs" / "closed_loop_logs"


TOPICS: list[tuple[str, str, str]] = [
    ("vision_valid", "bool", "/runway_vision/interface_valid"),
    ("ctrl_valid", "bool", "/runway_ground_align_controller/controller_valid"),
    ("timed_out", "bool", "/runway_ground_align_controller/vision_timed_out"),
    ("assist_active", "bool", "/runway_ground_motion_assist/active"),
    ("align_hold", "bool", "/runway_ground_motion_assist/align_hold_active"),
    ("startup_boost", "bool", "/runway_ground_motion_assist/startup_boost_active"),
    ("startup_armed", "bool", "/runway_ground_motion_assist/startup_boost_armed"),
    ("startup_bal", "bool", "/runway_ground_align_controller/startup_balance_active"),
    ("large_err", "bool", "/runway_ground_align_controller/large_error_mode_active"),
    ("conv_protect", "bool", "/runway_ground_align_controller/convergence_protect_active"),
    ("head_prio", "bool", "/runway_ground_align_controller/heading_priority_active"),
    ("lat_center_trusted", "bool", "/runway_vision/lateral_center_trusted"),
    ("zero_lat_susp", "bool", "/runway_vision/near_lateral_zero_suspicious"),
    ("far_two_side", "bool", "/runway_vision/far_two_side_support"),
    ("hold_blk_lat", "bool", "/runway_ground_align_controller/hold_blocked_untrusted_lateral"),
    ("center_hold", "bool", "/runway_ground_align_controller/center_hold_active"),
    ("straight_ready", "bool", "/runway_ground_align_controller/straight_hold_ready"),
    ("straight_hold", "bool", "/runway_ground_align_controller/straight_hold_active"),
    ("straight_lat_ready", "bool", "/runway_ground_align_controller/straight_hold_lateral_ready"),
    ("straight_head_ready", "bool", "/runway_ground_align_controller/straight_hold_heading_ready"),
    ("straight_blk_start", "bool", "/runway_ground_align_controller/straight_hold_blocked_startup"),
    ("straight_blk_center", "bool", "/runway_ground_align_controller/straight_hold_blocked_center"),
    ("saturated", "bool", "/runway_ground_align_controller/saturated"),
    ("rate_limited", "bool", "/runway_ground_align_controller/rate_limited"),
    ("flip_blocked", "bool", "/runway_ground_align_controller/sign_flip_blocked"),
    ("head_deg", "float", "/runway_vision/heading_error_deg"),
    ("lat_hw", "float", "/runway_vision/lateral_error_runway_half_width"),
    ("conf", "float", "/runway_vision/confidence"),
    ("geom_src", "string", "/runway_vision/geometry_source"),
    ("lat_src", "string", "/runway_vision/lateral_source"),
    ("infer_ms", "float", "/runway_vision/inference_ms"),
    ("img_age_ms", "float", "/runway_vision/image_age_ms"),
    ("pipe_ms", "float", "/runway_vision/pipeline_latency_ms"),
    ("center_scale", "float", "/runway_ground_align_controller/near_center_scale"),
    ("h_gain", "float", "/runway_ground_align_controller/heading_gain_scale"),
    ("l_gain", "float", "/runway_ground_align_controller/lateral_gain_scale"),
    ("lat_i_term", "float", "/runway_ground_align_controller/lateral_integral_term"),
    ("lat_i_state", "float", "/runway_ground_align_controller/lateral_integral_state"),
    ("head_used", "float", "/runway_ground_align_controller/heading_error_used_deg"),
    ("lat_used", "float", "/runway_ground_align_controller/lateral_error_used"),
    ("lat_ctrl", "float", "/runway_ground_align_controller/lateral_error_control"),
    ("head_term_raw", "float", "/runway_ground_align_controller/heading_term_raw"),
    ("head_term", "float", "/runway_ground_align_controller/heading_term"),
    ("lat_term", "float", "/runway_ground_align_controller/lateral_term"),
    ("raw", "float", "/runway_ground_align_controller/steer_cmd_raw"),
    ("scaled", "float", "/runway_ground_align_controller/steer_cmd_scaled"),
    ("limited", "float", "/runway_ground_align_controller/steer_cmd_limited"),
    ("filtered", "float", "/runway_ground_align_controller/steer_cmd_filtered"),
    ("cmd", "float", "/runway_ground_align_controller/steer_cmd"),
    ("straight_hdg_cmd", "float", "/runway_ground_align_controller/straight_hold_heading_cmd"),
    ("conv_ratio", "float", "/runway_ground_align_controller/convergence_allowed_heading_ratio"),
    ("steer_used", "float", "/runway_ground_motion_assist/steer_used"),
    ("yaw_deg_s", "float", "/runway_ground_motion_assist/yaw_rate_cmd_deg_s"),
    ("speed_mps", "float", "/runway_ground_motion_assist/speed_cmd_mps"),
    ("speed_scale", "float", "/runway_ground_motion_assist/speed_scale"),
    ("boost_scale", "float", "/runway_ground_motion_assist/startup_boost_scale"),
]


class SampleValue:
    def __init__(self, value_type: str) -> None:
        self.value_type = value_type
        self.value: float | bool | str | None = None
        self.timestamp: float | None = None

    def update(self, value: float | bool | str) -> None:
        self.value = value
        self.timestamp = time.time()

    def age(self, now: float) -> float | None:
        if self.timestamp is None:
            return None
        return float(now - self.timestamp)

    def csv_value(self) -> str:
        if self.value is None:
            return ""
        if self.value_type == "bool":
            return "1" if bool(self.value) else "0"
        if self.value_type == "float":
            return f"{float(self.value):.6g}"
        return str(self.value)


def _sanitize_label(label: str) -> str:
    safe = re.sub(r"[^A-Za-z0-9_.-]+", "_", label.strip())
    return safe.strip("._-") or "run"


def _default_output_path(label: str) -> Path:
    timestamp = time.strftime("%Y%m%d_%H%M%S")
    return DEFAULT_OUTPUT_DIR / f"{timestamp}_{_sanitize_label(label)}.csv"


class RunwayClosedLoopRecorder:
    def __init__(self) -> None:
        self.rate_hz = float(rospy.get_param("~rate_hz", 10.0))
        self.label = str(rospy.get_param("~label", "run"))
        self.duration_sec = float(rospy.get_param("~duration_sec", 0.0))
        self.stale_timeout_sec = float(rospy.get_param("~stale_timeout_sec", 1.0))
        self.flush_every_rows = max(1, int(rospy.get_param("~flush_every_rows", 10)))

        output_param = str(rospy.get_param("~output", "")).strip()
        self.output_path = Path(output_param).expanduser() if output_param else _default_output_path(self.label)
        if not self.output_path.is_absolute():
            self.output_path = (REPO_ROOT / self.output_path).resolve()
        self.output_path.parent.mkdir(parents=True, exist_ok=True)

        self.values = {name: SampleValue(value_type) for name, value_type, _topic in TOPICS}
        for name, value_type, topic in TOPICS:
            if value_type == "bool":
                rospy.Subscriber(topic, Bool, self._bool_cb, callback_args=name, queue_size=1)
            elif value_type == "float":
                rospy.Subscriber(topic, Float32, self._float_cb, callback_args=name, queue_size=1)
            else:
                rospy.Subscriber(topic, String, self._string_cb, callback_args=name, queue_size=1)

        self.start_time = time.time()
        self.row_count = 0
        self.file_handle = self.output_path.open("w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self.file_handle, fieldnames=self._fieldnames())
        self.writer.writeheader()

        rospy.on_shutdown(self._close)
        self.timer = rospy.Timer(rospy.Duration(1.0 / max(self.rate_hz, 1e-3)), self.timer_cb)
        rospy.loginfo(
            "runway_closed_loop_recorder writing %s at %.1f Hz label=%s duration=%.1fs",
            self.output_path,
            self.rate_hz,
            self.label,
            self.duration_sec,
        )

    def _fieldnames(self) -> list[str]:
        return [
            "timestamp",
            "elapsed_s",
            "label",
            "stale_keys",
            *[name for name, _value_type, _topic in TOPICS],
        ]

    def _bool_cb(self, msg: Bool, key: str) -> None:
        self.values[key].update(bool(msg.data))

    def _float_cb(self, msg: Float32, key: str) -> None:
        self.values[key].update(float(msg.data))

    def _string_cb(self, msg: String, key: str) -> None:
        self.values[key].update(str(msg.data))

    def timer_cb(self, _event: rospy.timer.TimerEvent) -> None:
        now = time.time()
        elapsed = now - self.start_time
        stale_keys = [
            key
            for key, value in self.values.items()
            if value.age(now) is None or value.age(now) > self.stale_timeout_sec
        ]
        row = {
            "timestamp": f"{now:.6f}",
            "elapsed_s": f"{elapsed:.3f}",
            "label": self.label,
            "stale_keys": ",".join(stale_keys),
        }
        row.update({key: value.csv_value() for key, value in self.values.items()})
        self.writer.writerow(row)
        self.row_count += 1
        if self.row_count % self.flush_every_rows == 0:
            self.file_handle.flush()

        if self.duration_sec > 0.0 and elapsed >= self.duration_sec:
            rospy.signal_shutdown("recording duration reached")

    def _close(self) -> None:
        if self.file_handle.closed:
            return
        self.file_handle.flush()
        self.file_handle.close()
        rospy.loginfo("runway_closed_loop_recorder wrote %d rows to %s", self.row_count, self.output_path)


def main() -> None:
    rospy.init_node("runway_closed_loop_recorder")
    RunwayClosedLoopRecorder()
    rospy.spin()


if __name__ == "__main__":
    main()
