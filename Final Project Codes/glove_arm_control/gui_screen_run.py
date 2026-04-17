"""
File: gui_screen_run.py
Project: Robotic Arm + Smart Glove
Authors: Shaked Ganah and Shahar Kanias

Description:
    Main control screen for the arm.

    It supports:
    1. manual mode for direct joint control
    2. glove mode for live gesture control

Main responsibilities:
    - Show live glove packet data
    - Show live arm feedback (@CUR)
    - Send control commands through the backend
    - Enforce local run-state and gating rules
    - Manage all screen loops using named after() jobs

Notes:
    - Logs are written only to the local RUN screen log box.
    - Named after() jobs are used to avoid duplicated loop scheduling.
    - Command sending is rate-limited to reduce unnecessary serial traffic.
"""

from __future__ import annotations

import time
import tkinter as tk
from typing import TYPE_CHECKING, Optional, Dict, Any, Tuple

import customtkinter as ctk

from gui_v1_main import ScreenBase

if TYPE_CHECKING:
    from gui_v1_main import ArmGloveApp


class RunScreen(ScreenBase):
    # ----------------------------
    # Loop timing
    # ----------------------------
    PKT_POLL_MS = 40
    UI_REFRESH_MS = 200
    CTRL_LOOP_MS = 60
    MANUAL_HOLD_MS = 120
    UNLOCK_TICK_MS = 80
    # ----------------------------
    # Command rate limiting
    # ----------------------------
    SEND_MIN_PERIOD_SEC = 0.08
    SEND_FORCE_PERIOD_SEC = 0.60

    # ----------------------------
    # Watchdog timeouts
    # ----------------------------
    GLOVE_TIMEOUT_SEC = 0.5
    ARM_TIMEOUT_MS = 2500

    # ----------------------------
    # Neutral-hold thresholds
    # ----------------------------
    UNLOCK_TIMEOUT_SEC = 12.0
    UNLOCK_HOLD_SEC = 3.0

    def __init__(self, master: tk.Misc, app: "ArmGloveApp") -> None:
        super().__init__(master, app)

        # Named after() jobs
        self._jobs: Dict[str, str] = {}
        self._loops_running = False

        # UI colors
        self._active_btn_color = "#1f6aa5"
        self._inactive_btn_color = "transparent"

        # Latest glove packet cache
        self._last_pkt: Optional[dict] = None
        self._last_pkt_ts: float = 0.0

        # Neutral-hold state
        self._unlock_active = False
        self._unlock_state = 0
        self._unlock_t0 = 0.0
        self._unlock_zero_t0 = 0.0

        # Manual hold state
        self._manual_hold_active = False
        self._manual_hold_joint = 0
        self._manual_hold_value = 0

        # Processing objects
        self._proc = None
        self._steady = None

        # Command tracking
        self._last_sent_cmd: Optional[Tuple[int, int, int, int, int, int]] = None
        self._last_sent_ts: float = 0.0
        self._last_same_sent_ts: float = 0.0

        # Log de-duplication
        self._last_log_msg: Optional[str] = None
        self._last_log_ts: float = 0.0

        # Last command shown in UI
        self._last_cmd_ui: Optional[Tuple[int, int, int, int, int, int]] = None
        self._arm_loss_handled = False

        # ----------------------------
        # Main layout
        # ----------------------------
        self.grid_columnconfigure(0, weight=1)
        self.grid_rowconfigure(0, weight=0)
        self.grid_rowconfigure(1, weight=1)

        # Header
        header = ctk.CTkFrame(self, corner_radius=12)
        header.grid(row=0, column=0, padx=18, pady=(18, 10), sticky="ew")
        header.grid_columnconfigure(0, weight=1)

        ctk.CTkLabel(
            header,
            text="RUN",
            font=ctk.CTkFont(size=20, weight="bold"),
        ).grid(row=0, column=0, padx=14, pady=(10, 2), sticky="w")

        self.lbl_hint = ctk.CTkLabel(
            header,
            text="Connect, calibrate, hold neutral, press START, then switch to GLOVE.",
            justify="left",
        )
        self.lbl_hint.grid(row=1, column=0, padx=14, pady=(0, 8), sticky="w")

        # Scrollable content
        self.content = ctk.CTkScrollableFrame(self, corner_radius=12)
        self.content.grid(row=1, column=0, padx=18, pady=(0, 18), sticky="nsew")
        self.content.grid_columnconfigure(0, weight=2)
        self.content.grid_columnconfigure(1, weight=1)

        # ----------------------------
        # Left side: controls
        # ----------------------------
        left = ctk.CTkFrame(self.content, corner_radius=12)
        left.grid(row=0, column=0, padx=(12, 8), pady=12, sticky="nsew")
        left.grid_columnconfigure(0, weight=1)

        # Top control row
        topbar = ctk.CTkFrame(left, corner_radius=10)
        topbar.grid(row=0, column=0, padx=14, pady=(14, 10), sticky="ew")
        topbar.grid_columnconfigure((0, 1, 2, 3), weight=1)

        self.btn_manual = ctk.CTkButton(topbar, text="MANUAL", command=lambda: self._set_mode("MANUAL"))
        self.btn_glove = ctk.CTkButton(topbar, text="GLOVE", command=lambda: self._set_mode("GLOVE"))
        self.btn_start = ctk.CTkButton(topbar, text="START", command=self._arm_start)
        self.btn_park = ctk.CTkButton(topbar, text="PARK", command=self._arm_park)

        self.btn_manual.grid(row=0, column=0, padx=8, pady=10, sticky="ew")
        self.btn_glove.grid(row=0, column=1, padx=8, pady=10, sticky="ew")
        self.btn_start.grid(row=0, column=2, padx=8, pady=10, sticky="ew")
        self.btn_park.grid(row=0, column=3, padx=8, pady=10, sticky="ew")

        # Control row
        safety = ctk.CTkFrame(left, corner_radius=10)
        safety.grid(row=1, column=0, padx=14, pady=(0, 10), sticky="ew")
        safety.grid_columnconfigure((0, 1, 2), weight=1)

        self.btn_hold = ctk.CTkButton(safety, text="HOLD", command=self._arm_hold)
        self.btn_stop = ctk.CTkButton(
            safety,
            text="STOP",
            fg_color="#B00020",
            hover_color="#8A0019",
            command=self._stop_everything,
        )
        self.btn_unlock = ctk.CTkButton(safety, text="ENABLE", command=self._start_unlock)

        self.btn_hold.grid(row=0, column=0, padx=8, pady=10, sticky="ew")
        self.btn_stop.grid(row=0, column=1, padx=8, pady=10, sticky="ew")
        self.btn_unlock.grid(row=0, column=2, padx=8, pady=10, sticky="ew")

        # Manual mode info
        manual_box = ctk.CTkFrame(left, corner_radius=10)
        manual_box.grid(row=2, column=0, padx=14, pady=(0, 14), sticky="ew")
        manual_box.grid_columnconfigure(0, weight=1)

        ctk.CTkLabel(
            manual_box,
            text=(
                "Manual control:\n"
                "- Hold -1 or +1 to move\n"
                "- Release to stop\n"
                "- Press START first"
            ),
            justify="left",
        ).grid(row=0, column=0, padx=12, pady=(12, 6), sticky="w")

        self.lbl_manual_gate = ctk.CTkLabel(manual_box, text="Manual: -", anchor="w", justify="left")
        self.lbl_manual_gate.grid(row=1, column=0, padx=12, pady=(0, 10), sticky="ew")

        # Joint controls
        self.joints_scroll = ctk.CTkScrollableFrame(left, corner_radius=10, height=360)
        self.joints_scroll.grid(row=3, column=0, padx=14, pady=(0, 14), sticky="nsew")
        self.joints_scroll.grid_columnconfigure(0, weight=1)

        self._btns_manual: list[ctk.CTkButton] = []
        self._make_joint_row(self.joints_scroll, 0, "BASE", 0)
        self._make_joint_row(self.joints_scroll, 1, "PITCH", 1)
        self._make_joint_row(self.joints_scroll, 2, "ROLL", 2)
        self._make_joint_row(self.joints_scroll, 3, "JOINT 1", 3)
        self._make_joint_row(self.joints_scroll, 4, "JOINT 2", 4)
        self._make_joint_row(self.joints_scroll, 5, "GRIPPER", 5)

        # ----------------------------
        # Right side: status / live data / log
        # ----------------------------
        right = ctk.CTkFrame(self.content, corner_radius=12)
        right.grid(row=0, column=1, padx=(8, 12), pady=12, sticky="nsew")
        right.grid_columnconfigure(0, weight=1)

        ctk.CTkLabel(
            right,
            text="System Status",
            font=ctk.CTkFont(size=16, weight="bold"),
        ).grid(row=0, column=0, padx=14, pady=(14, 6), sticky="w")

        # Status summary
        checklist = ctk.CTkFrame(right, corner_radius=10)
        checklist.grid(row=1, column=0, padx=14, pady=(0, 10), sticky="ew")
        checklist.grid_columnconfigure(0, weight=1)

        self.lbl_state = ctk.CTkLabel(checklist, text="-", anchor="w", justify="left")
        self.lbl_state.grid(row=0, column=0, padx=12, pady=(10, 6), sticky="ew")

        self.lbl_steps = ctk.CTkLabel(checklist, text="-", anchor="w", justify="left")
        self.lbl_steps.grid(row=1, column=0, padx=12, pady=(0, 10), sticky="ew")

        # Live glove data
        sensors = ctk.CTkFrame(right, corner_radius=10)
        sensors.grid(row=2, column=0, padx=14, pady=(0, 10), sticky="ew")
        sensors.grid_columnconfigure(0, weight=1)

        hdr = ctk.CTkFrame(sensors, corner_radius=8)
        hdr.grid(row=0, column=0, padx=10, pady=(10, 8), sticky="ew")
        hdr.grid_columnconfigure(0, weight=1)

        ctk.CTkLabel(hdr, text="Live Glove Data", font=ctk.CTkFont(weight="bold")).grid(
            row=0, column=0, padx=8, pady=6, sticky="w"
        )

        self.lbl_pkt_age = ctk.CTkLabel(hdr, text="pkt: -", anchor="e")
        self.lbl_pkt_age.grid(row=0, column=1, padx=8, pady=6, sticky="e")

        self.lbl_flex = ctk.CTkLabel(sensors, text="Flex: -", anchor="w", justify="left")
        self.lbl_acc = ctk.CTkLabel(sensors, text="Accel(raw): -", anchor="w", justify="left")
        self.lbl_gyr = ctk.CTkLabel(sensors, text="Gyro(raw): -", anchor="w", justify="left")
        self.lbl_mag = ctk.CTkLabel(sensors, text="Mag(raw): -", anchor="w", justify="left")
        self.lbl_cnt = ctk.CTkLabel(sensors, text="Counter: -", anchor="w", justify="left")

        self.lbl_flex.grid(row=1, column=0, padx=12, pady=2, sticky="w")
        self.lbl_acc.grid(row=2, column=0, padx=12, pady=2, sticky="w")
        self.lbl_gyr.grid(row=3, column=0, padx=12, pady=2, sticky="w")
        self.lbl_mag.grid(row=4, column=0, padx=12, pady=2, sticky="w")
        self.lbl_cnt.grid(row=5, column=0, padx=12, pady=(2, 10), sticky="w")

        # Arm feedback
        armfb = ctk.CTkFrame(right, corner_radius=10)
        armfb.grid(row=3, column=0, padx=14, pady=(0, 10), sticky="ew")
        armfb.grid_columnconfigure(0, weight=1)

        ctk.CTkLabel(armfb, text="Arm Feedback", font=ctk.CTkFont(weight="bold")).grid(
            row=0, column=0, padx=12, pady=(10, 6), sticky="w"
        )

        self.lbl_arm_age = ctk.CTkLabel(armfb, text="Age: -", anchor="w")
        self.lbl_arm_age.grid(row=1, column=0, padx=12, pady=2, sticky="w")

        self.lbl_arm_vals = ctk.CTkLabel(
            armfb,
            text="pitch:- roll:-\nj1:- j2:- grip:-\nbase:- state:-",
            anchor="w",
            justify="left",
        )
        self.lbl_arm_vals.grid(row=2, column=0, padx=12, pady=(2, 6), sticky="w")

        self.lbl_last_cmd = ctk.CTkLabel(armfb, text="Last CMD: -", anchor="w", justify="left")
        self.lbl_last_cmd.grid(row=3, column=0, padx=12, pady=(0, 10), sticky="w")

        # Log area
        log_hdr = ctk.CTkFrame(right, corner_radius=10)
        log_hdr.grid(row=4, column=0, padx=14, pady=(0, 8), sticky="ew")
        log_hdr.grid_columnconfigure(0, weight=1)

        ctk.CTkLabel(log_hdr, text="Log", font=ctk.CTkFont(weight="bold")).grid(
            row=0, column=0, padx=12, pady=10, sticky="w"
        )

        ctk.CTkButton(log_hdr, text="Clear", width=70, command=self._log_clear).grid(
            row=0, column=1, padx=6, pady=10, sticky="e"
        )

        ctk.CTkButton(log_hdr, text="Copy", width=70, command=self._log_copy).grid(
            row=0, column=2, padx=(0, 12), pady=10, sticky="e"
        )

        self.log_box = ctk.CTkTextbox(right, height=220)
        self.log_box.grid(row=5, column=0, padx=14, pady=(0, 14), sticky="ew")

        self.log("Ready.")
        self._refresh_once()

    # ----------------------------
    # after() job helpers
    # ----------------------------
    def _job_set(self, key: str, ms: int, fn) -> None:
        """Schedule a named after() job and replace the previous one if needed."""
        self._job_cancel(key)
        try:
            self._jobs[key] = self.after(ms, fn)
        except Exception:
            pass

    def _job_cancel(self, key: str) -> None:
        jid = self._jobs.pop(key, None)
        if jid is None:
            return
        try:
            self.after_cancel(jid)
        except Exception:
            pass

    def _cancel_all_jobs(self) -> None:
        for key in list(self._jobs.keys()):
            self._job_cancel(key)

    def _start_loops(self) -> None:
        if self._loops_running:
            return

        self._loops_running = True
        self._job_set("pkt", self.PKT_POLL_MS, self._pkt_poll_loop)
        self._job_set("ui", self.UI_REFRESH_MS, self._ui_refresh_loop)
        self._job_set("ctrl", self.CTRL_LOOP_MS, self._glove_control_loop)

    # ----------------------------
    # Scroll helper
    # ----------------------------
    def _scroll_to_top(self) -> None:
        try:
            self.content._parent_canvas.yview_moveto(0.0)  # type: ignore[attr-defined]
        except Exception:
            pass

    # ----------------------------
    # Screen lifecycle
    # ----------------------------
    def on_show(self) -> None:
        self._arm_loss_handled = False
        try:
            arm_link = getattr(self.app.backend, "_arm", None)
            if arm_link is not None and hasattr(arm_link, "get_arm_health"):
                ahealth = arm_link.get_arm_health()
                self.app.app_state.arm_connected = bool(ahealth.get("connected", False))
                if not self.app.app_state.arm_connected:
                    self.app.app_state.arm_port = ""
            else:
                self.app.app_state.arm_connected = False
                self.app.app_state.arm_port = ""
        except Exception:
            self.app.app_state.arm_connected = False
            self.app.app_state.arm_port = ""

        try:
            if self.app.backend.glove_io is not None:
                ghealth = self.app.backend.glove_io.get_glove_health()
                self.app.app_state.glove_connected = bool(ghealth.get("connected", False))
                if not self.app.app_state.glove_connected:
                    self.app.app_state.glove_port = ""
                    self._last_pkt = None
                    self._last_pkt_ts = 0.0
            else:
                self.app.app_state.glove_connected = False
                self.app.app_state.glove_port = ""
                self._last_pkt = None
                self._last_pkt_ts = 0.0
        except Exception:
            self.app.app_state.glove_connected = False
            self.app.app_state.glove_port = ""
            self._last_pkt = None
            self._last_pkt_ts = 0.0

        self._start_loops()
        self.after(50, self._scroll_to_top)
        self._refresh_once()

    def on_hide(self) -> None:
        self._manual_hold_active = False
        self._unlock_active = False
        self._job_cancel("manual")
        self._job_cancel("unlock")

        try:
            self.app.safety_stop()
        except Exception:
            self.app.app_state.is_stopped = True
            self.app.app_state.run_mode = "MANUAL"
            self.app.app_state.start_gesture_done = False

        self._send_zero_once()
        self._cancel_all_jobs()
        self._loops_running = False

    # ----------------------------
    # Logging
    # ----------------------------
    def log(self, msg: str) -> None:
        now = time.time()
        if self._last_log_msg == msg and (now - self._last_log_ts) < 0.8:
            return

        self._last_log_msg = msg
        self._last_log_ts = now
        ts = time.strftime("%H:%M:%S")

        autoscroll = True
        try:
            _, y1 = self.log_box.yview()
            autoscroll = y1 >= 0.98
        except Exception:
            autoscroll = True

        try:
            self.log_box.insert("end", f"[{ts}] {msg}\n")
            if autoscroll:
                self.log_box.see("end")
        except Exception:
            pass

    def _log_clear(self) -> None:
        try:
            self.log_box.delete("1.0", "end")
        except Exception:
            pass

    def _log_copy(self) -> None:
        try:
            txt = self.log_box.get("1.0", "end").strip()
            self.clipboard_clear()
            self.clipboard_append(txt)
            self._set_status_short("Log copied.")
        except Exception:
            self._set_status_short("Copy failed.")

    # ----------------------------
    # Status helper
    # ----------------------------
    def _set_status_short(self, msg: str) -> None:
        fn = getattr(self.app, "set_status", None)
        if callable(fn):
            fn(msg)
            return

        try:
            self.app.app_state.status_text = msg
            self.app.refresh_status()
        except Exception:
            pass

    def _return_to_connections(self, status_msg: str, log_msg: str) -> None:
        """
        Return the user to the Connections screen after a critical RUN failure.
        """
        self._set_status_short(status_msg)
        self.log(log_msg)
        self.app.show_screen("connections")

    def _backend_arm_connected(self) -> bool:
        """
        Check the live arm connection directly from the backend link.
        """
        try:
            link = getattr(self.app.backend, "_arm", None)
            if link is None or not hasattr(link, "get_arm_health"):
                return False
            return bool(link.get_arm_health().get("connected", False))
        except Exception:
            return False

    def _handle_arm_link_loss(self, reason: str) -> None:
        """
        Handle a real arm disconnect while RUN is open.
        """
        if self._arm_loss_handled:
            return

        self._arm_loss_handled = True
        self._manual_hold_active = False
        self._unlock_active = False
        self._job_cancel("manual")
        self._job_cancel("unlock")

        try:
            self.app.backend.disconnect_arm()
        except Exception:
            pass

        s = self.app.app_state
        s.arm_connected = False
        s.arm_port = ""
        s.is_stopped = True
        s.run_mode = "MANUAL"
        s.start_gesture_done = False

        self._return_to_connections(
            "Arm connection lost. Returning to Connections.",
            reason,
        )

    # ----------------------------
    # Gating logic
    # ----------------------------
    def _manual_allowed(self) -> bool:
        s = self.app.app_state
        return bool(s.arm_connected and (not s.is_stopped) and s.run_mode == "MANUAL")

    def _manual_gate_reason(self) -> str:
        s = self.app.app_state
        if not s.arm_connected:
            return "Arm not connected."
        if s.is_stopped:
            return "STOP is active. Press START."
        if s.run_mode != "MANUAL":
            return "Not in MANUAL mode."
        return "Ready."

    def _glove_allowed(self) -> bool:
        s = self.app.app_state

        if s.run_mode != "GLOVE":
            return False
        if not (s.arm_connected and s.glove_connected):
            return False
        if not s.calib_done:
            return False
        if not s.start_gesture_done:
            return False
        if s.is_stopped:
            return False
        if self._last_pkt is None:
            return False
        if self._last_pkt_ts <= 0:
            return False
        if (time.time() - self._last_pkt_ts) > self.GLOVE_TIMEOUT_SEC:
            return False

        return True

    def _glove_gate_reason(self) -> str:
        s = self.app.app_state

        if s.run_mode != "GLOVE":
            return "Not in GLOVE mode."
        if not s.arm_connected:
            return "Arm not connected."
        if not s.glove_connected:
            return "Glove not connected."
        if not s.calib_done:
            return "Calibration is not done."
        if not s.start_gesture_done:
            return "Neutral hold is not done."
        if s.is_stopped:
            return "STOP is active. Press START."
        if self._last_pkt is None or self._last_pkt_ts <= 0:
            return "No glove data yet."
        if (time.time() - self._last_pkt_ts) > self.GLOVE_TIMEOUT_SEC:
            return "Glove data is stale."

        return "Ready."

    # ----------------------------
    # Background loops
    # ----------------------------
    def _pkt_poll_loop(self) -> None:
        pkt = None
        try:
            if self.app.app_state.glove_connected and self.app.backend.glove_io is not None:
                pkt = self.app.backend.glove_io.get_latest_packet_now()
        except Exception:
            pkt = None

        if pkt is not None:
            self._last_pkt = pkt
            self._last_pkt_ts = time.time()
        elif not self.app.app_state.glove_connected:
            self._last_pkt = None
            self._last_pkt_ts = 0.0

        self._job_set("pkt", self.PKT_POLL_MS, self._pkt_poll_loop)

    def _ui_refresh_loop(self) -> None:
        if self.app.app_state.arm_connected and not self._backend_arm_connected():
            self._handle_arm_link_loss("Arm link lost while RUN screen was open.")
            return

        self._refresh_once()
        self._job_set("ui", self.UI_REFRESH_MS, self._ui_refresh_loop)

    def _glove_control_loop(self) -> None:
        self._safety_watchdogs()

        if self._glove_allowed():
            self._ensure_proc_ready()

            pkt = self._last_pkt
            if pkt is not None and self._proc is not None:
                try:
                    cd = self.app.app_state.calib_data
                    gyro_bias = cd.get("gyro_bias")
                    yaw_calib = cd.get("yaw_calib")
                    flex_calib = cd.get("flex_calib")

                    if gyro_bias is not None and yaw_calib is not None and flex_calib is not None:
                        imu_cmd = self._proc.imu_to_commands(pkt, gyro_bias, yaw_calib, self._steady)
                        f1, f2, f3 = self._proc.classify_flex(pkt["flex"], flex_calib)

                        cmd = [
                            int(imu_cmd.get("base", 0)),
                            int(imu_cmd.get("pitch", 0)),
                            int(imu_cmd.get("roll", 0)),
                            int(f1),
                            int(f2),
                            int(f3),
                        ]
                        self._send_dir(cmd, force=True)

                except Exception as e:
                    self._set_status_short("Glove control error. STOP enforced.")
                    self.log(f"Glove control error. STOP enforced. Error: {e}")
                    self._stop_everything()

        self._job_set("ctrl", self.CTRL_LOOP_MS, self._glove_control_loop)

    def _ensure_proc_ready(self) -> None:
        if self._proc is not None and self._steady is not None:
            return

        try:
            import imu_flex_processing as proc  # type: ignore
            self._proc = proc
            self._steady = proc.SteadyFilter()
        except Exception:
            self._proc = None
            self._steady = None

    # ----------------------------
    # Arm feedback helper
    # ----------------------------
    def _get_arm_status(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {}

        try:
            link = getattr(self.app.backend, "_arm", None)
            if link is None:
                return out

            fn = getattr(link, "get_status", None)
            if callable(fn):
                st = fn()
                out["pitch"] = getattr(st, "pitch", None)
                out["roll"] = getattr(st, "roll", None)
                out["j1"] = getattr(st, "j1", None)
                out["j2"] = getattr(st, "j2", None)
                out["grip"] = getattr(st, "grip", None)
                out["base"] = getattr(st, "base", None)
                out["state"] = getattr(st, "state", None)

            age_fn = getattr(link, "last_status_age_ms", None)
            if callable(age_fn):
                try:
                    out["age_ms"] = float(age_fn())
                except Exception:
                    pass

            return out

        except Exception:
            return out

    # ----------------------------
    # UI refresh
    # ----------------------------
    def _refresh_once(self) -> None:
        s = self.app.app_state

        # Mode highlight
        if s.run_mode == "MANUAL":
            self.btn_manual.configure(fg_color=self._active_btn_color)
            self.btn_glove.configure(fg_color=self._inactive_btn_color)
        else:
            self.btn_glove.configure(fg_color=self._active_btn_color)
            self.btn_manual.configure(fg_color=self._inactive_btn_color)

        # Main buttons
        arm_btn_state = "normal" if s.arm_connected else "disabled"
        self.btn_start.configure(state=arm_btn_state)
        self.btn_park.configure(state=arm_btn_state)
        self.btn_hold.configure(state=arm_btn_state)
        self.btn_unlock.configure(state="normal" if (s.arm_connected and s.glove_connected) else "disabled")

        # Manual buttons
        manual_enable = self._manual_allowed()
        for b in self._btns_manual:
            b.configure(state="normal" if manual_enable else "disabled")

        self.lbl_manual_gate.configure(text=f"Manual: {self._manual_gate_reason()}")

        # Main state text
        self.lbl_state.configure(
            text=(
                f"Mode: {s.run_mode}\n"
                f"Arm: {'CONNECTED' if s.arm_connected else 'DISCONNECTED'} | "
                f"Glove: {'CONNECTED' if s.glove_connected else 'DISCONNECTED'}\n"
                f"Calibration: {'DONE' if s.calib_done else 'NOT DONE'}\n"
                f"STOP: {'ACTIVE' if s.is_stopped else 'RELEASED'} | "
                f"Neutral Hold: {'DONE' if s.start_gesture_done else 'NOT DONE'}"
            )
        )

        # Workflow text
        steps: list[str] = []
        if s.run_mode == "MANUAL":
            steps.append("Manual mode:")
            steps.append("1. Connect the arm")
            steps.append("2. Press START")
            steps.append("3. Hold -1 or +1 to move")
        else:
            steps.append("Glove mode:")
            steps.append(("OK " if s.glove_connected else "- ") + "Connect glove")
            steps.append(("OK " if s.calib_done else "- ") + "Finish calibration")
            steps.append(("OK " if s.start_gesture_done else "- ") + "Hold all inputs at zero to enable control")
            steps.append(("OK " if (not s.is_stopped) else "- ") + "Press START")
            steps.append(("OK " if self._glove_allowed() else "- ") + "Control active")
            steps.append("")
            steps.append(f"State: {self._glove_gate_reason()}")

        self.lbl_steps.configure(text="\n".join(steps))

        # Glove sensor data
        pkt_age = "-"
        if self._last_pkt is not None and self._last_pkt_ts > 0:
            pkt_age = f"{int((time.time() - self._last_pkt_ts) * 1000)} ms"
        self.lbl_pkt_age.configure(text=f"Packet age: {pkt_age}")

        pkt = self._last_pkt
        if pkt is None:
            self.lbl_flex.configure(text="Flex: -")
            self.lbl_acc.configure(text="Accel(raw): -")
            self.lbl_gyr.configure(text="Gyro(raw): -")
            self.lbl_mag.configure(text="Mag(raw): -")
            self.lbl_cnt.configure(text="Counter: -")
        else:
            self.lbl_flex.configure(text=f"Flex: {pkt.get('flex')}")
            self.lbl_acc.configure(text=f"Accel(raw): {pkt.get('accel_raw')}")
            self.lbl_gyr.configure(text=f"Gyro(raw): {pkt.get('gyro_raw')}")
            self.lbl_mag.configure(text=f"Mag(raw): {pkt.get('mag_raw')}")
            self.lbl_cnt.configure(text=f"Counter: {pkt.get('counter')}")

        # Arm feedback
        if not s.arm_connected:
            self.lbl_arm_age.configure(text="Age: - (arm disconnected)")
            self.lbl_arm_vals.configure(text="pitch:- roll:-\nj1:- j2:- grip:-\nbase:- state:-")
        else:
            st = self._get_arm_status()
            arm_state = st.get("state", None)

            if arm_state == 4:
                if s.is_stopped:
                    self.log("Arm running.")
                    self._set_status_short("Arm is RUNNING.")
                s.is_stopped = False

            elif arm_state == 5:
                if not s.is_stopped:
                    self.log("Arm stopped.")
                    self._set_status_short("Arm is STOPPED.")
                s.is_stopped = True

            elif arm_state == 6:
                if not s.is_stopped:
                    self.log("Arm timeout. Motion held.")
                    self._set_status_short("Arm command timeout. Motion is held.")
                s.is_stopped = True

            age = st.get("age_ms", None)
            self.lbl_arm_age.configure(text=f"Age: {int(age)} ms" if age is not None else "Age: -")
            self.lbl_arm_vals.configure(
                text=(
                    f"pitch:{st.get('pitch')}  roll:{st.get('roll')}\n"
                    f"j1:{st.get('j1')}  j2:{st.get('j2')}  grip:{st.get('grip')}\n"
                    f"base:{st.get('base')}  state:{st.get('state')}"
                )
            )

        # Last command
        if self._last_cmd_ui is None:
            self.lbl_last_cmd.configure(text="Last CMD: -")
        else:
            self.lbl_last_cmd.configure(
                text=(
                    f"Last CMD: base={self._last_cmd_ui[0]} "
                    f"pitch={self._last_cmd_ui[1]} "
                    f"roll={self._last_cmd_ui[2]} "
                    f"j1={self._last_cmd_ui[3]} "
                    f"j2={self._last_cmd_ui[4]} "
                    f"grip={self._last_cmd_ui[5]}"
                )
            )

    # ----------------------------
    # Arm actions
    # ----------------------------
    def _arm_start(self) -> None:
        s = self.app.app_state

        if not s.arm_connected:
            self.log("Cannot start: arm not connected.")
            self._set_status_short("Arm not connected.")
            return

        if s.run_mode == "GLOVE" and not s.start_gesture_done:
            self.log("Cannot start: finish neutral hold first.")
            self._set_status_short("Complete neutral hold first.")
            return

        try:
            link = getattr(self.app.backend, "_arm", None)
            if link is None or not hasattr(link, "get_arm_health"):
                self.log("Cannot start: no arm feedback.")
                self._set_status_short("No arm feedback.")
                return

            ahealth = link.get_arm_health()
            if not ahealth.get("fresh", False):
                self.log("Cannot start: arm feedback is stale.")
                self._set_status_short("Arm feedback is stale.")
                return

        except Exception:
            self.log("Cannot start: arm feedback check failed.")
            self._set_status_short("Arm feedback check failed.")
            return

        try:
            self.app.backend.send_start()
        except Exception as e:
            self.log(f"START failed: {e}")
            self._set_status_short("START failed.")
            return

        self._set_status_short("START sent.")
        self.log("Start sent.")
        self._refresh_once()

    def _arm_park(self) -> None:
        if not self.app.app_state.arm_connected:
            self.log("Cannot park: arm not connected.")
            self._set_status_short("Arm not connected.")
            return

        try:
            self.app.backend.send_park()
            self._set_status_short("PARK sent.")
            self.log("Park sent.")
            self._refresh_once()
        except Exception as e:
            self._set_status_short("PARK failed.")
            self.log(f"PARK failed: {e}")

    def _arm_stop(self) -> None:
        s = self.app.app_state

        if not s.arm_connected:
            self.log("Cannot stop: arm not connected.")
            self._set_status_short("Arm not connected.")
            return

        try:
            self.app.backend.send_stop_neutral()
        except Exception as e:
            self.log(f"STOP failed: {e}")
            self._set_status_short("STOP failed.")
            return

        s.is_stopped = True
        s.run_mode = "MANUAL"
        s.start_gesture_done = False

        self._set_status_short("STOP active.")
        self.log("Stop sent.")
        self._refresh_once()

    def _arm_hold(self) -> None:
        if self.app.app_state.is_stopped:
            self.log("Cannot hold: STOP is active.")
            return

        if not self.app.app_state.arm_connected:
            self.log("Cannot hold: arm not connected.")
            self._set_status_short("Arm not connected.")
            return

        try:
            self.app.backend.send_hold()
            self._set_status_short("Hold sent.")
            self.log("Hold sent.")
        except Exception as e:
            self._set_status_short("HOLD failed.")
            self.log(f"HOLD failed: {e}")

    def _stop_everything(self) -> None:
        self._manual_hold_active = False
        self._unlock_active = False
        self._job_cancel("manual")
        self._job_cancel("unlock")
        self._send_zero_once()

        try:
            self.app.safety_stop()
        except Exception:
            pass

        s = self.app.app_state
        s.is_stopped = True
        s.run_mode = "MANUAL"
        s.start_gesture_done = False

        self._set_status_short("STOP active.")
        self.log("Stop executed.")
        self._refresh_once()

    def _send_zero_once(self) -> None:
        if not self.app.app_state.arm_connected:
            return
        self._send_dir([0, 0, 0, 0, 0, 0], force=True)

    # ----------------------------
    # Safe mode switching
    # ----------------------------
    def _set_mode(self, mode: str) -> None:
        s = self.app.app_state
        mode = mode.upper().strip()

        if mode not in ("MANUAL", "GLOVE"):
            return
        if mode == s.run_mode:
            return

        self._manual_hold_active = False
        self._unlock_active = False
        self._job_cancel("manual")
        self._job_cancel("unlock")
        self._send_zero_once()

        try:
            self.app.safety_stop()
        except Exception:
            s.is_stopped = True

        s.run_mode = mode
        s.start_gesture_done = (mode == "MANUAL")
        self._set_status_short("Mode changed. STOP enforced.")
        self.log(f"Mode: {mode}. Press START again.")
        self._refresh_once()

    # ----------------------------
    # Manual control
    # ----------------------------
    def _make_joint_row(self, parent: ctk.CTkFrame, row: int, name: str, idx: int) -> None:
        frame = ctk.CTkFrame(parent, corner_radius=8)
        frame.grid(row=row, column=0, padx=8, pady=6, sticky="ew")
        frame.grid_columnconfigure((0, 1, 2, 3), weight=1)

        ctk.CTkLabel(frame, text=name, font=ctk.CTkFont(weight="bold")).grid(
            row=0, column=0, padx=10, pady=10, sticky="w"
        )

        btn_minus = ctk.CTkButton(frame, text="-1", width=60)
        btn_zero = ctk.CTkButton(frame, text="0", width=60, command=lambda i=idx: self._send_manual_single(i, 0))
        btn_plus = ctk.CTkButton(frame, text="+1", width=60)

        btn_minus.grid(row=0, column=1, padx=6, pady=10, sticky="ew")
        btn_zero.grid(row=0, column=2, padx=6, pady=10, sticky="ew")
        btn_plus.grid(row=0, column=3, padx=6, pady=10, sticky="ew")

        btn_minus.bind("<ButtonPress-1>", lambda e, i=idx: self._manual_hold_start(i, -1))
        btn_minus.bind("<ButtonRelease-1>", lambda e: self._manual_hold_stop())
        btn_plus.bind("<ButtonPress-1>", lambda e, i=idx: self._manual_hold_start(i, +1))
        btn_plus.bind("<ButtonRelease-1>", lambda e: self._manual_hold_stop())

        self._btns_manual.extend([btn_minus, btn_zero, btn_plus])

    def _send_manual_single(self, joint_idx: int, value: int) -> None:
        if not self._manual_allowed():
            self.log(self._manual_gate_reason())
            self._set_status_short("Manual blocked.")
            return

        cmd = [0, 0, 0, 0, 0, 0]
        cmd[joint_idx] = int(value)
        self._send_dir(cmd)

    def _manual_hold_start(self, joint_idx: int, value: int) -> None:
        if not self._manual_allowed():
            return

        self._manual_hold_active = True
        self._manual_hold_joint = int(joint_idx)
        self._manual_hold_value = int(value)
        self._manual_hold_loop()

    def _manual_hold_loop(self) -> None:
        if not self._manual_hold_active:
            return

        if not self._manual_allowed():
            self._manual_hold_active = False
            self._send_zero_once()
            return

        cmd = [0, 0, 0, 0, 0, 0]
        cmd[self._manual_hold_joint] = self._manual_hold_value
        self._send_dir(cmd, force=True)

        self._job_set("manual", self.MANUAL_HOLD_MS, self._manual_hold_loop)

    def _manual_hold_stop(self) -> None:
        self._manual_hold_active = False
        self._job_cancel("manual")
        self._send_zero_once()

    def _start_unlock(self) -> None:
        s = self.app.app_state

        if not (s.arm_connected and s.glove_connected):
            self._set_status_short("Connect arm and glove first.")
            self.log("Connect the arm and glove first.")
            return

        if not s.calib_done or "flex_calib" not in s.calib_data:
            self._set_status_short("Finish calibration first.")
            self.log("Finish calibration first.")
            return

        self._ensure_proc_ready()
        if self._proc is None:
            self._set_status_short("imu_flex_processing not available.")
            self.log("Processing module is not available.")
            return

        self._unlock_active = True
        self._unlock_state = 1
        self._unlock_t0 = time.time()
        self._unlock_zero_t0 = 0.0

        self._set_status_short("Neutral hold started.")
        self.log("Hold the glove still so all commands stay at zero for 3 seconds.")
        self._job_set("unlock", self.UNLOCK_TICK_MS, self._unlock_loop)

    def _unlock_cmd_is_neutral(self, pkt: Any) -> bool:
        try:
            if pkt is None or self._proc is None:
                return False

            cd = self.app.app_state.calib_data
            gyro_bias = cd.get("gyro_bias")
            yaw_calib = cd.get("yaw_calib")
            flex_calib = cd.get("flex_calib")
            if gyro_bias is None or yaw_calib is None or flex_calib is None:
                return False

            imu_cmd = self._proc.imu_to_commands(pkt, gyro_bias, yaw_calib, self._steady)
            f1, f2, f3 = self._proc.classify_flex(pkt["flex"], flex_calib)

            cmd = (
                int(imu_cmd.get("base", 0)),
                int(imu_cmd.get("pitch", 0)),
                int(imu_cmd.get("roll", 0)),
                int(f1),
                int(f2),
                int(f3),
            )
            return cmd == (0, 0, 0, 0, 0, 0)
        except Exception:
            return False

    def _unlock_loop(self) -> None:
        if not self._unlock_active:
            return

        if (time.time() - self._unlock_t0) > self.UNLOCK_TIMEOUT_SEC:
            self._unlock_active = False
            self._unlock_state = 0
            self._unlock_zero_t0 = 0.0
            self._set_status_short("Neutral hold timeout.")
            self.log("Neutral hold timed out.")
            return

        pkt = self._last_pkt
        if pkt is None or self._proc is None:
            if self._last_pkt_ts <= 0 or (time.time() - self._last_pkt_ts) > self.GLOVE_TIMEOUT_SEC:
                self._unlock_active = False
                self._unlock_state = 0
                self._unlock_zero_t0 = 0.0
                self.app.app_state.glove_connected = False
                self.app.app_state.glove_port = ""
                self.app.app_state.start_gesture_done = False
                self._last_pkt = None
                self._last_pkt_ts = 0.0
                self._set_status_short("Neutral hold aborted.")
                self.log("Neutral hold canceled: glove data lost.")
                self._refresh_once()
                return

            self._job_set("unlock", self.UNLOCK_TICK_MS, self._unlock_loop)
            return

        if self._unlock_cmd_is_neutral(pkt):
            if self._unlock_zero_t0 <= 0.0:
                self._unlock_zero_t0 = time.time()
                self.log("Neutral detected. Hold still.")

            held_sec = time.time() - self._unlock_zero_t0
            self._set_status_short(f"Enable: hold neutral {held_sec:.1f}/{self.UNLOCK_HOLD_SEC:.1f}s")

            if held_sec >= self.UNLOCK_HOLD_SEC:
                self._unlock_state = 2
        else:
            if self._unlock_zero_t0 > 0.0:
                self.log("Neutral hold reset: keep all commands at zero.")
            self._unlock_zero_t0 = 0.0
            self._set_status_short("Enable: hold glove still in neutral.")

        if self._unlock_state == 2:
            self._unlock_active = False
            self._unlock_state = 0
            self._unlock_zero_t0 = 0.0
            self.app.app_state.start_gesture_done = True
            self._set_status_short("Neutral hold done.")
            self.log("Neutral hold complete.")
            self._refresh_once()
            return

        self._job_set("unlock", self.UNLOCK_TICK_MS, self._unlock_loop)

    # ----------------------------
    # Command sending
    # ----------------------------
    def _send_dir(self, cmd6: list[int], force: bool = False) -> None:
        if not self.app.app_state.arm_connected:
            return

        cmd_t = (
            int(cmd6[0]),
            int(cmd6[1]),
            int(cmd6[2]),
            int(cmd6[3]),
            int(cmd6[4]),
            int(cmd6[5]),
        )
        now = time.time()

        if not force:
            if (now - self._last_sent_ts) < self.SEND_MIN_PERIOD_SEC:
                return

            if self._last_sent_cmd == cmd_t and (now - self._last_same_sent_ts) < self.SEND_FORCE_PERIOD_SEC:
                return

        try:
            self.app.backend.send_dir(*cmd_t, force=force)

            self._last_same_sent_ts = now
            self._last_sent_cmd = cmd_t
            self._last_sent_ts = now
            self._last_cmd_ui = cmd_t

            try:
                self.lbl_last_cmd.configure(
                    text=(
                        f"Last CMD: base={cmd_t[0]} pitch={cmd_t[1]} roll={cmd_t[2]} "
                        f"j1={cmd_t[3]} j2={cmd_t[4]} grip={cmd_t[5]}"
                    )
                )
            except Exception:
                pass

        except Exception as e:
            self._set_status_short("Arm write failed. STOP enforced.")
            self.log(f"Arm write failed. STOP enforced. Error: {e}")
            self._stop_everything()

    # ----------------------------
    # Watchdog checks
    # ----------------------------
    def _safety_watchdogs(self) -> None:
        s = self.app.app_state
        now = time.time()

        # Glove timeout in GLOVE mode
        if s.run_mode == "GLOVE" and s.glove_connected and self._last_pkt_ts > 0:
            age = now - self._last_pkt_ts
            if age > self.GLOVE_TIMEOUT_SEC:
                self.log("Glove timeout detected. STOP enforced.")

                self._stop_everything()

                s.glove_connected = False
                s.glove_port = ""
                s.run_mode = "MANUAL"
                s.start_gesture_done = False

                self._last_pkt = None
                self._last_pkt_ts = 0.0

                self._set_status_short("Glove connection lost. Switched to MANUAL.")
                return

        # Arm timeout
        if s.arm_connected:
            try:
                link = getattr(self.app.backend, "_arm", None)
                if link:
                    age_fn = getattr(link, "last_status_age_ms", None)
                    if callable(age_fn):
                        age = age_fn()
                        if age > self.ARM_TIMEOUT_MS:
                            self.log("Arm feedback timeout detected. STOP enforced.")
                            self._handle_arm_link_loss("Arm connection lost. Returning to Connections screen.")
                            return
            except Exception:
                pass


def install_into_app(app: "ArmGloveApp") -> None:
    """Install the RUN screen into the main application."""
    screen = RunScreen(app.container, app)
    app.replace_screen("run", screen)
