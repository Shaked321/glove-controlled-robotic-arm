"""
File: gui_screen_calibration.py
Project: Robotic Arm + Smart Glove
Authors: Shaked Ganah and Shahar Kanias

Description:
    Calibration screen for the glove control flow.

    This screen walks the user through the data needed before glove control
    can be used safely.

    The screen stores calibration results in:
        app.app_state.calib_data

    Stored fields:
        - gyro_bias
        - yaw_calib
        - flex_poses
        - flex_calib
        - neutral
    It also updates:
        - app.app_state.calib_done

Notes:
    - The screen uses a scrollable layout so all controls remain visible.
    - Logs are written only to this screen log box.
    - Running after() jobs are canceled when needed.
    - The RUN button is enabled only when calibration is complete
      and the arm feedback is available.
"""

from __future__ import annotations

import time
import tkinter as tk

import customtkinter as ctk

from gui_v1_main import ScreenBase, ArmGloveApp


class CalibrationScreen(ScreenBase):
    # ----------------------------
    # Sampling configuration
    # ----------------------------
    GYRO_SAMPLES = 200
    YAW_SAMPLES = 50
    FLEX_SAMPLES = 60

    TICK_MS = 50
    NO_PKT_RETRY_MS = 80
    PROGRESS_EVERY = 50

    def __init__(self, master: tk.Misc, app: ArmGloveApp) -> None:
        super().__init__(master, app)

        # after() job IDs
        self._job_collect: int | None = None
        self._job_poll: int | None = None

        # Current collection state
        self._collect: dict | None = None

        self.grid_columnconfigure(0, weight=1)
        self.grid_rowconfigure(0, weight=1)

        outer = ctk.CTkFrame(self, corner_radius=12)
        outer.grid(row=0, column=0, padx=18, pady=18, sticky="nsew")
        outer.grid_columnconfigure(0, weight=1)
        outer.grid_rowconfigure(1, weight=1)

        # Title
        ctk.CTkLabel(
            outer,
            text="Calibration",
            font=ctk.CTkFont(size=20, weight="bold"),
        ).grid(row=0, column=0, padx=16, pady=(16, 8), sticky="w")

        # Scrollable content
        content = ctk.CTkScrollableFrame(outer, corner_radius=12)
        content.grid(row=1, column=0, padx=16, pady=(0, 16), sticky="nsew")
        content.grid_columnconfigure(0, weight=1)

        # ----------------------------
        # Intro
        # ----------------------------
        intro = ctk.CTkFrame(content, corner_radius=12)
        intro.grid(row=0, column=0, padx=6, pady=(6, 12), sticky="ew")
        intro.grid_columnconfigure(0, weight=1)

        ctk.CTkLabel(
            intro,
            text=(
                "Follow the steps in order.\n"
                "Keep the glove connected and as still as possible while sampling."
            ),
            justify="left",
        ).grid(row=0, column=0, padx=14, pady=12, sticky="w")

        # ----------------------------
        # Main steps
        # ----------------------------
        steps = ctk.CTkFrame(content, corner_radius=12)
        steps.grid(row=1, column=0, padx=6, pady=(0, 12), sticky="ew")
        steps.grid_columnconfigure(0, weight=1)
        steps.grid_columnconfigure(1, weight=1)

        # Step 1: Gyro
        self.btn_gyro = ctk.CTkButton(
            steps,
            text="1) Gyro Bias (keep glove still)",
            command=self._start_gyro,
        )
        self.btn_gyro.grid(row=0, column=0, padx=12, pady=(12, 6), sticky="ew")

        self.lbl_gyro = ctk.CTkLabel(steps, text="Status: Not done", anchor="w")
        self.lbl_gyro.grid(row=0, column=1, padx=12, pady=(12, 6), sticky="ew")

        # Step 2: Yaw
        yaw_box = ctk.CTkFrame(steps, corner_radius=10)
        yaw_box.grid(row=1, column=0, padx=12, pady=(6, 6), sticky="ew")
        yaw_box.grid_columnconfigure((0, 1, 2), weight=1)

        ctk.CTkLabel(
            yaw_box,
            text="2) Yaw Calibration (Magnetometer)",
            font=ctk.CTkFont(weight="bold"),
        ).grid(row=0, column=0, columnspan=3, padx=12, pady=(10, 6), sticky="w")

        self.btn_yaw_right = ctk.CTkButton(yaw_box, text="Capture RIGHT", command=lambda: self._start_yaw("right"))
        self.btn_yaw_center = ctk.CTkButton(yaw_box, text="Capture CENTER", command=lambda: self._start_yaw("center"))
        self.btn_yaw_left = ctk.CTkButton(yaw_box, text="Capture LEFT", command=lambda: self._start_yaw("left"))

        self.btn_yaw_right.grid(row=1, column=0, padx=8, pady=(0, 10), sticky="ew")
        self.btn_yaw_center.grid(row=1, column=1, padx=8, pady=(0, 10), sticky="ew")
        self.btn_yaw_left.grid(row=1, column=2, padx=8, pady=(0, 10), sticky="ew")

        self.lbl_yaw = ctk.CTkLabel(
            steps,
            text="Status: Not done (need RIGHT + CENTER + LEFT)",
            anchor="w",
            justify="left",
        )
        self.lbl_yaw.grid(row=1, column=1, padx=12, pady=(6, 6), sticky="ew")

        # Step 3: Flex
        flex_box = ctk.CTkFrame(steps, corner_radius=10)
        flex_box.grid(row=2, column=0, padx=12, pady=(6, 12), sticky="ew")
        flex_box.grid_columnconfigure((0, 1, 2), weight=1)

        ctk.CTkLabel(
            flex_box,
            text="3) Flex Calibration",
            font=ctk.CTkFont(weight="bold"),
        ).grid(row=0, column=0, columnspan=3, padx=12, pady=(10, 6), sticky="w")

        self.btn_flex_straight = ctk.CTkButton(
            flex_box,
            text="Capture STRAIGHT",
            command=lambda: self._start_flex("straight"),
        )
        self.btn_flex_relaxed = ctk.CTkButton(
            flex_box,
            text="Capture RELAXED",
            command=lambda: self._start_flex("relaxed"),
        )
        self.btn_flex_closed = ctk.CTkButton(
            flex_box,
            text="Capture CLOSED",
            command=lambda: self._start_flex("closed"),
        )

        self.btn_flex_straight.grid(row=1, column=0, padx=8, pady=(0, 10), sticky="ew")
        self.btn_flex_relaxed.grid(row=1, column=1, padx=8, pady=(0, 10), sticky="ew")
        self.btn_flex_closed.grid(row=1, column=2, padx=8, pady=(0, 10), sticky="ew")

        self.lbl_flex = ctk.CTkLabel(
            steps,
            text="Status: Not done (need STRAIGHT + RELAXED + CLOSED)",
            anchor="w",
            justify="left",
        )
        self.lbl_flex.grid(row=2, column=1, padx=12, pady=(6, 12), sticky="ew")

        # ----------------------------
        # Final steps
        # ----------------------------
        final_box = ctk.CTkFrame(content, corner_radius=12)
        final_box.grid(row=2, column=0, padx=6, pady=(0, 12), sticky="ew")
        final_box.grid_columnconfigure((0, 1), weight=1)

        self.btn_neutral = ctk.CTkButton(
            final_box,
            text="4) Save Ready Pose",
            command=self._set_neutral,
        )
        self.btn_neutral.grid(row=0, column=0, padx=12, pady=(12, 6), sticky="ew")

        self.lbl_neutral = ctk.CTkLabel(final_box, text="Status: Not done", anchor="w")
        self.lbl_neutral.grid(row=0, column=1, padx=12, pady=(12, 6), sticky="ew")

        # ----------------------------
        # Actions
        # ----------------------------
        actions = ctk.CTkFrame(content, corner_radius=12)
        actions.grid(row=3, column=0, padx=6, pady=(0, 12), sticky="ew")
        actions.grid_columnconfigure((0, 1, 2), weight=1)

        self.btn_cancel = ctk.CTkButton(actions, text="Cancel Step", command=self._cancel_all_jobs)
        self.btn_cancel.grid(row=0, column=0, padx=12, pady=12, sticky="ew")

        self.btn_to_conn = ctk.CTkButton(actions, text="Back to Connections", command=self._go_connections)
        self.btn_to_conn.grid(row=0, column=1, padx=12, pady=12, sticky="ew")

        self.btn_to_run = ctk.CTkButton(actions, text="Open RUN", command=self._go_run)
        self.btn_to_run.grid(row=0, column=2, padx=12, pady=12, sticky="ew")

        # ----------------------------
        # Log area
        # ----------------------------
        log_frame = ctk.CTkFrame(content, corner_radius=12)
        log_frame.grid(row=4, column=0, padx=6, pady=(0, 6), sticky="ew")
        log_frame.grid_columnconfigure(0, weight=1)

        hdr = ctk.CTkFrame(log_frame, corner_radius=8)
        hdr.grid(row=0, column=0, padx=12, pady=(12, 8), sticky="ew")
        hdr.grid_columnconfigure(0, weight=1)

        ctk.CTkLabel(hdr, text="Log", font=ctk.CTkFont(weight="bold")).grid(
            row=0, column=0, padx=10, pady=8, sticky="w"
        )

        ctk.CTkButton(hdr, text="Clear", width=70, command=self._log_clear).grid(
            row=0, column=1, padx=6, pady=8, sticky="e"
        )

        ctk.CTkButton(hdr, text="Copy", width=70, command=self._log_copy).grid(
            row=0, column=2, padx=(0, 10), pady=8, sticky="e"
        )

        self.log_box = ctk.CTkTextbox(log_frame, height=200)
        self.log_box.grid(row=1, column=0, padx=12, pady=(0, 12), sticky="ew")

        self.log("Ready.")
        self._refresh_labels()

    # ----------------------------
    # ScreenBase interface
    # ----------------------------
    def log(self, msg: str) -> None:
        ts = time.strftime("%H:%M:%S")
        try:
            self.log_box.insert("end", f"[{ts}] {msg}\n")
            self.log_box.see("end")
        except Exception:
            pass

    def on_show(self) -> None:
        self._sync_live_state()

        self._collect = None
        self._job_collect = None
        self._refresh_labels()
        self._start_polling()

    def on_hide(self) -> None:
        self._stop_polling()
        self._cancel_all_jobs()

    # ----------------------------
    # Live state sync
    # ----------------------------
    def _sync_live_state(self) -> None:
        s = self.app.app_state

        # Glove state
        try:
            if self.app.backend.glove_io is not None:
                ghealth = self.app.backend.glove_io.get_glove_health()
                s.glove_connected = bool(ghealth.get("connected", False))
            else:
                s.glove_connected = False
        except Exception:
            s.glove_connected = False

        if not s.glove_connected:
            s.glove_port = ""
            s.start_gesture_done = False
            s.calib_done = False

        # Arm state
        try:
            arm_link = getattr(self.app.backend, "_arm", None)
            if arm_link is not None and hasattr(arm_link, "get_arm_health"):
                ahealth = arm_link.get_arm_health()
                s.arm_connected = bool(ahealth.get("connected", False))
            else:
                s.arm_connected = False
        except Exception:
            s.arm_connected = False

        if not s.arm_connected:
            s.arm_port = ""
            s.is_stopped = True
            s.run_mode = "MANUAL"

    # ----------------------------
    # Polling helpers
    # ----------------------------
    def _start_polling(self) -> None:
        self._stop_polling()
        self._poll_once()

    def _stop_polling(self) -> None:
        self._cancel_job(self._job_poll)
        self._job_poll = None

    def _poll_once(self) -> None:
        prev_glove = bool(self.app.app_state.glove_connected)
        prev_arm = bool(self.app.app_state.arm_connected)

        self._sync_live_state()
        self._refresh_labels()

        now_glove = bool(self.app.app_state.glove_connected)
        now_arm = bool(self.app.app_state.arm_connected)

        if prev_glove and not now_glove:
            self.log("Glove disconnected.")
            self.app.set_status("Glove disconnected.")
            self._cancel_all_jobs()

        if prev_arm and not now_arm:
            self.log("Arm disconnected.")
            self.app.set_status("Arm disconnected.")

        self._job_poll = self.after(250, self._poll_once)

    # ----------------------------
    # Log helpers
    # ----------------------------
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
            self.app.set_status("Log copied.")
        except Exception:
            self.app.set_status("Copy failed.")

    # ----------------------------
    # Glove helpers
    # ----------------------------
    def _pkt_now(self):
        try:
            return self.app.backend.glove_io.get_latest_packet_now()
        except Exception:
            return None

    def _require_glove(self) -> bool:
        if not self.app.app_state.glove_connected:
            self.app.set_status("Connect glove first.")
            self.log("Connect the glove first.")
            return False

        try:
            if self.app.backend.glove_io is None:
                self.app.set_status("Need live glove data.")
                self.log("Live glove data is required.")
                return False

            ghealth = self.app.backend.glove_io.get_glove_health()
            if not ghealth.get("fresh", False):
                self.app.set_status("Need live glove data.")
                self.log("Glove data is stale.")
                return False

        except Exception:
            self.app.set_status("Need live glove data.")
            self.log("Could not verify glove data.")
            return False

        return True

    # ----------------------------
    # after() job helpers
    # ----------------------------
    def _cancel_job(self, job_id: int | None) -> None:
        if job_id is None:
            return
        try:
            self.after_cancel(job_id)
        except Exception:
            pass

    def _cancel_all_jobs(self) -> None:
        """Cancel all active calibration jobs and clear the current step state."""
        was_busy = (
            self._job_collect is not None
            or self._collect is not None
        )

        self._cancel_job(self._job_collect)

        self._job_collect = None
        self._collect = None

        if was_busy:
            self.log("Step canceled.")

        self._refresh_labels()

    def _block_if_busy(self) -> bool:
        if self._collect is not None:
            self.log("Another step is already running.")
            self.app.set_status("Another step is already running.")
            return True
        return False

    # ----------------------------
    # Labels / overall state
    # ----------------------------
    def _refresh_labels(self) -> None:
        cd = self.app.app_state.calib_data

        # Gyro
        if "gyro_bias" in cd:
            gb = cd["gyro_bias"]
            self.lbl_gyro.configure(text=f"Status: Done (gx={gb[0]:.3f}, gy={gb[1]:.3f}, gz={gb[2]:.3f})")
        else:
            self.lbl_gyro.configure(text="Status: Not done")

        # Yaw
        yaw = cd.get("yaw_calib", {})
        ok_yaw = isinstance(yaw, dict) and all(k in yaw for k in ("right", "center", "left"))
        if ok_yaw:
            self.lbl_yaw.configure(text="Status: Done (RIGHT + CENTER + LEFT)")
        else:
            have = []
            if isinstance(yaw, dict):
                for k in ("right", "center", "left"):
                    if k in yaw:
                        have.append(k.upper())
            self.lbl_yaw.configure(text=f"Status: Not done (have: {', '.join(have) if have else 'none'})")

        # Flex
        flex = cd.get("flex_calib", None)
        if isinstance(flex, list) and len(flex) == 3:
            self.lbl_flex.configure(text="Status: Done (3 fingers)")
        else:
            poses = cd.get("flex_poses", {})
            have = []
            if isinstance(poses, dict):
                for k in ("straight", "relaxed", "closed"):
                    if k in poses:
                        have.append(k.upper())
            self.lbl_flex.configure(text=f"Status: Not done (have poses: {', '.join(have) if have else 'none'})")

        # Neutral checkpoint
        self.lbl_neutral.configure(text="Status: Done" if cd.get("neutral", False) else "Status: Not done")

        # Overall calibration state
        gyro_ok = "gyro_bias" in cd
        flex_ok = isinstance(flex, list) and len(flex) == 3
        neutral_ok = bool(cd.get("neutral", False))
        self.app.app_state.calib_done = bool(gyro_ok and ok_yaw and flex_ok and neutral_ok)
        self.app.app_state.start_gesture_done = neutral_ok

        # RUN button state
        try:
            can_run = False
            if self.app.app_state.calib_done and self.app.app_state.arm_connected:
                arm_link = getattr(self.app.backend, "_arm", None)
                if arm_link is not None and hasattr(arm_link, "get_arm_health"):
                    ahealth = arm_link.get_arm_health()
                    can_run = bool(ahealth.get("fresh", False))

            self.btn_to_run.configure(state=("normal" if can_run else "disabled"))
        except Exception:
            pass

    # ----------------------------
    # Step 1: Gyro bias
    # ----------------------------
    def _start_gyro(self) -> None:
        if not self._require_glove():
            return
        if self._block_if_busy():
            return

        self._collect = {
            "type": "gyro",
            "need": self.GYRO_SAMPLES,
            "cnt": 0,
            "sum": [0.0, 0.0, 0.0],
        }

        self.app.set_status("Collecting gyro samples...")
        self.log(f"Collecting {self.GYRO_SAMPLES} gyro samples.")
        self._tick_collect()

    # ----------------------------
    # Step 2: Yaw
    # ----------------------------
    def _start_yaw(self, which: str) -> None:
        if not self._require_glove():
            return
        if self._block_if_busy():
            return

        which = which.lower().strip()
        if which not in ("right", "center", "left"):
            self.log("Yaw capture error: invalid target.")
            return

        self._collect = {
            "type": "yaw",
            "which": which,
            "need": self.YAW_SAMPLES,
            "cnt": 0,
            "sum": [0.0, 0.0, 0.0],
        }

        self.app.set_status(f"Capturing yaw: {which.upper()}")
        self.log(f"Capturing {which.upper()} yaw.")
        self._tick_collect()

    # ----------------------------
    # Step 3: Flex
    # ----------------------------
    def _start_flex(self, pose: str) -> None:
        if not self._require_glove():
            return
        if self._block_if_busy():
            return

        pose = pose.lower().strip()
        if pose not in ("straight", "relaxed", "closed"):
            self.log("Flex capture error: invalid pose.")
            return

        self._collect = {
            "type": "flex",
            "pose": pose,
            "need": self.FLEX_SAMPLES,
            "cnt": 0,
            "sum": [0.0, 0.0, 0.0],
        }

        self.app.set_status(f"Capturing flex: {pose.upper()}")
        self.log(f"Capturing {pose.upper()} flex.")
        self._tick_collect()

    # ----------------------------
    # Step 4: Neutral pose
    # ----------------------------
    def _set_neutral(self) -> None:
        if not self._require_glove():
            return
        if self._block_if_busy():
            return

        self.app.app_state.calib_data["neutral"] = True
        self.app.set_status("Ready pose saved.")
        self.log("Ready pose saved.")
        self._refresh_labels()

    # ----------------------------
    # Sampling loop
    # ----------------------------
    def _tick_collect(self) -> None:
        if self._collect is None:
            self._job_collect = None
            return

        pkt = self._pkt_now()
        if pkt is None:
            try:
                ghealth = self.app.backend.glove_io.get_glove_health()
            except Exception:
                ghealth = {}

            if not ghealth.get("fresh", False):
                self._job_collect = None
                self._collect = None
                self.app.app_state.glove_connected = False
                self.app.app_state.glove_port = ""
                self.app.app_state.calib_done = False
                self.app.app_state.start_gesture_done = False
                self.app.set_status("Step canceled.")
                self.log("Step canceled: glove data lost.")
                self._refresh_labels()
                return

            self._job_collect = self.after(self.NO_PKT_RETRY_MS, self._tick_collect)
            return

        typ = self._collect["type"]

        if typ == "gyro":
            gx, gy, gz = pkt.get("gyro_raw", (0, 0, 0))
            self._collect["sum"][0] += gx
            self._collect["sum"][1] += gy
            self._collect["sum"][2] += gz

        elif typ == "yaw":
            mx, my, mz = pkt.get("mag_raw", (0, 0, 0))
            self._collect["sum"][0] += mx
            self._collect["sum"][1] += my
            self._collect["sum"][2] += mz

        elif typ == "flex":
            f1, f2, f3 = pkt.get("flex", (0, 0, 0))
            self._collect["sum"][0] += f1
            self._collect["sum"][1] += f2
            self._collect["sum"][2] += f3

        self._collect["cnt"] += 1
        cnt = self._collect["cnt"]
        need = self._collect["need"]

        if cnt == 1 or (cnt % self.PROGRESS_EVERY == 0):
            self.log(f"{typ.upper()}: {cnt}/{need}")

        if cnt >= need:
            self._finish_collect()
            return

        self._job_collect = self.after(self.TICK_MS, self._tick_collect)

    def _finish_collect(self) -> None:
        c = self._collect
        self._collect = None
        self._job_collect = None

        if c is None:
            return

        cd = self.app.app_state.calib_data

        if c["type"] == "gyro":
            cnt = max(1, c["cnt"])
            sx, sy, sz = c["sum"]
            scale = float(self.app.backend.config.GYRO_SCALE_DPS_PER_LSB)
            bias = ((sx / cnt) * scale, (sy / cnt) * scale, (sz / cnt) * scale)

            cd["gyro_bias"] = bias
            self.app.set_status("Gyro step complete.")
            self.log(f"Gyro saved: gx={bias[0]:.3f}, gy={bias[1]:.3f}, gz={bias[2]:.3f}")

        elif c["type"] == "yaw":
            cnt = max(1, c["cnt"])
            sx, sy, sz = c["sum"]
            scale = float(self.app.backend.config.MAG_SCALE_GAUSS_PER_LSB)
            avg = ((sx / cnt) * scale, (sy / cnt) * scale, (sz / cnt) * scale)

            yaw = cd.get("yaw_calib", {})
            if not isinstance(yaw, dict):
                yaw = {}

            yaw[c["which"]] = avg
            cd["yaw_calib"] = yaw

            self.app.set_status("Yaw step complete.")
            self.log(f"Yaw {c['which'].upper()} saved.")

        elif c["type"] == "flex":
            cnt = max(1, c["cnt"])
            sx, sy, sz = c["sum"]
            avg = [sx / cnt, sy / cnt, sz / cnt]

            poses = cd.get("flex_poses", {})
            if not isinstance(poses, dict):
                poses = {}

            poses[c["pose"]] = avg
            cd["flex_poses"] = poses

            self.app.set_status("Flex step complete.")
            self.log(f"Flex {c['pose'].upper()} saved.")

            if all(k in poses for k in ("straight", "relaxed", "closed")):
                straight = poses["straight"]
                relaxed = poses["relaxed"]
                closed = poses["closed"]

                flex_calib = []
                for i in range(3):
                    open_v = straight[i]
                    mid_v = relaxed[i]
                    cls_v = closed[i]
                    direction = 1 if cls_v > open_v else -1
                    flex_calib.append(
                        {"dir": direction, "open": open_v, "mid": mid_v, "closed": cls_v}
                    )

                cd["flex_calib"] = flex_calib
                self.log("Flex calibration ready.")

        self._refresh_labels()

    # ----------------------------
    # Navigation
    # ----------------------------
    def _go_connections(self) -> None:
        self._stop_polling()
        self._cancel_all_jobs()
        self.app.show_screen("connections")

    def _go_run(self) -> None:
        self._stop_polling()
        self._cancel_all_jobs()

        if not self.app.app_state.arm_connected:
            self.app.set_status("Connect arm first.")
            self.log("Connect the arm first.")
            return

        try:
            arm_link = getattr(self.app.backend, "_arm", None)
            if arm_link is None or not hasattr(arm_link, "get_arm_health"):
                self.app.set_status("Need live arm feedback.")
                self.log("Live arm feedback is required.")
                return

            ahealth = arm_link.get_arm_health()
            if not ahealth.get("fresh", False):
                self.app.set_status("Need live arm feedback.")
                self.log("Arm feedback is stale.")
                return

        except Exception:
            self.app.set_status("Need live arm feedback.")
            self.log("Could not verify arm feedback.")
            return

        if not self.app.app_state.calib_done:
            self.app.set_status("Finish calibration first.")
            self.log("Finish calibration first.")
            return

        self.app.show_screen("run")


def install_into_app(app: ArmGloveApp) -> None:
    """Install the Calibration screen into the main application."""
    screen = CalibrationScreen(app.container, app)
    app.replace_screen("calibration", screen)
