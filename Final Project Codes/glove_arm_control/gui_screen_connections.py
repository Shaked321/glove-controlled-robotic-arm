"""
File: gui_screen_connections.py
Project: Robotic Arm + Smart Glove
Authors: Shaked Ganah and Shahar Kanias

Description:
    Connection screen for the GUI.

    This screen lets the user:
    - choose COM ports for the arm and glove
    - connect and disconnect each device
    - auto-detect the arm port
    - continue only when the needed device is ready

Notes:
    - Logs are written only to this screen log box.
    - Port auto-detection runs only on user request.
    - UI buttons are updated according to the current backend state.
"""

from __future__ import annotations

import time
import tkinter as tk

import customtkinter as ctk

from gui_v1_main import ScreenBase, ArmGloveApp


class ConnectionsScreen(ScreenBase):
    def __init__(self, master: tk.Misc, app: ArmGloveApp) -> None:
        super().__init__(master, app)

        self.grid_columnconfigure(0, weight=1)
        self.grid_rowconfigure(0, weight=1)

        self._poll_job = None

        outer = ctk.CTkFrame(self, corner_radius=12)
        outer.grid(row=0, column=0, padx=18, pady=18, sticky="nsew")
        outer.grid_columnconfigure(0, weight=1)
        outer.grid_rowconfigure(5, weight=1)

        title = ctk.CTkLabel(
            outer,
            text="Connections",
            font=ctk.CTkFont(size=20, weight="bold"),
        )
        title.grid(row=0, column=0, padx=16, pady=(16, 6), sticky="w")

        subtitle = ctk.CTkLabel(
            outer,
            text=(
                "Choose the device ports and connect both devices.\n"
                "Use Auto-Detect Arm if you are not sure which port is the arm."
            ),
            justify="left",
        )
        subtitle.grid(row=1, column=0, padx=16, pady=(0, 12), sticky="w")

        ports_frame = ctk.CTkFrame(outer, corner_radius=12)
        ports_frame.grid(row=2, column=0, padx=16, pady=(0, 16), sticky="ew")
        ports_frame.grid_columnconfigure(0, weight=1)
        ports_frame.grid_columnconfigure(1, weight=1)

        self.arm_card = self._build_device_card(
            master=ports_frame,
            title="Robotic Arm (Arduino Mega)",
            row=0,
            col=0,
            connect_cb=self._connect_arm,
            disconnect_cb=self._disconnect_arm,
        )

        self.glove_card = self._build_device_card(
            master=ports_frame,
            title="Smart Glove (Bluetooth / Serial)",
            row=0,
            col=1,
            connect_cb=self._connect_glove,
            disconnect_cb=self._disconnect_glove,
        )

        actions = ctk.CTkFrame(outer, corner_radius=12)
        actions.grid(row=3, column=0, padx=16, pady=(0, 16), sticky="ew")
        actions.grid_columnconfigure((0, 1, 2, 3), weight=1)

        self.btn_refresh = ctk.CTkButton(actions, text="Refresh Ports", command=self._refresh_ports)
        self.btn_refresh.grid(row=0, column=0, padx=10, pady=12, sticky="ew")

        self.btn_autodetect = ctk.CTkButton(actions, text="Auto-Detect Arm", command=self._auto_detect_arm)
        self.btn_autodetect.grid(row=0, column=1, padx=10, pady=12, sticky="ew")

        self.btn_to_calib = ctk.CTkButton(actions, text="Open Calibration", command=self._go_calibration)
        self.btn_to_calib.grid(row=0, column=2, padx=10, pady=12, sticky="ew")

        self.btn_to_run = ctk.CTkButton(actions, text="Open RUN", command=self._go_run)
        self.btn_to_run.grid(row=0, column=3, padx=10, pady=12, sticky="ew")

        ctk.CTkLabel(
            outer,
            text="Log",
            font=ctk.CTkFont(weight="bold"),
        ).grid(row=4, column=0, padx=16, pady=(0, 6), sticky="w")

        self.log_box = ctk.CTkTextbox(outer)
        self.log_box.grid(row=5, column=0, padx=16, pady=(0, 16), sticky="nsew")

        self.log("Ready.")
        self._refresh_ports()
        self._update_ui_from_state()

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
        self._start_polling()

    def on_hide(self) -> None:
        self._stop_polling()

    # ----------------------------
    # Polling helpers
    # ----------------------------
    def _start_polling(self) -> None:
        self._stop_polling()
        self._poll_once()

    def _stop_polling(self) -> None:
        try:
            if self._poll_job is not None:
                self.after_cancel(self._poll_job)
        except Exception:
            pass
        self._poll_job = None

    def _poll_once(self) -> None:
        try:
            prev_glove = bool(self.app.app_state.glove_connected)
            prev_arm = bool(self.app.app_state.arm_connected)

            self._sync_state_from_backend()
            self._update_ui_from_state()

            now_glove = bool(self.app.app_state.glove_connected)
            now_arm = bool(self.app.app_state.arm_connected)

            if prev_glove and not now_glove:
                self.log("Glove disconnected.")
                self.app.set_status("Glove disconnected.")

            if prev_arm and not now_arm:
                self.log("Arm disconnected.")
                self.app.set_status("Arm disconnected.")

        except Exception:
            pass

        self._poll_job = self.after(250, self._poll_once)

    # ----------------------------
    # UI builders
    # ----------------------------
    def _build_device_card(
        self,
        master: tk.Misc,
        title: str,
        row: int,
        col: int,
        connect_cb,
        disconnect_cb,
    ):
        card = ctk.CTkFrame(master, corner_radius=12)
        card.grid(row=row, column=col, padx=12, pady=12, sticky="nsew")
        card.grid_columnconfigure(0, weight=1)

        ctk.CTkLabel(
            card,
            text=title,
            font=ctk.CTkFont(size=16, weight="bold"),
        ).grid(row=0, column=0, padx=14, pady=(14, 6), sticky="w")

        row_ports = ctk.CTkFrame(card, corner_radius=10)
        row_ports.grid(row=1, column=0, padx=14, pady=(0, 10), sticky="ew")
        row_ports.grid_columnconfigure(0, weight=1)

        opt = ctk.CTkOptionMenu(row_ports, values=["(none)"])
        opt.grid(row=0, column=0, padx=10, pady=10, sticky="ew")

        row_btns = ctk.CTkFrame(card, corner_radius=10)
        row_btns.grid(row=2, column=0, padx=14, pady=(0, 12), sticky="ew")
        row_btns.grid_columnconfigure(0, weight=1)
        row_btns.grid_columnconfigure(1, weight=1)

        btn_connect = ctk.CTkButton(row_btns, text="Connect", command=connect_cb)
        btn_disconnect = ctk.CTkButton(row_btns, text="Disconnect", command=disconnect_cb)

        btn_connect.grid(row=0, column=0, padx=8, pady=10, sticky="ew")
        btn_disconnect.grid(row=0, column=1, padx=8, pady=10, sticky="ew")

        status = ctk.CTkLabel(card, text="Status: DISCONNECTED", anchor="w")
        status.grid(row=3, column=0, padx=14, pady=(0, 14), sticky="ew")

        return {
            "opt": opt,
            "status": status,
            "btn_connect": btn_connect,
            "btn_disconnect": btn_disconnect,
        }

    def _set_actions_enabled(self, enabled: bool) -> None:
        """Enable or disable the main screen actions to avoid repeated clicks."""
        state = "normal" if enabled else "disabled"

        for widget in (self.btn_refresh, self.btn_autodetect, self.btn_to_calib, self.btn_to_run):
            try:
                widget.configure(state=state)
            except Exception:
                pass

        for card in (self.arm_card, self.glove_card):
            try:
                card["btn_connect"].configure(state=state)
                card["btn_disconnect"].configure(state=state)
                card["opt"].configure(state=state)
            except Exception:
                pass

    # ----------------------------
    # Port handling
    # ----------------------------
    def _refresh_ports(self) -> None:
        ports = self.app.backend.list_serial_ports()
        if not ports:
            ports = ["(none)"]

        cur_arm_label = self.arm_card["opt"].get()
        cur_glove_label = self.glove_card["opt"].get()

        self.arm_card["opt"].configure(values=ports)
        self.glove_card["opt"].configure(values=ports)

        self.arm_card["opt"].set(cur_arm_label if cur_arm_label in ports else ports[0])
        self.glove_card["opt"].set(cur_glove_label if cur_glove_label in ports else ports[0])

        self.log("Ports updated.")
        self._sync_state_from_backend()
        self._update_ui_from_state()

    def _port_only(self, label: str) -> str:
        """Convert a UI port label such as 'COM8 - USB Serial' into 'COM8'."""
        return self.app.backend.parse_port_label(label)

    # ----------------------------
    # Connection actions
    # ----------------------------
    def _connect_arm(self) -> None:
        port = self._port_only(self.arm_card["opt"].get())
        if not port or port == "(none)":
            self.log("Select an arm port first.")
            return

        try:
            self.app.backend.connect_arm(port)

            s = self.app.app_state
            s.arm_connected = True
            s.arm_port = port
            s.is_stopped = True

            self.app.set_status("Arm connected.")
            self.log(f"Arm connected on {port}.")

        except Exception as e:
            s = self.app.app_state
            s.arm_connected = False
            s.arm_port = ""
            s.is_stopped = True

            self.app.set_status("Arm connection failed.")
            self.log(f"Arm connection failed: {e}")

        self._sync_state_from_backend()
        self._update_ui_from_state()

    def _disconnect_arm(self) -> None:
        try:
            self.app.backend.disconnect_arm()
        except Exception:
            pass

        s = self.app.app_state
        s.arm_connected = False
        s.arm_port = ""
        s.is_stopped = True

        self.app.set_status("Arm disconnected.")
        self.log("Arm disconnected.")
        self._sync_state_from_backend()
        self._update_ui_from_state()

    def _connect_glove(self) -> None:
        port = self._port_only(self.glove_card["opt"].get())
        if not port or port == "(none)":
            self.log("Select a glove port first.")
            return

        try:
            actual_port = self.app.backend.connect_glove(port)

            s = self.app.app_state
            s.glove_connected = True
            s.glove_port = actual_port

            self.app.set_status("Glove connected.")
            self.log(f"Glove connected on {actual_port}.")

        except Exception as e:
            s = self.app.app_state
            s.glove_connected = False
            s.glove_port = ""
            s.start_gesture_done = False
            s.calib_done = False

            self.app.set_status("Glove connection failed.")
            self.log(f"Glove connection failed: {e}")

        self._sync_state_from_backend()
        self._update_ui_from_state()

    def _disconnect_glove(self) -> None:
        try:
            self.app.backend.disconnect_glove()
        except Exception:
            pass

        s = self.app.app_state
        s.glove_connected = False
        s.glove_port = ""
        s.start_gesture_done = False
        s.calib_done = False

        self.app.set_status("Glove disconnected.")
        self.log("Glove disconnected.")
        self._sync_state_from_backend()
        self._update_ui_from_state()

    # ----------------------------
    # Auto-detect arm
    # ----------------------------
    def _auto_detect_arm(self) -> None:
        self._set_actions_enabled(False)
        self.log("Searching for arm...")

        try:
            found_port = self.app.backend.connect_arm_auto()

            s = self.app.app_state
            s.arm_connected = True
            s.arm_port = found_port
            s.is_stopped = True

            try:
                self.arm_card["opt"].set(found_port)
            except Exception:
                pass

            self.app.set_status(f"Arm found: {found_port}")
            self.log(f"Arm found on {found_port}.")

        except Exception as e:
            self.app.set_status("Arm search failed.")
            self.log(f"Arm search failed: {e}")

        self._set_actions_enabled(True)
        self._sync_state_from_backend()
        self._update_ui_from_state()

    # ----------------------------
    # Navigation
    # ----------------------------
    def _go_calibration(self) -> None:
        self._sync_state_from_backend()

        if not self.app.app_state.glove_connected:
            self.log("Connect the glove first.")
            self.app.set_status("Connect the glove first.")
            return

        try:
            if self.app.backend.glove_io is None:
                self.log("Live glove data is required.")
                self.app.set_status("Live glove data is required.")
                return

            ghealth = self.app.backend.glove_io.get_glove_health()
            if not ghealth.get("fresh", False):
                self.log("Glove data is stale.")
                self.app.set_status("Glove data is stale.")
                return

        except Exception:
            self.log("Could not verify glove data.")
            self.app.set_status("Could not verify glove data.")
            return

        self.app.show_screen("calibration")

    def _go_run(self) -> None:
        self._sync_state_from_backend()

        if not self.app.app_state.arm_connected:
            self.log("Connect the arm first.")
            self.app.set_status("Connect the arm first.")
            return

        try:
            arm_link = getattr(self.app.backend, "_arm", None)
            if arm_link is None or not hasattr(arm_link, "get_arm_health"):
                self.log("Live arm feedback is required.")
                self.app.set_status("Live arm feedback is required.")
                return

            ahealth = arm_link.get_arm_health()
            if not ahealth.get("fresh", False):
                self.log("Arm feedback is stale.")
                self.app.set_status("Arm feedback is stale.")
                return

        except Exception:
            self.log("Could not verify arm feedback.")
            self.app.set_status("Could not verify arm feedback.")
            return

        self.app.show_screen("run")

    # ----------------------------
    # Backend state sync
    # ----------------------------
    def _sync_state_from_backend(self) -> None:
        s = self.app.app_state

        # Glove state
        try:
            if self.app.backend.glove_io is not None:
                ghealth = self.app.backend.glove_io.get_glove_health()
                s.glove_connected = bool(ghealth.get("connected", False))
                if not s.glove_connected:
                    s.glove_port = ""
                    s.start_gesture_done = False
                    s.calib_done = False
        except Exception:
            s.glove_connected = False
            s.glove_port = ""
            s.start_gesture_done = False
            s.calib_done = False

        # Arm state
        try:
            arm_link = getattr(self.app.backend, "_arm", None)
            if arm_link is not None and hasattr(arm_link, "get_arm_health"):
                ahealth = arm_link.get_arm_health()
                s.arm_connected = bool(ahealth.get("connected", False))
                if not s.arm_connected:
                    s.arm_port = ""
                    s.is_stopped = True
                    s.run_mode = "MANUAL"
                    s.start_gesture_done = False
        except Exception:
            s.arm_connected = False
            s.arm_port = ""
            s.is_stopped = True
            s.run_mode = "MANUAL"
            s.start_gesture_done = False

    # ----------------------------
    # UI refresh
    # ----------------------------
    def _update_ui_from_state(self) -> None:
        s = self.app.app_state

        self.arm_card["status"].configure(
            text="Status: "
            + ("CONNECTED" if s.arm_connected else "DISCONNECTED")
            + (f" ({s.arm_port})" if s.arm_port else "")
        )

        self.glove_card["status"].configure(
            text="Status: "
            + ("CONNECTED" if s.glove_connected else "DISCONNECTED")
            + (f" ({s.glove_port})" if s.glove_port else "")
        )

        try:
            self.arm_card["btn_connect"].configure(state=("disabled" if s.arm_connected else "normal"))
            self.arm_card["btn_disconnect"].configure(state=("normal" if s.arm_connected else "disabled"))
        except Exception:
            pass

        try:
            self.glove_card["btn_connect"].configure(state=("disabled" if s.glove_connected else "normal"))
            self.glove_card["btn_disconnect"].configure(state=("normal" if s.glove_connected else "disabled"))
        except Exception:
            pass

        try:
            calib_ok = False
            run_ok = False

            try:
                if self.app.backend.glove_io is not None:
                    ghealth = self.app.backend.glove_io.get_glove_health()
                    calib_ok = bool(ghealth.get("connected", False) and ghealth.get("fresh", False))
            except Exception:
                calib_ok = False

            try:
                arm_link = getattr(self.app.backend, "_arm", None)
                if arm_link is not None and hasattr(arm_link, "get_arm_health"):
                    ahealth = arm_link.get_arm_health()
                    run_ok = bool(ahealth.get("connected", False) and ahealth.get("fresh", False))
            except Exception:
                run_ok = False

            self.btn_to_calib.configure(state=("normal" if calib_ok else "disabled"))
            self.btn_to_run.configure(state=("normal" if run_ok else "disabled"))

        except Exception:
            pass


def install_into_app(app: ArmGloveApp) -> None:
    """Install the Connections screen into the main application."""
    screen = ConnectionsScreen(app.container, app)
    app.replace_screen("connections", screen)
