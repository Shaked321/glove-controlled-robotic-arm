"""
File: gui_v1_main.py
Project: Robotic Arm + Smart Glove
Authors: Shaked Ganah and Shahar Kanias

Description:
    Main GUI application module.

    It defines:
    - shared app state
    - backend adapters for the arm and glove
    - the main window layout
    - screen navigation and global safety actions

Notes:
    - Logs are routed only to the currently active screen.
    - Screen lifecycle is handled through on_show() and on_hide().
    - Arm auto-detect is optional and triggered only from the Connections screen.
    - Direction commands are de-duplicated in the backend unless force=True is used.
"""

from __future__ import annotations

import time
import tkinter as tk
from dataclasses import dataclass, field
from typing import Optional, Dict, Any, Callable, Protocol

import customtkinter as ctk


# =============================
# Shared application state
# =============================

@dataclass
class AppState:
    """
    Shared GUI state used across all screens.

    The state is intentionally simple and contains only the values
    needed for navigation, UI display, and basic control logic.
    """

    # Connection state
    glove_connected: bool = False
    arm_connected: bool = False
    glove_port: str = ""
    arm_port: str = ""

    # Calibration state
    calib_done: bool = False
    start_gesture_done: bool = False

    # Run state
    run_mode: str = "MANUAL"   # "MANUAL" or "GLOVE"
    is_stopped: bool = True

    # Additional shared data
    last_diag: Dict[str, Any] = field(default_factory=dict)
    calib_data: Dict[str, Any] = field(default_factory=dict)

    # Status bar message
    status_text: str = "Ready."


# =============================
# Log sink protocol
# =============================

class LogSink(Protocol):
    """Small protocol for screens that support logging."""
    def log(self, msg: str) -> None:
        ...


# =============================
# Backend adapter
# =============================

class BackendAdapter:
    """
    Safe wrapper around the backend modules.

    Responsibilities:
    - Import glove_io, arm_io, and config once
    - Connect and disconnect the glove and the arm
    - Send commands to the arm
    - Provide small diagnostic snapshots for the GUI

    This class does not run any background probing by itself.
    Screens call its methods explicitly when needed.
    """

    def __init__(self) -> None:
        self._glove = None
        self._arm = None

        self.glove_io = None
        self.arm_io = None
        self.config = None

        self._imports_ok = False
        self._import_error = ""

        self._try_import_backend()

        # Used to avoid sending the same DIR command repeatedly
        self._last_dir_cmd: Optional[tuple[int, int, int, int, int, int]] = None

    # -----------------------------
    # Backend imports
    # -----------------------------
    def _try_import_backend(self) -> None:
        try:
            import glove_io  # type: ignore
            import arm_io    # type: ignore
            import config    # type: ignore

            self.glove_io = glove_io
            self.arm_io = arm_io
            self.config = config

            self._imports_ok = True
        except Exception as e:
            self._imports_ok = False
            self._import_error = str(e)

    def imports_ok(self) -> bool:
        return self._imports_ok

    def import_error(self) -> str:
        return self._import_error

    # -----------------------------
    # Serial port helpers
    # -----------------------------
    def list_serial_ports(self) -> list[str]:
        """
        Return user-friendly serial port labels for the GUI.
        Example: 'COM8 - USB-SERIAL CH340'
        """
        try:
            import serial.tools.list_ports  # type: ignore

            labels: list[str] = []
            for port in serial.tools.list_ports.comports():
                desc = (port.description or "").strip()
                manu = (port.manufacturer or "").strip()
                base = port.device
                extra = desc or manu
                labels.append(f"{base} - {extra}" if extra else base)

            return labels
        except Exception:
            return []

    @staticmethod
    def parse_port_label(label: str) -> str:
        """Convert a label like 'COM8 - USB Serial' into 'COM8'."""
        if not label:
            return ""
        return label.split(" - ", 1)[0].strip()

    # =========================
    # Glove connection
    # =========================
    def connect_glove(self, port: str) -> str:
        if not self._imports_ok:
            raise RuntimeError("Backend imports failed. Cannot connect glove.")

        port = port.strip()
        if not port:
            raise RuntimeError("Glove port is empty.")

        try:
            self.disconnect_glove()
        except Exception:
            pass

        try:
            self.config.GLOVE_PORT = port  # type: ignore[attr-defined]
        except Exception:
            pass

        try:
            setattr(self.glove_io, "GLOVE_PORT", port)
        except Exception:
            pass

        self.glove_io.init_glove_serial_auto()
        self.glove_io.start_glove_reader()

        timeout_sec = 6.0
        start_time = time.time()

        try:
            while time.time() - start_time < timeout_sec:
                try:
                    health = self.glove_io.get_glove_health()
                except Exception:
                    health = {}

                if health.get("fresh", False):
                    self._glove = self.glove_io
                    actual_port = health.get("port") or port
                    return str(actual_port)

                time.sleep(0.05)

            raise RuntimeError(
                "Glove connected but no valid packets were received.\n"
                "Common causes:\n"
                "1) Windows Bluetooth is connected but not opened correctly\n"
                "2) Wrong COM port selected\n"
                "3) Glove Arduino is not streaming packets"
            )

        except Exception:
            self.disconnect_glove()
            raise

    def disconnect_glove(self) -> None:
        """Stop the glove reader and close the glove connection if possible."""
        try:
            if self.glove_io is not None:
                self.glove_io.stop_glove_reader()
        except Exception:
            pass

        self._glove = None

    # =========================
    # Arm connection
    # =========================
    def connect_arm(self, port: str) -> None:
        if not self._imports_ok:
            raise RuntimeError("Backend imports failed. Cannot connect arm.")

        port = port.strip()
        if not port:
            raise RuntimeError("Arm port is empty.")

        try:
            self.disconnect_arm()
        except Exception:
            pass

        try:
            self.config.ARM_PORT = port  # type: ignore[attr-defined]
        except Exception:
            pass

        try:
            setattr(self.arm_io, "ARM_PORT", port)
        except Exception:
            pass

        link = self.arm_io.open_arm_serial()

        # Require valid @CUR feedback shortly after opening
        start_time = time.time()
        ok = False

        while time.time() - start_time < 2.0:
            try:
                health = link.get_arm_health()
                if health.get("fresh", False):
                    ok = True
                    break
            except Exception:
                pass
            time.sleep(0.05)

        if not ok:
            try:
                self.arm_io.close_arm_serial(link)
            except Exception:
                pass

            raise RuntimeError(
                f"Opened {port}, but no @CUR feedback was received.\n"
                f"This port is probably not the robotic arm.\n"
                f"Check the firmware and power connection."
            )

        self._arm = link
        self._last_dir_cmd = None

    def connect_arm_auto(self) -> str:
        """
        Try to auto-detect the arm port.

        The method scores available ports and tries the most likely
        candidates first until one of them responds correctly.
        """
        if not self._imports_ok:
            raise RuntimeError("Backend imports failed. Cannot auto-detect arm.")

        try:
            from serial.tools import list_ports  # type: ignore
        except Exception:
            raise RuntimeError("pyserial list_ports is not available.")

        ports = list(list_ports.comports())
        if not ports:
            raise RuntimeError("No COM ports detected.")

        def score(port) -> int:
            desc = (port.description or "").lower()
            manu = (port.manufacturer or "").lower()
            hwid = (port.hwid or "").lower()

            s = 0
            if "bluetooth" in desc or "bluetooth" in manu:
                s -= 100
            if "arduino" in desc or "arduino" in manu:
                s += 50
            if "mega" in desc:
                s += 30
            if "ch340" in desc or "wch" in manu or "vid:pid=1a86" in hwid:
                s += 25
            if "cp210" in desc or "silicon labs" in manu or "vid:pid=10c4" in hwid:
                s += 25
            if "ftdi" in desc or "ftdi" in manu:
                s += 20
            if "usb" in desc or "usb" in hwid:
                s += 10

            dev = (port.device or "").upper()
            if dev in ("COM1", "COM2"):
                s -= 20

            return s

        ports_sorted = sorted(ports, key=score, reverse=True)

        errors: list[str] = []
        for port in ports_sorted:
            dev = port.device
            if not dev:
                continue

            try:
                self.disconnect_arm()
            except Exception:
                pass

            try:
                self.connect_arm(dev)
                return dev
            except Exception as e:
                errors.append(f"{dev}: {e}")

        raise RuntimeError("Auto-detect failed. Tried ports:\n" + "\n".join(errors[:10]))

    def disconnect_arm(self) -> None:
        """Close the arm connection safely if it is open."""
        if self._arm is None:
            return

        try:
            try:
                self.arm_io.send_stop(self._arm)
            except Exception:
                pass

            self.arm_io.close_arm_serial(self._arm)
        finally:
            self._arm = None
            self._last_dir_cmd = None

    # -----------------------------
    # Raw arm write fallback
    # -----------------------------
    def _arm_write_line(self, line: str) -> None:
        """
        Fallback writer used if arm_io helper functions are unavailable.
        """
        if self._arm is None:
            return

        if not line.endswith("\n"):
            line += "\n"

        link = self._arm

        fn = getattr(link, "write_line", None)
        if callable(fn):
            fn(line)
            return

        fn = getattr(link, "write", None)
        if callable(fn):
            fn(line)
            return

        ser = getattr(link, "ser", None) or getattr(link, "serial", None)
        if ser is not None and hasattr(ser, "write"):
            ser.write(line.encode("utf-8", errors="ignore"))
            return

        raise RuntimeError("ArmLink does not expose a supported write method.")

    # =========================
    # Arm commands
    # =========================
    def send_stop_neutral(self) -> None:
        """
        Send STOP to the arm and clear DIR de-dup tracking.
        """
        if self._arm is None:
            return

        try:
            self.arm_io.send_stop(self._arm)
        except Exception:
            self._arm_write_line("<STOP>")
        finally:
            self._last_dir_cmd = None

    def send_start(self) -> None:
        """Send START to the arm."""
        if self._arm is None:
            return

        try:
            fn = getattr(self.arm_io, "send_start", None)
            if callable(fn):
                fn(self._arm)
            else:
                self._arm_write_line("<START>")
        finally:
            self._last_dir_cmd = None

    def send_park(self) -> None:
        """Send PARK to the arm."""
        if self._arm is None:
            return

        try:
            fn = getattr(self.arm_io, "send_park", None)
            if callable(fn):
                fn(self._arm)
            else:
                self._arm_write_line("<PARK>")
        finally:
            self._last_dir_cmd = None

    def send_hold(self) -> None:
        """Send a neutral DIR command (all zeros)."""
        if self._arm is None:
            return
        self.send_dir(0, 0, 0, 0, 0, 0)

    def send_dir(
        self,
        base: int,
        pitch: int,
        roll: int,
        j1: int,
        j2: int,
        grip: int,
        force: bool = False,
    ) -> None:
        """
        Send a DIR command to the arm.

        By default, repeated identical commands are filtered out.
        When force=True is used, de-duplication is bypassed.
        """
        if self._arm is None:
            return

        cmd = (int(base), int(pitch), int(roll), int(j1), int(j2), int(grip))

        if (not force) and (self._last_dir_cmd == cmd):
            return

        try:
            self.arm_io.send_dir(self._arm, *cmd)
        except Exception:
            self._arm_write_line(f"<{cmd[0]},{cmd[1]},{cmd[2]},{cmd[3]},{cmd[4]},{cmd[5]}>")

        self._last_dir_cmd = cmd

    # =========================
    # Diagnostics
    # =========================
    def _try_get_arm_status(self) -> Dict[str, Any]:
        """Try to read a status snapshot from the arm link."""
        if self._arm is None:
            return {"arm_connected": False}

        link = self._arm
        fn = getattr(link, "get_status", None)

        if callable(fn):
            try:
                st = fn()
                return {
                    "ts": getattr(st, "ts", 0.0),
                    "pitch": getattr(st, "pitch", 0),
                    "roll": getattr(st, "roll", 0),
                    "j1": getattr(st, "j1", 0),
                    "j2": getattr(st, "j2", 0),
                    "grip": getattr(st, "grip", 0),
                    "base": getattr(st, "base", 0),
                    "state": getattr(st, "state", 0),
                    "raw_line": getattr(st, "raw_line", ""),
                }
            except Exception as e:
                return {"arm_status_error": str(e)}

        st2 = getattr(link, "last_status", None)
        if isinstance(st2, dict):
            return st2

        line = getattr(link, "last_status_line", None)
        if isinstance(line, str):
            return {"raw_line": line}

        return {"note": "ArmLink has no get_status()."}

    def fetch_diagnostics_snapshot(self) -> Dict[str, Any]:
        """Build a small diagnostics dictionary for GUI display."""
        if not self._imports_ok:
            return {"error": "Backend imports failed."}

        snap: Dict[str, Any] = {"timestamp": time.strftime("%Y-%m-%d %H:%M:%S")}

        try:
            if self.glove_io is not None:
                snap["glove_health"] = self.glove_io.get_glove_health()
        except Exception:
            pass

        # Glove packet
        try:
            pkt = self.glove_io.get_latest_packet_now() if self.glove_io is not None else None
        except Exception as e:
            pkt = None
            snap["glove_error"] = str(e)

        snap["glove_pkt_ok"] = pkt is not None

        try:
            if self.glove_io is not None:
                snap["glove_port_name"] = self.glove_io.get_glove_health().get("port")
        except Exception:
            pass

        if pkt is not None:
            snap["flex_raw"] = tuple(pkt.get("flex", (None, None, None)))
            snap["accel_raw"] = tuple(pkt.get("accel_raw", (None, None, None)))
            snap["gyro_raw"] = tuple(pkt.get("gyro_raw", (None, None, None)))
            snap["mag_raw"] = tuple(pkt.get("mag_raw", (None, None, None)))
            snap["counter"] = pkt.get("counter", None)

        # Arm feedback
        try:
            st = self._try_get_arm_status()

            try:
                if self._arm is not None and hasattr(self._arm, "get_arm_health"):
                    snap["arm_health"] = self._arm.get_arm_health()
            except Exception:
                pass

            snap["arm_status_raw"] = st

            for key in ("pitch", "roll", "j1", "j2", "grip", "base", "state"):
                if key in st:
                    snap[f"arm_{key}"] = st[key]

            if self._arm is not None and hasattr(self._arm, "last_status_age_ms"):
                try:
                    snap["arm_last_status_age_ms"] = float(self._arm.last_status_age_ms())
                except Exception:
                    pass

        except Exception as e:
            snap["arm_status_error"] = str(e)

        return snap


# =============================
# UI widgets
# =============================

class HeaderBar(ctk.CTkFrame):
    def __init__(
        self,
        master: tk.Misc,
        app_state: AppState,
        on_nav: Callable[[str], None],
        on_stop: Callable[[], None],
    ) -> None:
        super().__init__(master, corner_radius=0)

        self.app_state = app_state
        self.on_nav = on_nav
        self.on_stop = on_stop

        self.grid_columnconfigure(0, weight=1)
        self.grid_columnconfigure(1, weight=1)
        self.grid_columnconfigure(2, weight=1)
        self.grid_columnconfigure(3, weight=2)
        self.grid_columnconfigure(4, weight=1)

        self.title = ctk.CTkLabel(
            self,
            text="Robotic Arm + Smart Glove - GUI",
            font=ctk.CTkFont(size=16, weight="bold"),
        )
        self.title.grid(row=0, column=0, padx=12, pady=10, sticky="w")

        self.btn_connections = ctk.CTkButton(self, text="Connections", command=lambda: self.on_nav("connections"))
        self.btn_calib = ctk.CTkButton(self, text="Calibration", command=lambda: self.on_nav("calibration"))
        self.btn_run = ctk.CTkButton(self, text="RUN", command=lambda: self.on_nav("run"))

        self.btn_connections.grid(row=0, column=1, padx=6, pady=10, sticky="ew")
        self.btn_calib.grid(row=0, column=2, padx=6, pady=10, sticky="ew")
        self.btn_run.grid(row=0, column=3, padx=6, pady=10, sticky="ew")

        self.btn_stop = ctk.CTkButton(
            self,
            text="STOP",
            fg_color="#B00020",
            hover_color="#8A0019",
            command=self.on_stop,
        )
        self.btn_stop.grid(row=0, column=4, padx=12, pady=10, sticky="ew")

    def set_nav_enabled(self, key: str, enabled: bool) -> None:
        btn = {
            "connections": self.btn_connections,
            "calibration": self.btn_calib,
            "run": self.btn_run,
        }.get(key)

        if btn is None:
            return

        btn.configure(state=("normal" if enabled else "disabled"))


class StatusBar(ctk.CTkFrame):
    def __init__(self, master: tk.Misc) -> None:
        super().__init__(master, corner_radius=0)
        self.grid_columnconfigure(0, weight=1)

        self.lbl = ctk.CTkLabel(self, text="Ready.", anchor="w")
        self.lbl.grid(row=0, column=0, padx=12, pady=8, sticky="ew")

    def set(self, text: str) -> None:
        self.lbl.configure(text=text)


class ScreenBase(ctk.CTkFrame):
    """
    Base class for GUI screens.

    Screens may override:
    - log()
    - on_show()
    - on_hide()
    """
    def __init__(self, master: tk.Misc, app: "ArmGloveApp") -> None:
        super().__init__(master)
        self.app = app

    def on_show(self) -> None:
        pass

    def on_hide(self) -> None:
        pass

    def log(self, msg: str) -> None:
        pass


# =============================
# Main app
# =============================

class ArmGloveApp(ctk.CTk):
    """
    Main GUI window.

    Responsibilities:
    - Hold shared application state
    - Hold the backend adapter
    - Manage screen registry and navigation
    - Route logs to the active screen only
    - Handle global STOP and shutdown
    """

    def __init__(self) -> None:
        super().__init__()

        ctk.set_appearance_mode("Dark")
        ctk.set_default_color_theme("blue")

        self.app_state = AppState()
        self.backend = BackendAdapter()

        self.title("Robotic Arm + Smart Glove - GUI")
        self.geometry("1020x680")
        self.minsize(920, 620)

        # Main layout
        self.grid_rowconfigure(1, weight=1)
        self.grid_columnconfigure(0, weight=1)

        self.header = HeaderBar(
            self,
            app_state=self.app_state,
            on_nav=self.show_screen,
            on_stop=self.safety_stop,
        )
        self.header.grid(row=0, column=0, sticky="ew")

        self.container = ctk.CTkFrame(self, corner_radius=12)
        self.container.grid(row=1, column=0, padx=12, pady=12, sticky="nsew")
        self.container.grid_rowconfigure(0, weight=1)
        self.container.grid_columnconfigure(0, weight=1)

        self.status = StatusBar(self)
        self.status.grid(row=2, column=0, sticky="ew")

        self.screens: Dict[str, ScreenBase] = {}
        self._active_key: str = "connections"

        self._register_placeholder_screens()

        from gui_screen_connections import install_into_app as install_connections
        install_connections(self)

        from gui_screen_calibration import install_into_app as install_calibration
        install_calibration(self)

        from gui_screen_run import install_into_app as install_run
        install_run(self)

        self._active_key = "connections"
        self.show_screen("connections")
        self.protocol("WM_DELETE_WINDOW", self.on_close)

        if not self.backend.imports_ok():
            self.log(
                "Backend import failed. Connection features may not work.\n"
                f"Import error: {self.backend.import_error()}"
            )

    # -----------------------------
    # Logging
    # -----------------------------
    def _active_screen(self) -> ScreenBase:
        return self.screens[self._active_key]

    def log(self, msg: str) -> None:
        """Send log text only to the active screen."""
        try:
            self._active_screen().log(msg)
        except Exception:
            pass

    def set_status(self, msg: str) -> None:
        self.app_state.status_text = msg
        self.refresh_status()

    # -----------------------------
    # Screen registry
    # -----------------------------
    def _register_placeholder_screens(self) -> None:
        """Create placeholder screens before the real ones are installed."""
        self.screens["connections"] = ScreenBase(self.container, self)
        self.screens["calibration"] = ScreenBase(self.container, self)
        self.screens["run"] = ScreenBase(self.container, self)

        for screen in self.screens.values():
            screen.grid(row=0, column=0, sticky="nsew")

    def replace_screen(self, key: str, screen: ScreenBase) -> None:
        """Replace an existing screen object in the screen registry."""
        if key in self.screens:
            self.screens[key].destroy()

        self.screens[key] = screen
        self.screens[key].grid(row=0, column=0, sticky="nsew")

    # -----------------------------
    # Navigation gating
    # -----------------------------
    def _can_enter_calibration(self) -> tuple[bool, str]:
        s = self.app_state

        if not s.glove_connected:
            return False, "Calibration requires glove connection."

        try:
            if self.backend.glove_io is None:
                return False, "Calibration requires glove stream."

            health = self.backend.glove_io.get_glove_health()
            if not health.get("fresh", False):
                return False, "Calibration requires live glove data."

        except Exception:
            return False, "Calibration requires live glove data."

        return True, ""

    def _can_enter_run(self) -> tuple[bool, str]:
        s = self.app_state

        if not s.arm_connected:
            return False, "RUN requires arm connection."

        try:
            if self.backend._arm is None:
                return False, "RUN requires arm feedback."

            health = self.backend._arm.get_arm_health()
            if not health.get("fresh", False):
                return False, "RUN requires live arm feedback."

        except Exception:
            return False, "RUN requires live arm feedback."

        return True, ""

    def _update_nav_buttons(self) -> None:
        s = self.app_state

        calib_ok = False
        run_ok = False

        try:
            if s.glove_connected and self.backend.glove_io is not None:
                ghealth = self.backend.glove_io.get_glove_health()
                calib_ok = bool(ghealth.get("fresh", False))
        except Exception:
            calib_ok = False

        try:
            if s.arm_connected and self.backend._arm is not None:
                ahealth = self.backend._arm.get_arm_health()
                run_ok = bool(ahealth.get("fresh", False))
        except Exception:
            run_ok = False

        self.header.set_nav_enabled("connections", True)
        self.header.set_nav_enabled("calibration", calib_ok)
        self.header.set_nav_enabled("run", run_ok)

    def show_screen(self, key: str) -> None:
        if key not in self.screens:
            self.set_status(f"Navigation error: unknown screen '{key}'")
            return

        if key == "calibration":
            ok, why = self._can_enter_calibration()
            if not ok:
                self.set_status(why)
                self.log(why)
                return

        if key == "run":
            ok, why = self._can_enter_run()
            if not ok:
                self.set_status(why)
                self.log(why)
                return

        prev_key = self._active_key
        if prev_key in self.screens:
            try:
                self.screens[prev_key].on_hide()
            except Exception:
                pass

        self._active_key = key
        self.screens[key].tkraise()

        try:
            self.screens[key].on_show()
        except Exception:
            pass

        self._update_nav_buttons()
        self.refresh_status()

    # -----------------------------
    # Status bar
    # -----------------------------
    def refresh_status(self) -> None:
        s = self.app_state

        arm = "Arm:ON" if s.arm_connected else "Arm:OFF"
        glove = "Glove:ON" if s.glove_connected else "Glove:OFF"
        calib = "Calib:OK" if s.calib_done else "Calib:--"
        mode = f"Mode:{s.run_mode}"
        stop = "STOP" if s.is_stopped else "RUN"

        if s.arm_connected and s.arm_port:
            arm += f"({s.arm_port})"
        if s.glove_connected and s.glove_port:
            glove += f"({s.glove_port})"

        last = (s.status_text or "").replace("\n", " ").strip()
        if len(last) > 70:
            last = last[:67] + "..."

        text = " | ".join([arm, glove, calib, mode, stop])
        if last:
            text += f" - {last}"

        self.status.set(text)

    # -----------------------------
    # Global safety stop
    # -----------------------------
    def safety_stop(self) -> None:
        """Send STOP to the arm and reset the GUI run state."""
        try:
            self.backend.send_stop_neutral()
        except Exception:
            pass

        s = self.app_state
        s.is_stopped = True
        s.run_mode = "MANUAL"
        s.start_gesture_done = False

        self.set_status("STOP sent.")
        self.log("STOP sent to the arm.")

    # -----------------------------
    # Application close
    # -----------------------------
    def on_close(self) -> None:
        """
        Close the application gracefully.

        Order:
        1. Stop active screen jobs
        2. Try PARK
        3. Send STOP
        4. Disconnect glove
        5. Disconnect arm
        6. Destroy the GUI
        """
        try:
            if self._active_key in self.screens:
                self.screens[self._active_key].on_hide()
        except Exception:
            pass

        try:
            self.backend.send_park()
            time.sleep(0.2)
        except Exception:
            pass

        try:
            self.backend.send_stop_neutral()
        except Exception:
            pass

        try:
            self.backend.disconnect_glove()
        except Exception:
            pass

        try:
            self.backend.disconnect_arm()
        except Exception:
            pass

        self.destroy()


def main() -> None:
    app = ArmGloveApp()
    app.mainloop()


if __name__ == "__main__":
    main()
