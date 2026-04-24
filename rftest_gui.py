#!/usr/bin/env python3
import os
import re
import shlex
import shutil
import subprocess
import sys
from datetime import datetime

from PyQt5.QtCore import QProcess, Qt, QTimer
from PyQt5.QtWidgets import (
    QApplication,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

MAPPING_SESSION = "mapping"
RF_SESSION = "rf_test"
ROS_SOURCE = (
    "export ROS_LOCALHOST_ONLY=1 && "
    "source /opt/ros/humble/setup.bash && "
    "source /home/wego/wego_ws/install/setup.bash"
)
RVIZ_CONFIG = "/home/wego/mapping.rviz"
RF_RVIZ_CONFIG = "/home/wego/wego-rf/config/survey.rviz"
RSSI_REPLAY_SCRIPT = "/home/wego/rssi_replay.py"
MAPPING_CMDS = [
    "ros2 launch slamware_ros_sdk slamware_ros_sdk_server_and_view.xml",
    "ros2 launch wego teleop_launch.py",
    "ros2 launch wego slam_launch.py",
    f"rviz2 -d {RVIZ_CONFIG}",
]
RF_CMDS = [
    "ros2 launch slamware_ros_sdk slamware_ros_sdk_server_and_view.xml",
    "ros2 launch wego teleop_launch.py",
    f"ros2 launch wego nav2_bringup_launch.py "
    f"navigation_rviz_config_file:={RF_RVIZ_CONFIG}",
]
DEFAULT_MAP_DIR = "/home/wego/wego_ws/src/wego_2d_nav/maps"
INSTALL_MAP_DIR = "/home/wego/wego_ws/install/wego_2d_nav/share/wego_2d_nav/maps"
LORA_UI_SCRIPT = "/home/wego/wego-rf/src/lora_survey/robot_ui.py"
BLE_UI_SCRIPT = "/home/wego/wego-rf/src/ble_survey/ble_survey.py"


def session_running(name: str) -> bool:
    r = subprocess.run(
        ["tmux", "has-session", "-t", name],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    return r.returncode == 0


class MappingGui(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("Mapping & RF Test Control")
        self.resize(620, 520)

        self.save_proc: QProcess | None = None
        self.lora_proc: subprocess.Popen | None = None
        self.ble_proc: subprocess.Popen | None = None

        root = QWidget()
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)

        self.status_label = QLabel("Status: idle")
        self.status_label.setStyleSheet("font-size: 13px; padding: 6px;")
        layout.addWidget(self.status_label)

        mapping_header = QLabel("— Mapping —")
        mapping_header.setStyleSheet("font-weight: bold; padding-top: 6px;")
        layout.addWidget(mapping_header)

        map_row = QHBoxLayout()
        self.start_btn = QPushButton("▶  매핑 시작")
        self.stop_btn = QPushButton("■  매핑 종료")
        self.start_btn.setMinimumHeight(44)
        self.stop_btn.setMinimumHeight(44)
        map_row.addWidget(self.start_btn)
        map_row.addWidget(self.stop_btn)
        layout.addLayout(map_row)

        self.save_btn = QPushButton("💾  지도 저장...")
        self.save_btn.setMinimumHeight(44)
        layout.addWidget(self.save_btn)

        rf_header = QLabel("— RF Test (Navigation) —")
        rf_header.setStyleSheet("font-weight: bold; padding-top: 12px;")
        layout.addWidget(rf_header)

        rf_row = QHBoxLayout()
        self.rf_start_btn = QPushButton("▶  RF 테스트 시작")
        self.rf_stop_btn = QPushButton("■  RF 테스트 종료")
        self.rf_start_btn.setMinimumHeight(44)
        self.rf_stop_btn.setMinimumHeight(44)
        rf_row.addWidget(self.rf_start_btn)
        rf_row.addWidget(self.rf_stop_btn)
        layout.addLayout(rf_row)

        lora_row = QHBoxLayout()
        self.lora_start_btn = QPushButton("▶  LoRa 서베이 시작")
        self.lora_stop_btn = QPushButton("■  LoRa 서베이 종료")
        self.lora_start_btn.setMinimumHeight(44)
        self.lora_stop_btn.setMinimumHeight(44)
        lora_row.addWidget(self.lora_start_btn)
        lora_row.addWidget(self.lora_stop_btn)
        layout.addLayout(lora_row)

        ble_row = QHBoxLayout()
        self.ble_start_btn = QPushButton("▶  BLE 서베이 시작")
        self.ble_stop_btn = QPushButton("■  BLE 서베이 종료")
        self.ble_start_btn.setMinimumHeight(44)
        self.ble_stop_btn.setMinimumHeight(44)
        ble_row.addWidget(self.ble_start_btn)
        ble_row.addWidget(self.ble_stop_btn)
        layout.addLayout(ble_row)

        self.change_map_btn = QPushButton("🗺  지도 변경하기...")
        self.change_map_btn.setMinimumHeight(44)
        layout.addWidget(self.change_map_btn)

        self.rssi_replay_btn = QPushButton("📊  RSSI 로그 재생...")
        self.rssi_replay_btn.setMinimumHeight(44)
        layout.addWidget(self.rssi_replay_btn)

        layout.addWidget(QLabel("Log:"))
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setStyleSheet("font-family: monospace; font-size: 11px;")
        layout.addWidget(self.log_view, stretch=1)

        self.start_btn.clicked.connect(
            lambda: self._start_session(MAPPING_SESSION, MAPPING_CMDS, "매핑")
        )
        self.stop_btn.clicked.connect(
            lambda: self._stop_session(MAPPING_SESSION, "매핑")
        )
        self.save_btn.clicked.connect(self.on_save)
        self.rf_start_btn.clicked.connect(
            lambda: self._start_session(RF_SESSION, RF_CMDS, "RF 테스트")
        )
        self.rf_stop_btn.clicked.connect(
            lambda: self._stop_session(RF_SESSION, "RF 테스트")
        )
        self.lora_start_btn.clicked.connect(self.on_lora_start)
        self.lora_stop_btn.clicked.connect(self.on_lora_stop)
        self.ble_start_btn.clicked.connect(self.on_ble_start)
        self.ble_stop_btn.clicked.connect(self.on_ble_stop)
        self.change_map_btn.clicked.connect(self.on_change_map)
        self.rssi_replay_btn.clicked.connect(self.on_rssi_replay)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_status)
        self.timer.start(1000)
        self.update_status()

    def log(self, msg: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        self.log_view.append(f"[{ts}] {msg}")

    def update_status(self) -> None:
        mapping_on = session_running(MAPPING_SESSION)
        rf_on = session_running(RF_SESSION)
        # Reap finished GUI procs
        if self.lora_proc and self.lora_proc.poll() is not None:
            self.lora_proc = None
        if self.ble_proc and self.ble_proc.poll() is not None:
            self.ble_proc = None
        lora_on = self.lora_proc is not None
        ble_on = self.ble_proc is not None
        self.status_label.setText(
            f"Mapping: {'running' if mapping_on else 'idle'}    "
            f"RF Test: {'running' if rf_on else 'idle'}    "
            f"LoRa: {'on' if lora_on else 'off'}    "
            f"BLE: {'on' if ble_on else 'off'}"
        )
        self.stop_btn.setEnabled(mapping_on)
        self.rf_stop_btn.setEnabled(rf_on)
        self.lora_start_btn.setEnabled(not lora_on)
        self.lora_stop_btn.setEnabled(lora_on)
        self.ble_start_btn.setEnabled(not ble_on)
        self.ble_stop_btn.setEnabled(ble_on)

    def _launch_gui(self, script: str, label: str) -> subprocess.Popen | None:
        if not os.path.exists(script):
            self.log(f"{label} script not found: {script}")
            return None
        cmd = f"{ROS_SOURCE} && cd {shlex.quote(os.path.dirname(script))} && python3 {shlex.quote(script)}"
        try:
            proc = subprocess.Popen(["bash", "-lc", cmd])
            self.log(f"Started {label} (pid {proc.pid}).")
            return proc
        except Exception as exc:
            self.log(f"Failed to start {label}: {exc}")
            return None

    def _stop_gui(self, proc: subprocess.Popen | None, label: str) -> None:
        if proc is None or proc.poll() is not None:
            self.log(f"{label} not running.")
            return
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
        self.log(f"Stopped {label}.")

    def on_lora_start(self) -> None:
        if self.lora_proc and self.lora_proc.poll() is None:
            self.log("LoRa survey already running.")
            return
        self.lora_proc = self._launch_gui(LORA_UI_SCRIPT, "LoRa 서베이")
        self.update_status()

    def on_lora_stop(self) -> None:
        self._stop_gui(self.lora_proc, "LoRa 서베이")
        self.lora_proc = None
        self.update_status()

    def on_ble_start(self) -> None:
        if self.ble_proc and self.ble_proc.poll() is None:
            self.log("BLE survey already running.")
            return
        self.ble_proc = self._launch_gui(BLE_UI_SCRIPT, "BLE 서베이")
        self.update_status()

    def on_ble_stop(self) -> None:
        self._stop_gui(self.ble_proc, "BLE 서베이")
        self.ble_proc = None
        self.update_status()

    def _start_session(self, name: str, cmds: list, label: str) -> None:
        if session_running(name):
            self.log(f"Existing '{name}' session found — killing first.")
            subprocess.run(["tmux", "kill-session", "-t", name], check=False)

        try:
            subprocess.run(["tmux", "new-session", "-d", "-s", name], check=True)
            for _ in range(len(cmds) - 1):
                subprocess.run(
                    ["tmux", "split-window", "-t", f"{name}:0"], check=True
                )
                subprocess.run(
                    ["tmux", "select-layout", "-t", f"{name}:0", "tiled"],
                    check=True,
                )
            for i, cmd in enumerate(cmds):
                full = f"{ROS_SOURCE} && {cmd}"
                subprocess.run(
                    ["tmux", "send-keys", "-t", f"{name}:0.{i}", full, "C-m"],
                    check=True,
                )
        except subprocess.CalledProcessError as e:
            self.log(f"tmux setup failed for '{name}': {e}")
            return

        try:
            subprocess.Popen(
                ["gnome-terminal", "--", "tmux", "attach", "-t", name]
            )
        except FileNotFoundError:
            self.log("gnome-terminal not found — session is running but no window opened.")
            self.log(f"Attach manually: tmux attach -t {name}")
            return

        self.log(f"Started {label} (tmux '{name}', {len(cmds)} launches).")
        self.update_status()

    def _stop_session(self, name: str, label: str) -> None:
        if not session_running(name):
            self.log(f"No active {label} session.")
            return
        subprocess.run(["tmux", "kill-session", "-t", name], check=False)
        self.log(f"Killed {label} (tmux '{name}').")
        self.update_status()

    def on_save(self) -> None:
        if self.save_proc is not None and self.save_proc.state() != QProcess.NotRunning:
            self.log("A save is already in progress.")
            return

        os.makedirs(DEFAULT_MAP_DIR, exist_ok=True)
        default_name = f"map_{datetime.now():%Y%m%d_%H%M%S}"
        default_path = os.path.join(DEFAULT_MAP_DIR, default_name)

        path, _ = QFileDialog.getSaveFileName(
            self,
            "Save map as...",
            default_path,
            "Map files (*.yaml *.pgm);;All files (*)",
        )
        if not path:
            return

        base = re.sub(r"\.(yaml|pgm)$", "", path)
        cmd = (
            f"{ROS_SOURCE} && "
            f"ros2 run nav2_map_server map_saver_cli "
            f"-f {shlex.quote(base)} "
            f"--ros-args -p save_map_timeout:=10000.0"
        )
        self.log(f"Saving map to: {base}.pgm / {base}.yaml")

        proc = QProcess(self)
        proc.setProcessChannelMode(QProcess.MergedChannels)
        proc.readyReadStandardOutput.connect(
            lambda: self._drain_proc_output(proc)
        )
        proc.finished.connect(lambda code, _status: self._on_save_finished(base, code))
        proc.setProgram("bash")
        proc.setArguments(["-lc", cmd])
        self.save_proc = proc
        proc.start()

    def on_rssi_replay(self) -> None:
        csv_path, _ = QFileDialog.getOpenFileName(
            self,
            "Choose RSSI survey CSV",
            "/home/wego",
            "CSV files (*.csv);;All files (*)",
        )
        if not csv_path:
            return

        cmd = (
            f"{ROS_SOURCE} && "
            f"python3 {shlex.quote(RSSI_REPLAY_SCRIPT)} {shlex.quote(csv_path)}; "
            f"echo; echo '[replay ended — press Enter to close]'; read"
        )
        try:
            subprocess.Popen(["gnome-terminal", "--", "bash", "-lc", cmd])
        except FileNotFoundError:
            self.log("gnome-terminal not found — running in background.")
            subprocess.Popen(["bash", "-lc", cmd])
        self.log(f"Replaying RSSI markers from: {os.path.basename(csv_path)}")

    def _drain_proc_output(self, proc: QProcess) -> None:
        data = bytes(proc.readAllStandardOutput()).decode(errors="replace").rstrip()
        if data:
            for line in data.splitlines():
                self.log(f"  {line}")

    def _write_active_map(self, src_yaml: str, src_pgm: str, target_dir: str) -> None:
        dst_yaml = os.path.join(target_dir, "map.yaml")
        dst_pgm = os.path.join(target_dir, "map.pgm")
        with open(src_yaml, "r") as f:
            content = f.read()
        content = re.sub(
            r"^(image:\s*).*$", r"\1map.pgm", content, count=1, flags=re.MULTILINE
        )
        with open(dst_yaml, "w") as f:
            f.write(content)
        shutil.copyfile(src_pgm, dst_pgm)

    def on_change_map(self) -> None:
        src_yaml, _ = QFileDialog.getOpenFileName(
            self,
            "Choose map yaml to use as active map.yaml",
            DEFAULT_MAP_DIR,
            "Map yaml (*.yaml);;All files (*)",
        )
        if not src_yaml:
            return

        src_pgm = re.sub(r"\.yaml$", ".pgm", src_yaml)
        if not os.path.exists(src_pgm):
            self.log(f"Matching .pgm not found: {src_pgm}")
            return

        src_map_yaml = os.path.join(DEFAULT_MAP_DIR, "map.yaml")
        if os.path.abspath(src_yaml) == os.path.abspath(src_map_yaml):
            self.log("Selected map is already src/.../map.yaml — mirroring to install only.")

        try:
            self._write_active_map(src_yaml, src_pgm, DEFAULT_MAP_DIR)
            if os.path.isdir(INSTALL_MAP_DIR):
                self._write_active_map(src_yaml, src_pgm, INSTALL_MAP_DIR)
                mirrored = True
            else:
                mirrored = False
        except OSError as e:
            self.log(f"Failed to change map: {e}")
            return

        self.log(
            f"Active map changed → {os.path.basename(src_yaml)} "
            f"copied to map.yaml / map.pgm"
        )
        if mirrored:
            self.log("Mirrored to install/ (nav2 reads from here).")
        else:
            self.log(f"Install dir not found: {INSTALL_MAP_DIR} — only src/ updated.")
        if session_running(RF_SESSION):
            self.log("RF Test is running — restart it for the new map to take effect.")

    def _on_save_finished(self, base: str, code: int) -> None:
        if code == 0 and os.path.exists(f"{base}.yaml") and os.path.exists(f"{base}.pgm"):
            self.log(f"Map saved successfully (exit={code}).")
        else:
            self.log(
                f"map_saver exited with code {code}. "
                f"Check that slam_toolbox is publishing /map."
            )
        self.save_proc = None


def main() -> int:
    app = QApplication(sys.argv)
    win = MappingGui()
    win.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
