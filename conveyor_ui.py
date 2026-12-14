"""컨베이어 제어 화면 (DKM DX3000, RS485)

  python conveyor_ui.py          실제 장비
  python conveyor_ui.py --demo   장비 없이 화면 확인 (가짜 구동기 3대 + 가짜 센서)
"""
import json
import os
import queue
import sys
import tkinter as tk
from tkinter import ttk

import serial
from serial.tools import list_ports

import conveyor_core as core

APP_DIR = os.path.dirname(os.path.abspath(sys.executable if getattr(sys, "frozen", False) else __file__))
CONFIG_PATH = os.path.join(APP_DIR, "config.json")
CONVERTER_VID, PICO_VID = 0x1A86, 0x2E8A
MODE_NAMES = {"idle": "정지", "manual": "연속 운전", "pitch": "피치 이동", "settling": "정지 중"}


def port_names(vid=None):
    return [p.device for p in list_ports.comports() if vid is None or p.vid == vid]


def load_config():
    try:
        with open(CONFIG_PATH, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


class DriveRow:
    def __init__(self, app, parent, row, setting):
        self.app = app
        self.slave = int(setting["slave"])
        self.rpm = tk.StringVar(value=str(setting.get("rpm", 1530)))
        self.run_ms = tk.StringVar(value=str(setting.get("run_ms", 6400)))
        self.channel = tk.StringVar(value=str(setting.get("channel", row - 1)))
        self.reverse = tk.BooleanVar(value=bool(setting.get("reverse", False)))
        self.auto = tk.BooleanVar(value=False)
        self.status = ttk.Label(parent, text="-", width=34)
        self.widgets = [
            ttk.Label(parent, text=f"국번 {self.slave}", width=8),
            ttk.Entry(parent, textvariable=self.rpm, width=7),
            ttk.Entry(parent, textvariable=self.run_ms, width=8),
            ttk.Entry(parent, textvariable=self.channel, width=4),
            ttk.Checkbutton(parent, text="역방향", variable=self.reverse, command=self.values),
            ttk.Button(parent, text="연속 운전", command=self.on_run),
            ttk.Button(parent, text="피치 1회", command=self.on_pitch),
            ttk.Button(parent, text="정지", command=self.on_stop),
            ttk.Checkbutton(parent, text="센서 자동", variable=self.auto, command=self.on_auto),
            self.status,
        ]
        for column, widget in enumerate(self.widgets):
            widget.grid(row=row, column=column, padx=3, pady=3, sticky="w")

    def values(self):
        """입력값을 구동기에 반영. 숫자가 아니면 None"""
        try:
            rpm, run_ms, channel = int(self.rpm.get()), int(self.run_ms.get()), int(self.channel.get())
        except ValueError:
            self.app.write_log(f"국번 {self.slave}: rpm / 시간 / 채널은 숫자로 입력")
            return None
        drive = self.app.controller.drives.get(self.slave)
        if drive:
            drive.rpm_cmd, drive.run_ms, drive.channel = rpm, run_ms, channel
            drive.reverse = self.reverse.get()  # 다음 운전부터 적용. 돌고 있는 방향은 바뀌지 않는다
        return rpm, run_ms

    def on_run(self):
        v = self.values()
        if v:
            self.app.controller.post("run", self.slave, v[0])

    def on_pitch(self):
        v = self.values()
        if v:
            self.app.controller.post("pitch", self.slave, v[0], v[1])

    def on_stop(self):
        self.app.controller.post("stop", self.slave)

    def on_auto(self):
        if self.values():
            self.app.controller.post("auto", self.slave, self.auto.get())

    def setting(self):
        return {"slave": self.slave, "rpm": self.rpm.get(), "run_ms": self.run_ms.get(),
                "channel": self.channel.get(), "reverse": self.reverse.get()}

    def destroy(self):
        for widget in self.widgets:
            widget.destroy()


class App:
    def __init__(self, root, demo):
        self.root, self.demo = root, demo
        self.cfg = load_config()
        self.controller = core.Controller()
        self.controller.start()
        self.rows = []
        self.connected = False
        root.title("컨베이어 제어" + ("  [DEMO]" if demo else ""))
        self.build()
        for setting in self.cfg.get("drives", [{"slave": 1}]):
            self.add_row(setting)
        if demo:
            self.controller.post("connect", core.SimBus())
            self.controller.post("set_sensor", core.SimSensor())
            self.connected = True
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.bind("<Escape>", lambda _e: self.controller.emergency_stop_all())
        self.refresh()

    def build(self):
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill="x")
        ttk.Label(top, text="구동기 포트").grid(row=0, column=0, sticky="w")
        self.port = tk.StringVar(value=self.cfg.get("port") or next(iter(port_names(CONVERTER_VID)), ""))
        self.port_box = ttk.Combobox(top, textvariable=self.port, width=10, postcommand=self.fill_ports)
        self.port_box.grid(row=0, column=1, padx=3)
        self.baud = tk.StringVar(value=str(self.cfg.get("baud", 115200)))
        ttk.Combobox(top, textvariable=self.baud, width=8, values=core.BAUDRATES).grid(row=0, column=2, padx=3)
        self.connect_button = ttk.Button(top, text="연결", command=self.on_connect)
        self.connect_button.grid(row=0, column=3, padx=3)
        ttk.Button(top, text="구동기 찾기", command=self.on_scan).grid(row=0, column=4, padx=3)

        ttk.Label(top, text="센서 포트").grid(row=1, column=0, sticky="w", pady=(6, 0))
        self.sensor_port = tk.StringVar(value=self.cfg.get("sensor_port") or next(iter(port_names(PICO_VID)), ""))
        self.sensor_box = ttk.Combobox(top, textvariable=self.sensor_port, width=10, postcommand=self.fill_ports)
        self.sensor_box.grid(row=1, column=1, padx=3, pady=(6, 0))
        ttk.Button(top, text="센서 연결", command=self.on_sensor).grid(row=1, column=2, padx=3, pady=(6, 0))
        self.invert = tk.BooleanVar(value=self.cfg.get("invert", True))
        ttk.Checkbutton(top, text="가려지면 level 0 (BW20)", variable=self.invert,
                        command=self.apply_sensor_option).grid(row=1, column=3, columnspan=2, pady=(6, 0))
        self.sensor_state = ttk.Label(top, text="센서: 연결 안 됨", width=34)
        self.sensor_state.grid(row=1, column=5, padx=8, pady=(6, 0), sticky="w")
        self.apply_sensor_option()

        tk.Button(self.root, text="전체 정지  (Esc)", command=self.controller.emergency_stop_all,
                  bg="#c62828", fg="white", activebackground="#8e0000", activeforeground="white",
                  font=("Malgun Gothic", 16, "bold"), height=1).pack(fill="x", padx=8, pady=4)

        self.table = ttk.Frame(self.root, padding=(8, 4))
        self.table.pack(fill="x")
        for column, title in enumerate(["구동기", "rpm", "피치 ms", "센서CH", "방향"]):
            ttk.Label(self.table, text=title).grid(row=0, column=column, padx=3, sticky="w")
        ttk.Label(self.table, text="상태").grid(row=0, column=9, padx=3, sticky="w")

        edit = ttk.Frame(self.root, padding=(8, 0))
        edit.pack(fill="x")
        ttk.Button(edit, text="+ 구동기 추가", command=self.on_add).pack(side="left")
        ttk.Button(edit, text="- 마지막 삭제", command=self.on_remove).pack(side="left", padx=6)
        ttk.Label(edit, text="정지 후 대기 ms").pack(side="left", padx=(12, 3))
        self.settle = tk.StringVar(value=str(self.cfg.get("settle_ms", core.DEFAULT_SETTLE_MS)))
        self.settle.trace_add("write", lambda *_: self.apply_settle())
        ttk.Entry(edit, textvariable=self.settle, width=6).pack(side="left")
        self.apply_settle()
        ttk.Label(edit, foreground="#b71c1c",
                  text="화면의 정지는 비상정지가 아닙니다. 안 멈추면 AC 전원을 끊으세요.").pack(side="right")

        self.log_box = tk.Text(self.root, height=10, state="disabled", font=("Malgun Gothic", 9))
        self.log_box.pack(fill="both", expand=True, padx=8, pady=8)

    def fill_ports(self):
        self.port_box["values"] = port_names()
        self.sensor_box["values"] = port_names()

    def write_log(self, text):
        self.log_box["state"] = "normal"
        self.log_box.insert("end", text + "\n")
        if int(self.log_box.index("end-1c").split(".")[0]) > 500:
            self.log_box.delete("1.0", "100.0")
        self.log_box.see("end")
        self.log_box["state"] = "disabled"

    def add_row(self, setting):
        row = DriveRow(self, self.table, len(self.rows) + 1, setting)
        self.rows.append(row)
        drive = core.Drive(slave=row.slave)
        try:
            drive.rpm_cmd = int(row.rpm.get())
            drive.run_ms = int(row.run_ms.get())
            drive.channel = int(row.channel.get())
        except ValueError:
            pass
        drive.reverse = row.reverse.get()
        self.controller.post("add_drive", drive)

    def remove_row(self):
        row = self.rows[-1]
        drive = self.controller.drives.get(row.slave)
        if drive and (drive.mode != "idle" or drive.stop_pending):
            self.write_log("도는 구동기는 삭제할 수 없다")
            return False
        self.rows.pop()
        row.destroy()
        self.controller.post("remove_drive", row.slave)
        return True

    def on_add(self):
        used = {r.slave for r in self.rows}
        free = next((i for i in range(1, 248) if i not in used), None)
        if free:
            self.add_row({"slave": free})

    def on_remove(self):
        if self.rows:
            self.remove_row()

    def on_connect(self):
        if self.demo:
            return
        if self.connected:
            self.controller.post("disconnect")
            self.connected = False
        else:
            try:
                bus = core.SerialBus(self.port.get(), int(self.baud.get()))
            except (serial.SerialException, ValueError) as error:
                self.write_log(f"연결 실패: {error}")
                return
            self.controller.post("connect", bus)
            self.connected = True
        self.connect_button["text"] = "해제" if self.connected else "연결"

    def on_scan(self):
        if not self.connected:
            self.write_log("먼저 연결")
            return
        first = int(self.baud.get())
        self.controller.post("scan", [first] + [b for b in core.BAUDRATES if b != first])

    def on_sensor(self):
        if self.demo:
            return
        try:
            sensor = core.PicoSensor(self.sensor_port.get())
        except serial.SerialException as error:
            self.write_log(f"센서 연결 실패: {error}")
            return
        self.controller.post("set_sensor", sensor)
        self.write_log(f"센서 포트 연결: {self.sensor_port.get()}")

    def apply_sensor_option(self):
        self.controller.invert = self.invert.get()
        self.controller.hold_ms = int(self.cfg.get("hold_ms", 50))

    def apply_settle(self):
        text = self.settle.get()
        if text.isdigit() and int(text) <= 10000:
            self.controller.settle_ms = int(text)

    def apply_scan(self, baud, found):
        self.baud.set(str(baud))
        keep = {r.slave: r.setting() for r in self.rows}
        while self.rows:
            if not self.remove_row():
                return
        for slave in found:
            self.add_row(keep.get(slave, {"slave": slave, "channel": found.index(slave)}))

    def refresh(self):
        while True:
            try:
                event = self.controller.events.get_nowait()
            except queue.Empty:
                break
            if event[0] == "log":
                self.write_log(event[1])
            elif event[0] == "scan":
                self.apply_scan(event[1], event[2])
            elif event[0] == "lost":
                self.connected = False
                self.connect_button["text"] = "연결"

        for row in self.rows:
            drive = self.controller.drives.get(row.slave)
            if not drive:
                continue
            row.auto.set(drive.auto)
            if drive.warning:
                row.status.config(text=drive.warning, foreground="#c62828")
            elif not drive.online:
                row.status.config(text="응답 없음", foreground="#757575")
            else:
                alarm = f"  알람 {drive.state}" if drive.state else ""
                running = drive.mode != "idle"
                row.status.config(text=f"{MODE_NAMES[drive.mode]}{'(역)' if drive.reverse else ''}  {drive.rpm} rpm{alarm}",
                                  foreground="#c62828" if alarm else ("#1565c0" if running else "#222222"))

        sensor = self.controller.sensor
        if sensor:
            parts = []
            for row in self.rows:
                drive = self.controller.drives.get(row.slave)
                if drive:
                    level = sensor.level(drive.channel)
                    present = None if level is None else ((level == 0) == self.controller.invert)
                    parts.append(f"CH{drive.channel}:" + ("-" if present is None else ("●" if present else "○")))
            self.sensor_state["text"] = "센서(●=있음)  " + "  ".join(parts)
        self.root.after(100, self.refresh)

    def save_config(self):
        if self.demo:
            return
        data = {"port": self.port.get(), "baud": self.baud.get(), "sensor_port": self.sensor_port.get(),
                "invert": self.invert.get(), "hold_ms": self.controller.hold_ms,
                "settle_ms": self.controller.settle_ms,
                "drives": [r.setting() for r in self.rows]}
        try:
            with open(CONFIG_PATH, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
        except OSError as error:
            print("설정 저장 실패:", error)

    def on_close(self):
        self.save_config()
        self.controller.shutdown()   # 정지 명령을 보내고 끝낸다
        self.root.destroy()


def main():
    root = tk.Tk()
    App(root, "--demo" in sys.argv)
    root.mainloop()


if __name__ == "__main__":
    main()
