"""DKM DX3000 컨베이어 제어 (화면 없음): RS485 Modbus RTU + Pico 포토센서

Controller 스레드 하나만 시리얼 포트를 만진다. 화면은 post()로 일을 맡기고 events 큐로 결과를 받는다.
한 버스에 구동기 여러 대: 정지 명령을 가장 먼저 보내고, 상태는 한 대씩 돌아가며 읽는다.
방향은 구동기마다 정/역 중 하나로 정해 두고(Drive.reverse) 운전 중에는 바꾸지 않는다. 브레이크는 쓰지 않는다 (정지 = 자연 정지).
"""
import queue
import threading
import time
from dataclasses import dataclass

import serial

REG_SPEED = 0x0001      # W 속도 지령 rpm
REG_RPM = 0x0002        # R 현재 rpm (입력 레지스터, 이어서 상태 코드)
REG_RUN = 0x0005        # W 운전 명령
RUN_STOP = 0x0001
RUN_FORWARD = 0x0002
RUN_REVERSE = 0x0004

MIN_RPM, MAX_RPM = 100, 1700
MIN_PITCH_MS, MAX_PITCH_MS = 100, 20000
BAUDRATES = [115200, 9600, 19200, 38400, 2400]
SCAN_IDS = range(1, 11)

REPLY_TIMEOUT_S = 0.1
POLL_SLOT_S = 0.06          # 상태 읽기 1건 간격
STATUS_TIMEOUT_S = 1.5      # 도는 중에 이 시간 넘게 상태를 못 읽으면 정지
SENSOR_TIMEOUT_S = 0.5
DEFAULT_SETTLE_MS = 400     # 정지 명령 뒤 다음 이동까지 대기 (rpm 값은 평균값이라 늦게 내려와 기준으로 쓰지 않는다)
STOP_CHECK_S = 5.0          # 정지하고 이만큼 지나도 rpm이 안 줄면 경고


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return bytes([crc & 0xFF, crc >> 8])


class SerialBus:
    def __init__(self, port, baudrate):
        self.ser = serial.Serial(port, baudrate, bytesize=8, parity="N", stopbits=1, timeout=0.005)

    def close(self):
        self.ser.close()

    def set_baudrate(self, baudrate):
        self.ser.baudrate = baudrate

    def _transact(self, body, expect, timeout):
        request = body + crc16(body)
        self.ser.reset_input_buffer()
        self.ser.write(request)
        self.ser.flush()
        rx = bytearray()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and len(rx) < expect:
            rx += self.ser.read(expect - len(rx))
        time.sleep(0.002)  # 프레임 간격
        rx = bytes(rx)
        if len(rx) != expect or crc16(rx[:-2]) != rx[-2:] or rx[:2] != body[:2]:
            return None
        return rx

    def read_status(self, slave, timeout=REPLY_TIMEOUT_S):
        rx = self._transact(bytes([slave, 0x04, 0x00, REG_RPM, 0x00, 0x02]), 9, timeout)
        if rx is None:
            return None
        rpm = int.from_bytes(rx[3:5], "big", signed=True)
        return {"rpm": abs(rpm), "state": int.from_bytes(rx[5:7], "big")}

    def write(self, slave, address, value):
        body = bytes([slave, 0x06, address >> 8, address & 0xFF, value >> 8, value & 0xFF])
        rx = self._transact(body, 8, REPLY_TIMEOUT_S)
        return rx is not None and rx[:6] == body


class SimBus:
    """하드웨어 없이 화면을 확인하는 가짜 구동기 (국번 1~3)"""

    def __init__(self):
        now = time.monotonic()
        self.drives = {i: {"cmd": 0, "run": RUN_STOP, "rpm": 0.0, "t": now} for i in (1, 2, 3)}

    def close(self):
        pass

    def set_baudrate(self, baudrate):
        pass

    @staticmethod
    def _advance(drive):
        now = time.monotonic()
        step = 900.0 * (now - drive["t"])
        drive["t"] = now
        target = drive["cmd"] if drive["run"] in (RUN_FORWARD, RUN_REVERSE) else 0
        drive["rpm"] += max(-step, min(step, target - drive["rpm"]))

    def read_status(self, slave, timeout=REPLY_TIMEOUT_S):
        drive = self.drives.get(slave)
        if drive is None:
            return None
        self._advance(drive)
        return {"rpm": int(drive["rpm"]), "state": 0}

    def write(self, slave, address, value):
        drive = self.drives.get(slave)
        if drive is None:
            return False
        self._advance(drive)
        drive["cmd" if address == REG_SPEED else "run"] = value
        return True


class PicoSensor(threading.Thread):
    """포토센서 보드 (I,<fw>,<n> / E,<seq>,<ch>,<level>,<ms> / S,<seq>,<mask>,<ms>)"""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self.ser.dtr = True  # 피코는 DTR이 켜져야 보낸다
        self.levels = {}
        self.last_rx = 0.0
        self._quit = threading.Event()
        self.start()

    def run(self):
        try:
            while not self._quit.is_set():
                raw = self.ser.readline()
                if raw:
                    self._parse(raw.decode(errors="replace").strip())
        except serial.SerialException:
            pass  # last_rx가 멈추므로 위에서 끊김으로 처리한다
        finally:
            self.ser.close()

    def _parse(self, line):
        parts = line.split(",")
        try:
            if parts[0] == "E":
                self.levels[int(parts[2])] = int(parts[3])
            elif parts[0] == "S":
                mask = int(parts[2], 16)
                self.levels = {ch: (mask >> ch) & 1 for ch in range(32)}
            else:
                return
        except (IndexError, ValueError):
            return
        self.last_rx = time.monotonic()

    def level(self, channel):
        if time.monotonic() - self.last_rx > SENSOR_TIMEOUT_S:
            return None
        return self.levels.get(channel)

    def close(self):
        self._quit.set()
        self.join(timeout=1.0)


class SimSensor:
    """10초마다 1.5초 동안 '제품 있음'(level 0)"""

    def level(self, channel):
        return 0 if (time.monotonic() + channel) % 10.0 < 1.5 else 1

    def close(self):
        pass


@dataclass
class Drive:
    slave: int
    rpm_cmd: int = 1530
    run_ms: int = 6400
    channel: int = 0
    reverse: bool = False       # true면 역방향으로 운전 (모터를 반대로 단 컨베이어)
    mode: str = "idle"          # idle / manual / pitch / settling
    rpm: int = 0
    state: int = 0
    online: bool = False
    last_ok: float = 0.0
    stop_pending: bool = False
    stop_since: float = 0.0
    stop_retry_at: float = 0.0
    deadline: float = 0.0
    started: float = 0.0
    stop_rpm: int = 0           # 정지 명령을 보낼 때의 rpm
    stop_check_at: float = 0.0
    auto: bool = False
    prev_present: bool = None
    present_since: float = None
    warning: str = ""


class Controller(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.events = queue.Queue()     # 화면으로: ("log", 글) / ("scan", baud, [국번])
        self.drives = {}
        self.bus = None
        self.sensor = None
        self.invert = True
        self.hold_ms = 50
        self.settle_ms = DEFAULT_SETTLE_MS
        self._tasks = queue.Queue()
        self._stop_all = threading.Event()
        self._quit = threading.Event()
        self._poll_at = 0.0
        self._poll_index = 0

    # ---- 화면 스레드에서 부르는 것 -------------------------------------------
    def post(self, name, *args):
        self._tasks.put((name, args))

    def emergency_stop_all(self):
        self._stop_all.set()

    def shutdown(self):
        self._quit.set()
        self.join(timeout=5.0)

    # ---- 아래는 모두 Controller 스레드 ---------------------------------------
    def log(self, text):
        self.events.put(("log", f"{time.strftime('%H:%M:%S')}  {text}"))

    def run(self):
        while not self._quit.is_set():
            try:
                if self._stop_all.is_set():
                    self._handle_stop_all()
                self._send_stops()
                self._check_deadlines()
                self._run_task()
                self._check_sensor()
                self._poll()
            except (serial.SerialException, OSError) as error:
                self._lost_bus(error)
            except Exception as error:      # 스레드가 죽으면 정지도 못 보낸다
                self.log(f"!! 내부 오류: {error!r} -> 전체 정지")
                self._stop_all.set()
            time.sleep(0.002)
        try:
            self._do_disconnect()
        except (serial.SerialException, OSError) as error:
            self._lost_bus(error)
        if self.sensor:
            self.sensor.close()

    def _run_task(self):
        try:
            name, args = self._tasks.get_nowait()
        except queue.Empty:
            return
        getattr(self, "_do_" + name)(*args)

    def _lost_bus(self, error):
        running = [d.slave for d in self.drives.values() if d.mode != "idle"]
        self.log(f"!! 시리얼 오류: {error}")
        if running:
            self.log(f"!! 국번 {running} 은 마지막 명령을 계속한다. 돌고 있으면 AC 전원을 끊을 것")
        if self.bus:
            try:
                self.bus.close()
            except (serial.SerialException, OSError):
                pass
        self.bus = None
        for drive in self.drives.values():
            drive.online, drive.auto = False, False
            if drive.mode != "idle":
                drive.warning = "통신 끊김! 돌고 있으면 AC 전원 차단"
        self.events.put(("lost",))

    def _do_connect(self, bus):
        self._do_disconnect()
        self.bus = bus
        for drive in self.drives.values():      # 끊기기 전에 돌던 구동기는 다시 붙자마자 정지
            if drive.mode != "idle":
                self._request_stop(drive)
        self.log("구동기 포트 연결")

    def _do_disconnect(self):
        if not self.bus:
            return
        for drive in self.drives.values():
            stopped = any(self.bus.write(drive.slave, REG_RUN, RUN_STOP) for _ in range(3))
            if not stopped and drive.mode != "idle":
                self.log(f"!! 국번 {drive.slave}: 정지 명령이 안 들어갔다. AC 전원을 끊을 것")
            drive.mode, drive.stop_pending, drive.auto, drive.online = "idle", False, False, False
        self.bus.close()
        self.bus = None
        self.log("구동기 포트 해제 (정지 명령 보냄)")

    def _do_set_sensor(self, sensor):
        if self.sensor:
            self.sensor.close()
        self.sensor = sensor
        for drive in self.drives.values():
            drive.auto = False

    def _do_add_drive(self, drive):
        self.drives[drive.slave] = drive

    def _do_remove_drive(self, slave):
        drive = self.drives.get(slave)
        if drive and drive.mode == "idle" and not drive.stop_pending:
            del self.drives[slave]

    def _do_scan(self, bauds):
        if not self.bus:
            return
        if any(d.mode != "idle" for d in self.drives.values()):
            self.log("구동기가 도는 중에는 찾기를 할 수 없다")
            return
        for baud in bauds:
            self.log(f"찾는 중: {baud}bps")
            self.bus.set_baudrate(baud)
            found = [i for i in SCAN_IDS if self.bus.read_status(i, 0.15) is not None]
            if found:
                self.log(f"찾음: {baud}bps 국번 {found}")
                self.events.put(("scan", baud, found))
                return
        self.bus.set_baudrate(bauds[0])
        self.log("응답하는 구동기가 없다")

    def _check_range(self, rpm, run_ms=None):
        if not MIN_RPM <= rpm <= MAX_RPM:
            self.log(f"rpm은 {MIN_RPM}~{MAX_RPM} (입력 {rpm})")
            return False
        if run_ms is not None and not MIN_PITCH_MS <= run_ms <= MAX_PITCH_MS:
            self.log(f"피치 시간은 {MIN_PITCH_MS}~{MAX_PITCH_MS}ms (입력 {run_ms})")
            return False
        return True

    def _start(self, drive, rpm):
        """속도를 쓰고 운전. 실패하면 정지를 걸어 둔다 (응답만 빠졌을 수 있다)."""
        if not self.bus.write(drive.slave, REG_SPEED, rpm):
            self.log(f"국번 {drive.slave}: 속도 명령 실패")
            return False
        if not self.bus.write(drive.slave, REG_RUN, RUN_REVERSE if drive.reverse else RUN_FORWARD):
            self.log(f"국번 {drive.slave}: 운전 명령 실패 -> 정지 보냄")
            drive.mode = "manual"           # 돌고 있을 수 있으므로 정지가 확인될 때까지 도는 것으로 본다
            self._request_stop(drive)
            return False
        drive.started = drive.last_ok = time.monotonic()
        drive.warning, drive.stop_check_at = "", 0.0
        return True

    def _do_run(self, slave, rpm):
        drive = self.drives.get(slave)
        if not self.bus or not drive or not self._check_range(rpm):
            return
        if drive.mode in ("pitch", "settling") or drive.stop_pending:
            self.log(f"국번 {slave}: 이동/정지 중이라 무시")
            return
        if self._start(drive, rpm):
            drive.mode, drive.auto = "manual", False
            self.log(f"국번 {slave}: 연속 운전 {rpm}rpm{' 역방향' if drive.reverse else ''}")

    def _do_pitch(self, slave, rpm, run_ms):
        drive = self.drives.get(slave)
        if not self.bus or not drive or not self._check_range(rpm, run_ms):
            return
        status = self.bus.read_status(slave)
        if status is None:
            self.log(f"국번 {slave}: 응답이 없어 피치 이동 안 함")
            return
        if drive.mode != "idle" or drive.stop_pending:
            self.log(f"국번 {slave}: 이동/정지 중이라 피치 이동 안 함")
            return
        if status["state"] != 0:
            self.log(f"국번 {slave}: 구동기 알람 {status['state']}")
            return
        if self._start(drive, rpm):
            drive.mode = "pitch"
            drive.deadline = drive.started + run_ms / 1000.0
            self.log(f"국번 {slave}: 피치 이동 {rpm}rpm {run_ms}ms{' 역방향' if drive.reverse else ''}")

    def _do_stop(self, slave):
        drive = self.drives.get(slave)
        if drive:
            drive.auto = False
            self._request_stop(drive)

    def _do_auto(self, slave, enabled):
        drive = self.drives.get(slave)
        if not drive:
            return
        if enabled and (not self.bus or not self.sensor or self.sensor.level(drive.channel) is None):
            self.log(f"국번 {slave}: 구동기와 센서 신호가 모두 있어야 센서 자동을 켤 수 있다")
            return
        drive.auto, drive.prev_present, drive.present_since = enabled, None, None
        self.log(f"국번 {slave}: 센서 자동 {'켜짐' if enabled else '꺼짐'} (채널 {drive.channel})")

    def _request_stop(self, drive):
        if not drive.stop_pending:
            drive.stop_pending, drive.stop_since, drive.stop_retry_at = True, time.monotonic(), 0.0

    def _handle_stop_all(self):
        self._stop_all.clear()
        kept = []
        while True:                         # 밀려 있던 운전 명령만 버린다
            try:
                task = self._tasks.get_nowait()
            except queue.Empty:
                break
            if task[0] not in ("run", "pitch", "auto", "scan"):
                kept.append(task)
        for task in kept:
            self._tasks.put(task)
        for drive in self.drives.values():
            drive.auto = False
            self._request_stop(drive)
        self.log("전체 정지")

    def _send_stops(self):
        if not self.bus:
            return
        for drive in list(self.drives.values()):
            if not drive.stop_pending or time.monotonic() < drive.stop_retry_at:
                continue
            if self.bus.write(drive.slave, REG_RUN, RUN_STOP):
                drive.stop_pending, drive.warning = False, ""
                if drive.mode == "pitch":
                    self.log(f"국번 {drive.slave}: 정지 (운전 {(time.monotonic() - drive.started) * 1000:.0f}ms)")
                if drive.mode != "idle":
                    drive.mode, drive.deadline = "settling", time.monotonic() + self.settle_ms / 1000.0
                    drive.stop_rpm, drive.stop_check_at = drive.rpm, time.monotonic() + STOP_CHECK_S
                continue
            drive.stop_retry_at = time.monotonic() + 0.1    # 응답 없는 구동기가 버스를 독차지하지 않게
            if time.monotonic() - drive.stop_since <= 1.0:
                continue
            if drive.mode == "idle":        # 원래 서 있던 구동기는 1초만 시도
                drive.stop_pending = False
                self.log(f"국번 {drive.slave}: 정지 명령에 응답 없음")
            elif not drive.warning.startswith("정지 실패"):
                self.log(f"!! 국번 {drive.slave}: 정지 명령이 안 들어간다. AC 전원을 끊을 것")
                drive.warning = "정지 실패! AC 전원 차단"

    def _check_deadlines(self):
        now = time.monotonic()
        due = [d for d in self.drives.values() if d.mode == "pitch" and not d.stop_pending and now >= d.deadline]
        for drive in due:
            self._request_stop(drive)
        if due:
            self._send_stops()
        for drive in self.drives.values():
            if drive.mode == "settling" and not drive.stop_pending and now >= drive.deadline:
                drive.mode = "idle"

    def _check_sensor(self):
        now = time.monotonic()
        for drive in list(self.drives.values()):
            if not drive.auto:
                continue
            level = self.sensor.level(drive.channel) if self.sensor else None
            if level is None:
                drive.auto = False
                if drive.mode != "idle":
                    self._request_stop(drive)
                self.log(f"!! 센서 신호 끊김: 국번 {drive.slave} 센서 자동 끔")
                continue
            present = (level == 0) if self.invert else (level == 1)
            if drive.mode != "idle" or drive.prev_present is None:
                drive.prev_present, drive.present_since = present, None  # 이동 중 감지는 버린다
                continue
            if present and not drive.prev_present:
                drive.present_since = now
            if not present:
                drive.present_since = None
            drive.prev_present = present
            if drive.present_since is not None and (now - drive.present_since) * 1000 >= self.hold_ms:
                drive.present_since = None
                self._do_pitch(drive.slave, drive.rpm_cmd, drive.run_ms)

    def _poll(self):
        now = time.monotonic()
        if not self.bus or not self.drives or now < self._poll_at:
            return
        # 곧 정지해야 하는 이동이 있으면 읽지 않는다 (읽기가 늦어져 정지가 밀리지 않게)
        if any(d.mode == "pitch" and d.deadline - now < REPLY_TIMEOUT_S + 0.02 for d in self.drives.values()):
            return
        drives = list(self.drives.values())
        self._poll_index = (self._poll_index + 1) % len(drives)
        drive = drives[self._poll_index]
        status = self.bus.read_status(drive.slave)
        now = time.monotonic()
        self._poll_at = now + POLL_SLOT_S
        if status is not None:
            drive.online, drive.last_ok = True, now
            drive.rpm, drive.state = status["rpm"], status["state"]
            if drive.state != 0 and drive.mode in ("manual", "pitch") and not drive.stop_pending:
                self.log(f"!! 국번 {drive.slave}: 구동기 알람 {drive.state} -> 정지")
                drive.auto = False
                self._request_stop(drive)
            if drive.mode == "idle" and drive.stop_check_at and now >= drive.stop_check_at:
                drive.stop_check_at = 0.0
                if drive.rpm > 300 and drive.rpm >= drive.stop_rpm * 0.9:
                    drive.auto = False
                    drive.warning = "정지 후에도 rpm이 안 줄어듦! 확인"
                    self.log(f"!! 국번 {drive.slave}: 정지 후 {STOP_CHECK_S:.0f}초에도 {drive.rpm}rpm")
        elif now - drive.last_ok > STATUS_TIMEOUT_S:
            drive.online = False
            if drive.mode in ("manual", "pitch") and not drive.stop_pending:
                self.log(f"!! 국번 {drive.slave}: 상태를 못 읽는다 -> 정지")
                drive.auto = False
                self._request_stop(drive)
