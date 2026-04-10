import asyncio
import threading
import queue
import time
import sys
import pygame
from bleak import BleakClient, BleakScanner

TARGET_BLE_ADDRESS = "69018A94-CFE3-F1E1-5F6D-958E22319B47"

ROBOT_NAME_HINTS = [
    "HMSOFT",
    "HM SOFT",
    "HM-10",
    "HM10",
]

ROBOT_ONLY_PICKER = True

UART_CANDIDATES = [
    {
        "name": "Nordic UART",
        "service": "6e400001-b5a3-f393-e0a9-e50e24dcca9e",
        "tx": "6e400003-b5a3-f393-e0a9-e50e24dcca9e",
        "rx": "6e400002-b5a3-f393-e0a9-e50e24dcca9e",
    },
    {
        "name": "HM-10 / AT-09",
        "service": "0000ffe0-0000-1000-8000-00805f9b34fb",
        "tx": "0000ffe1-0000-1000-8000-00805f9b34fb",
        "rx": "0000ffe1-0000-1000-8000-00805f9b34fb",
    },
]

SCREEN_W = 1240
SCREEN_H = 820
FPS = 30

BG = (18, 18, 18)
WHITE = (235, 235, 235)
GRAY = (140, 140, 140)
GREEN = (70, 200, 110)
RED = (220, 80, 80)
BLUE = (90, 150, 230)
YELLOW = (230, 220, 90)
CYAN = (90, 220, 220)
MAGENTA = (220, 120, 230)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def draw_text(screen, text, font, color, x, y):
    surf = font.render(text, True, color)
    screen.blit(surf, (x, y))


def tank_mix(forward, turn):
    left = clamp(forward + turn, -1.0, 1.0)
    right = clamp(forward - turn, -1.0, 1.0)
    return left, right


def scale_motor(v):
    return int(v * 255)


def normalize_addr(addr):
    return (addr or "").strip().upper()


def parse_ultrasonic(resp):
    parts = resp.split()
    if len(parts) != 4 or parts[0] != "ULTRASONIC":
        raise RuntimeError(f"Bad ultrasonic response: {resp}")
    return {
        "left": int(parts[1]),
        "center": int(parts[2]),
        "right": int(parts[3]),
    }


def name_matches_robot(name):
    up = (name or "").upper()
    return any(hint in up for hint in ROBOT_NAME_HINTS)


def device_is_robot(row):
    addr = normalize_addr(row.get("address", ""))
    name = row.get("name", "")
    service_uuids = [u.lower() for u in row.get("service_uuids", [])]

    if TARGET_BLE_ADDRESS and addr == normalize_addr(TARGET_BLE_ADDRESS):
        return True
    if name_matches_robot(name):
        return True
    if "0000ffe0-0000-1000-8000-00805f9b34fb" in service_uuids:
        return True
    if "6e400001-b5a3-f393-e0a9-e50e24dcca9e" in service_uuids:
        return True
    return False


def device_score(row):
    score = int(row.get("rssi", -999))
    addr = normalize_addr(row.get("address", ""))
    name = (row.get("name", "") or "").upper()
    service_uuids = [u.lower() for u in row.get("service_uuids", [])]

    if TARGET_BLE_ADDRESS and addr == normalize_addr(TARGET_BLE_ADDRESS):
        score += 5000
    if "HMSOFT" in name:
        score += 1000
    if name_matches_robot(name):
        score += 300
    if "0000ffe0-0000-1000-8000-00805f9b34fb" in service_uuids:
        score += 250
    if "6e400001-b5a3-f393-e0a9-e50e24dcca9e" in service_uuids:
        score += 250
    return score


class BLEWorker:
    def __init__(self):
        self.loop = None
        self.thread = None
        self.cmd_q = queue.Queue()
        self.result_q = queue.Queue()

        self.client = None
        self.connected = False

        self.device_name = None
        self.device_address = None
        self.rx_char = None
        self.tx_char = None
        self.scan_results = []
        self.rx_buffer = ""
        self.response_queue = None

    def start(self):
        if self.thread is not None:
            return
        self.thread = threading.Thread(target=self._thread_main, daemon=True)
        self.thread.start()

    def submit(self, cmd, payload=None):
        self.start()
        self.cmd_q.put((cmd, payload or {}))

    def get_result_nowait(self):
        try:
            return self.result_q.get_nowait()
        except queue.Empty:
            return None

    def _thread_main(self):
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        self.response_queue = asyncio.Queue()
        self.loop.create_task(self._command_loop())
        self.loop.run_forever()

    async def _command_loop(self):
        while True:
            cmd, payload = await self.loop.run_in_executor(None, self.cmd_q.get)
            try:
                if cmd == "scan":
                    result = await self._scan_devices()
                    self.result_q.put((cmd, result, None))
                elif cmd == "connect":
                    result = await self._connect(payload["address"])
                    self.result_q.put((cmd, result, None))
                elif cmd == "disconnect":
                    result = await self._disconnect()
                    self.result_q.put((cmd, result, None))
                elif cmd == "request":
                    result = await self._request(payload["line"])
                    self.result_q.put((cmd, result, None))
            except Exception as e:
                self.result_q.put((cmd, None, str(e)))

    async def _scan_devices(self):
        found = await BleakScanner.discover(timeout=5.0, return_adv=True)

        rows = []
        for address, pair in found.items():
            device, adv = pair
            name = device.name or adv.local_name or "(unnamed)"
            rows.append({
                "name": name,
                "address": address,
                "rssi": adv.rssi,
                "service_uuids": [u.lower() for u in (adv.service_uuids or [])],
            })

        robot_rows = [row for row in rows if device_is_robot(row)]
        robot_rows.sort(key=device_score, reverse=True)

        if robot_rows:
            self.scan_results = robot_rows
            return robot_rows

        if ROBOT_ONLY_PICKER:
            self.scan_results = []
            return []

        rows.sort(key=device_score, reverse=True)
        self.scan_results = rows
        return rows

    def _notification_handler(self, characteristic, data):
        text = data.decode("utf-8", errors="replace")
        self.rx_buffer += text

        while "\n" in self.rx_buffer:
            line, self.rx_buffer = self.rx_buffer.split("\n", 1)
            line = line.strip()
            if line:
                self.loop.call_soon_threadsafe(self.response_queue.put_nowait, line)

    async def _find_uart_characteristics(self):
        services = self.client.services
        if services is None:
            raise RuntimeError("No BLE services discovered")

        for candidate in UART_CANDIDATES:
            svc_uuid = candidate["service"].lower()
            rx_uuid = candidate["rx"].lower()
            tx_uuid = candidate["tx"].lower()

            rx_char = None
            tx_char = None

            for service in services:
                if service.uuid.lower() != svc_uuid:
                    continue
                for char in service.characteristics:
                    cu = char.uuid.lower()
                    if cu == rx_uuid:
                        rx_char = char
                    if cu == tx_uuid:
                        tx_char = char

            if rx_char is not None and tx_char is not None:
                return rx_char, tx_char, candidate["name"]

        writable = []
        notifiable = []

        for service in services:
            for char in service.characteristics:
                props = {p.lower() for p in char.properties}
                if "write" in props or "write-without-response" in props:
                    writable.append(char)
                if "notify" in props or "indicate" in props:
                    notifiable.append(char)

        if not writable:
            raise RuntimeError("No writable BLE characteristic found")
        if not notifiable:
            raise RuntimeError("No notify BLE characteristic found")

        for char in writable:
            if char in notifiable:
                return char, char, "heuristic shared characteristic"

        return writable[0], notifiable[0], "heuristic separate characteristics"

    async def _connect(self, address):
        await self._disconnect()

        self.client = BleakClient(address)
        await self.client.connect()

        if self.client.services is None:
            raise RuntimeError("BLE services not available after connect")

        self.rx_char, self.tx_char, mode = await self._find_uart_characteristics()
        await self.client.start_notify(self.tx_char, self._notification_handler)

        self.connected = True
        self.device_address = address
        self.device_name = address

        for dev in self.scan_results:
            if normalize_addr(dev["address"]) == normalize_addr(address):
                self.device_name = dev["name"]
                break

        rx_props = sorted({p.lower() for p in self.rx_char.properties})
        tx_props = sorted({p.lower() for p in self.tx_char.properties})

        return {
            "name": self.device_name,
            "address": self.device_address,
            "rx_uuid": str(self.rx_char.uuid),
            "tx_uuid": str(self.tx_char.uuid),
            "rx_props": ", ".join(rx_props),
            "tx_props": ", ".join(tx_props),
            "mode": mode,
        }

    async def _disconnect(self):
        if self.client is not None:
            try:
                if self.tx_char is not None:
                    try:
                        await self.client.stop_notify(self.tx_char)
                    except Exception:
                        pass
                await self.client.disconnect()
            finally:
                self.client = None

        self.connected = False
        self.device_name = None
        self.device_address = None
        self.rx_char = None
        self.tx_char = None
        self.rx_buffer = ""
        return {"status": "disconnected"}

    async def _request(self, line):
        if not self.client or not self.connected:
            raise RuntimeError("Not connected")
        if self.rx_char is None:
            raise RuntimeError("RX characteristic not ready")

        while not self.response_queue.empty():
            try:
                self.response_queue.get_nowait()
            except asyncio.QueueEmpty:
                break

        props = {p.lower() for p in self.rx_char.properties}
        use_response = "write" in props

        await self.client.write_gatt_char(
            self.rx_char,
            (line + "\n").encode("utf-8"),
            response=use_response,
        )

        timeout = 2.5 if line == "READ_ULTRASONIC" else 1.5
        resp = await asyncio.wait_for(self.response_queue.get(), timeout=timeout)
        if resp is None:
            raise RuntimeError("Empty BLE response")

        resp = str(resp).strip()
        if not resp:
            raise RuntimeError("Blank BLE response")
        return resp


class RightWallFollower:
    def __init__(self):
        self.enabled = False
        self.state = "idle"
        self.action_until = 0.0
        self.last_ultra = {"left": 999, "center": 999, "right": 999}
        self.pending_samples = []
        self.sample_target = 3
        self.sample_gap_s = 0.02
        self.next_sample_time = 0.0
        self.follow_refresh_s = 0.22
        self.last_decision_time = 0.0
        self.last_command = (0, 0)
        self.last_status = "Idle"

        self.front_block_cm = 14
        self.right_open_cm = 24
        self.right_target_cm = 11
        self.base_speed = 105
        self.turn_speed = 110
        self.turn_right_ms = 340
        self.turn_left_ms = 340
        self.post_turn_forward_ms = 180
        self.kp = 7.0
        self.max_correction = 45
        self.invalid_reading = 999
        self.valid_max_cm = 250

    def start(self):
        self.enabled = True
        self.state = "sense"
        self.action_until = 0.0
        self.pending_samples = []
        self.next_sample_time = 0.0
        self.last_decision_time = 0.0
        self.last_status = "Right-wall follower started"

    def stop(self):
        self.enabled = False
        self.state = "idle"
        self.action_until = 0.0
        self.pending_samples = []
        self.last_command = (0, 0)
        self.last_status = "Right-wall follower stopped"

    def _is_valid(self, value):
        return 0 < value < self.valid_max_cm and value != self.invalid_reading

    def _clean(self, value):
        return value if self._is_valid(value) else None

    def _robust_pick(self, values):
        valid = [v for v in values if self._is_valid(v)]
        if not valid:
            return self.invalid_reading
        valid.sort()
        return valid[len(valid) // 2]

    def next_request(self, now, pending_request):
        if not self.enabled or pending_request is not None:
            return None

        if self.state == "sense":
            if len(self.pending_samples) < self.sample_target and now >= self.next_sample_time:
                return "READ_ULTRASONIC"

        return None

    def update_with_ultrasonic(self, distances, now):
        if not self.enabled:
            return

        self.pending_samples.append(distances)
        self.next_sample_time = now + self.sample_gap_s

        if len(self.pending_samples) >= self.sample_target:
            self.last_ultra = {
                "left": self._robust_pick([d["left"] for d in self.pending_samples]),
                "center": self._robust_pick([d["center"] for d in self.pending_samples]),
                "right": self._robust_pick([d["right"] for d in self.pending_samples]),
            }
            self.pending_samples.clear()
            self._decide_from_latest(now)

    def _decide_from_latest(self, now):
        left = self._clean(self.last_ultra["left"])
        center = self._clean(self.last_ultra["center"])
        right = self._clean(self.last_ultra["right"])

        right_open = (right is None) or (right > self.right_open_cm)
        front_blocked = (center is not None) and (center < self.front_block_cm)

        if right_open:
            self.state = "turn_right"
            self.action_until = now + (self.turn_right_ms / 1000.0)
            self.last_decision_time = now
            self.last_command = (self.turn_speed, -self.turn_speed)
            self.last_status = "Turning right into opening"
            return

        if front_blocked:
            self.state = "turn_left"
            self.action_until = now + (self.turn_left_ms / 1000.0)
            self.last_decision_time = now
            self.last_command = (-self.turn_speed, self.turn_speed)
            self.last_status = "Turning left to avoid wall"
            return

        if right is None:
            correction = int(self.max_correction * 0.6)
        else:
            error = right - self.right_target_cm
            correction = int(clamp(error * self.kp, -self.max_correction, self.max_correction))

        left_cmd = clamp(self.base_speed + correction, -255, 255)
        right_cmd = clamp(self.base_speed - correction, -255, 255)
        self.state = "follow"
        self.last_decision_time = now
        self.last_command = (left_cmd, right_cmd)
        self.last_status = f"Following wall L={left_cmd} R={right_cmd}"

    def tick(self, now):
        if not self.enabled:
            return 0, 0

        if self.state == "turn_right":
            if now < self.action_until:
                return self.turn_speed, -self.turn_speed
            self.state = "post_turn_forward"
            self.action_until = now + (self.post_turn_forward_ms / 1000.0)
            self.last_command = (self.base_speed, self.base_speed)
            self.last_status = "Settling after right turn"
            return self.last_command

        if self.state == "turn_left":
            if now < self.action_until:
                return -self.turn_speed, self.turn_speed
            self.state = "post_turn_forward"
            self.action_until = now + (self.post_turn_forward_ms / 1000.0)
            self.last_command = (self.base_speed, self.base_speed)
            self.last_status = "Settling after left turn"
            return self.last_command

        if self.state == "post_turn_forward":
            if now < self.action_until:
                return self.base_speed, self.base_speed
            self.state = "sense"
            self.pending_samples.clear()
            self.next_sample_time = 0.0
            self.last_command = (self.base_speed, self.base_speed)
            self.last_status = "Sampling sensors"
            return self.last_command

        if self.state == "follow":
            if now - self.last_decision_time >= self.follow_refresh_s:
                self.state = "sense"
                self.pending_samples.clear()
                self.next_sample_time = 0.0
                self.last_status = "Refreshing sensors"
            return self.last_command

        if self.state == "sense":
            if self.last_command != (0, 0):
                return self.last_command
            return self.base_speed, self.base_speed

        return 0, 0


def main():
    pygame.init()
    pygame.joystick.init()

    screen = pygame.display.set_mode((SCREEN_W, SCREEN_H))
    pygame.display.set_caption("Maze Robot BLE Control")
    clock = pygame.time.Clock()

    font = pygame.font.SysFont(None, 38)
    small_font = pygame.font.SysFont(None, 22)
    big_font = pygame.font.SysFont(None, 52)
    mono_font = pygame.font.SysFont("monospace", 20)

    joystick = None
    if pygame.joystick.get_count() > 0:
        joystick = pygame.joystick.Joystick(0)
        joystick.init()

    worker = BLEWorker()
    right_wall = RightWallFollower()

    state = "menu"
    status = "Not connected"
    devices = []
    selected_device = 0
    connected = False
    connect_info = None
    pending_request = None
    pending_context = None
    ultrasonic = {"left": "--", "center": "--", "right": "--"}

    last_drive_send = 0.0
    last_ultrasonic_poll = 0.0

    running = True
    while running:
        clock.tick(FPS)
        now = time.time()

        result = worker.get_result_nowait()
        while result is not None:
            cmd, payload, err = result

            if cmd == "scan":
                if err:
                    status = f"Scan failed: {err}"
                else:
                    devices = payload
                    selected_device = 0
                    state = "scan"
                    if devices:
                        top = devices[0]
                        status = f"Found {len(devices)} robot candidate(s). Top: {top['name']} {top['address']}"
                    else:
                        status = "No robot-like BLE devices found."

            elif cmd == "connect":
                if err:
                    connected = False
                    connect_info = None
                    state = "scan"
                    status = f"Connect failed: {err}"
                else:
                    connected = True
                    connect_info = payload
                    state = "menu"
                    status = f"Connected to {payload['name']} [{payload['address']}]"

            elif cmd == "disconnect":
                connected = False
                connect_info = None
                right_wall.stop()
                state = "menu"
                status = "Disconnected"

            elif cmd == "request":
                req_kind = pending_request
                req_context = pending_context
                pending_request = None
                pending_context = None

                if err:
                    if req_kind in ("ultrasonic", "maze_ultrasonic"):
                        status = f"Ultrasonic read failed: {err}"
                        if req_kind == "maze_ultrasonic" and right_wall.enabled:
                            right_wall.state = "sense"
                            right_wall.next_sample_time = now + 0.10
                    else:
                        connected = False
                        connect_info = None
                        right_wall.stop()
                        state = "menu"
                        status = f"BLE request failed: {err}"
                elif payload is None:
                    status = "Robot returned no data"
                else:
                    payload = str(payload).strip()
                    if payload == "PONG":
                        status = "Ping OK"
                    elif payload.startswith("ULTRASONIC"):
                        try:
                            ultrasonic = parse_ultrasonic(payload)
                            if req_kind == "maze_ultrasonic":
                                right_wall.update_with_ultrasonic(ultrasonic, now)
                                status = right_wall.last_status
                            else:
                                status = f"Ultrasonic updated L={ultrasonic['left']} C={ultrasonic['center']} R={ultrasonic['right']}"
                        except Exception as e:
                            status = f"Bad ultrasonic response: {e}"
                    else:
                        if req_kind in ("ultrasonic", "maze_ultrasonic"):
                            status = f"Unexpected ultrasonic payload: {payload}"
                        elif req_kind == "drive" and req_context is not None:
                            status = f"Drive L={req_context[0]} R={req_context[1]}"
                        else:
                            status = payload

            result = worker.get_result_nowait()

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    if state in ("drive", "auto_maze"):
                        if connected and pending_request is None:
                            worker.submit("request", {"line": "STOP"})
                            pending_request = "stop"
                        right_wall.stop()
                        state = "menu"
                    elif state == "scan":
                        state = "menu"
                    else:
                        running = False

                elif event.key == pygame.K_d:
                    right_wall.stop()
                    if connected:
                        worker.submit("disconnect")

                elif state == "menu":
                    if event.key == pygame.K_1:
                        status = "Scanning for robot BLE device..."
                        devices = []
                        selected_device = 0
                        worker.submit("scan")

                    elif event.key in (pygame.K_RETURN, pygame.K_2) and connected:
                        right_wall.stop()
                        state = "drive"
                        status = "Drive mode active"

                    elif event.key == pygame.K_3 and connected:
                        right_wall.start()
                        state = "auto_maze"
                        status = "Right-wall follower active"

                    elif event.key == pygame.K_4 and connected and pending_request is None:
                        worker.submit("request", {"line": "READ_ULTRASONIC"})
                        pending_request = "ultrasonic"

                    elif event.key == pygame.K_p and connected and pending_request is None:
                        worker.submit("request", {"line": "PING"})
                        pending_request = "ping"

                    elif event.key == pygame.K_q:
                        right_wall.front_block_cm = max(5, right_wall.front_block_cm - 1)
                    elif event.key == pygame.K_w:
                        right_wall.front_block_cm = min(100, right_wall.front_block_cm + 1)
                    elif event.key == pygame.K_a:
                        right_wall.right_open_cm = max(5, right_wall.right_open_cm - 1)
                    elif event.key == pygame.K_s:
                        right_wall.right_open_cm = min(100, right_wall.right_open_cm + 1)
                    elif event.key == pygame.K_z:
                        right_wall.right_target_cm = max(4, right_wall.right_target_cm - 1)
                    elif event.key == pygame.K_x:
                        right_wall.right_target_cm = min(100, right_wall.right_target_cm + 1)
                    elif event.key == pygame.K_c:
                        right_wall.base_speed = max(50, right_wall.base_speed - 5)
                    elif event.key == pygame.K_v:
                        right_wall.base_speed = min(255, right_wall.base_speed + 5)
                    elif event.key == pygame.K_n:
                        right_wall.turn_speed = max(50, right_wall.turn_speed - 5)
                    elif event.key == pygame.K_m:
                        right_wall.turn_speed = min(255, right_wall.turn_speed + 5)
                    elif event.key == pygame.K_f:
                        right_wall.turn_right_ms = max(100, right_wall.turn_right_ms - 10)
                    elif event.key == pygame.K_g:
                        right_wall.turn_right_ms = min(1200, right_wall.turn_right_ms + 10)
                    elif event.key == pygame.K_h:
                        right_wall.turn_left_ms = max(100, right_wall.turn_left_ms - 10)
                    elif event.key == pygame.K_j:
                        right_wall.turn_left_ms = min(1200, right_wall.turn_left_ms + 10)
                    elif event.key == pygame.K_k:
                        right_wall.kp = max(1.0, right_wall.kp - 0.5)
                    elif event.key == pygame.K_l:
                        right_wall.kp = min(20.0, right_wall.kp + 0.5)

                elif state == "scan":
                    if event.key == pygame.K_r:
                        status = "Scanning for robot BLE device..."
                        worker.submit("scan")
                    elif event.key == pygame.K_UP and devices:
                        selected_device = (selected_device - 1) % len(devices)
                    elif event.key == pygame.K_DOWN and devices:
                        selected_device = (selected_device + 1) % len(devices)
                    elif event.key == pygame.K_RETURN and devices:
                        dev = devices[selected_device]
                        worker.submit("connect", {"address": dev["address"]})
                        status = f"Connecting to {dev['name']} [{dev['address']}]..."
                    elif event.key == pygame.K_a and devices:
                        dev = devices[0]
                        worker.submit("connect", {"address": dev["address"]})
                        status = f"Auto-connecting to top robot [{dev['address']}]..."

                elif state == "drive":
                    if event.key == pygame.K_SPACE and connected and pending_request is None:
                        worker.submit("request", {"line": "STOP"})
                        pending_request = "stop"
                    elif event.key == pygame.K_u and connected and pending_request is None:
                        worker.submit("request", {"line": "READ_ULTRASONIC"})
                        pending_request = "ultrasonic"
                    elif event.key == pygame.K_m and connected:
                        right_wall.start()
                        state = "auto_maze"
                        status = "Right-wall follower active"

                elif state == "auto_maze":
                    if event.key == pygame.K_SPACE and connected and pending_request is None:
                        right_wall.stop()
                        worker.submit("request", {"line": "STOP"})
                        pending_request = "stop"
                        state = "menu"
                    elif event.key == pygame.K_u and connected and pending_request is None:
                        worker.submit("request", {"line": "READ_ULTRASONIC"})
                        pending_request = "ultrasonic"
                    elif event.key == pygame.K_q:
                        right_wall.front_block_cm = max(5, right_wall.front_block_cm - 1)
                    elif event.key == pygame.K_w:
                        right_wall.front_block_cm = min(100, right_wall.front_block_cm + 1)
                    elif event.key == pygame.K_a:
                        right_wall.right_open_cm = max(5, right_wall.right_open_cm - 1)
                    elif event.key == pygame.K_s:
                        right_wall.right_open_cm = min(100, right_wall.right_open_cm + 1)
                    elif event.key == pygame.K_z:
                        right_wall.right_target_cm = max(4, right_wall.right_target_cm - 1)
                    elif event.key == pygame.K_x:
                        right_wall.right_target_cm = min(100, right_wall.right_target_cm + 1)
                    elif event.key == pygame.K_c:
                        right_wall.base_speed = max(50, right_wall.base_speed - 5)
                    elif event.key == pygame.K_v:
                        right_wall.base_speed = min(255, right_wall.base_speed + 5)
                    elif event.key == pygame.K_n:
                        right_wall.turn_speed = max(50, right_wall.turn_speed - 5)
                    elif event.key == pygame.K_m:
                        right_wall.turn_speed = min(255, right_wall.turn_speed + 5)
                    elif event.key == pygame.K_f:
                        right_wall.turn_right_ms = max(100, right_wall.turn_right_ms - 10)
                    elif event.key == pygame.K_g:
                        right_wall.turn_right_ms = min(1200, right_wall.turn_right_ms + 10)
                    elif event.key == pygame.K_h:
                        right_wall.turn_left_ms = max(100, right_wall.turn_left_ms - 10)
                    elif event.key == pygame.K_j:
                        right_wall.turn_left_ms = min(1200, right_wall.turn_left_ms + 10)
                    elif event.key == pygame.K_k:
                        right_wall.kp = max(1.0, right_wall.kp - 0.5)
                    elif event.key == pygame.K_l:
                        right_wall.kp = min(20.0, right_wall.kp + 0.5)

        if state == "drive" and connected and joystick is not None and pending_request is None:
            if now - last_drive_send > 0.07:
                pygame.event.pump()

                # Steering is left stick X only.
                turn = joystick.get_axis(0)

                # RT forward, LT reverse. Both usually rest at -1 and move toward +1.
                raw_rt = joystick.get_axis(5)
                raw_lt = joystick.get_axis(4)

                rt = (raw_rt + 1.0) / 2.0
                lt = (raw_lt + 1.0) / 2.0

                deadzone = 0.12
                if abs(turn) < deadzone:
                    turn = 0.0
                if rt < 0.05:
                    rt = 0.0
                if lt < 0.05:
                    lt = 0.0

                throttle = rt - lt

                # No trigger held -> no movement and no turning.
                if abs(throttle) < 0.05:
                    left = 0.0
                    right = 0.0
                else:
                    steer_scale = abs(throttle)
                    left = clamp(throttle + (turn * steer_scale), -1.0, 1.0)
                    right = clamp(throttle - (turn * steer_scale), -1.0, 1.0)

                left_cmd = scale_motor(left)
                right_cmd = scale_motor(right)

                worker.submit("request", {"line": f"DRIVE {left_cmd} {right_cmd}"})
                pending_request = "drive"
                pending_context = (left_cmd, right_cmd)
                last_drive_send = now

            if now - last_ultrasonic_poll > 0.35 and pending_request is None:
                worker.submit("request", {"line": "READ_ULTRASONIC"})
                pending_request = "ultrasonic"
                last_ultrasonic_poll = now

        if state == "auto_maze" and connected and right_wall.enabled:
            if pending_request is None:
                next_req = right_wall.next_request(now, pending_request)
                if next_req is not None:
                    worker.submit("request", {"line": next_req})
                    pending_request = "maze_ultrasonic"
                elif now - last_drive_send > 0.08:
                    left_cmd, right_cmd = right_wall.tick(now)
                    worker.submit("request", {"line": f"DRIVE {left_cmd} {right_cmd}"})
                    pending_request = "drive"
                    pending_context = (left_cmd, right_cmd)
                    last_drive_send = now

        screen.fill(BG)

        draw_text(screen, "Maze Robot BLE Control", big_font, WHITE, 30, 20)
        draw_text(screen, f"Connection: {'Connected' if connected else 'Disconnected'}", font, GREEN if connected else RED, 30, 88)
        draw_text(screen, f"Status: {status}", small_font, YELLOW, 30, 132)

        draw_text(screen, "Ultrasonic", font, CYAN, 790, 88)
        draw_text(screen, f"Left:   {ultrasonic['left']}", mono_font, WHITE, 790, 142)
        draw_text(screen, f"Center: {ultrasonic['center']}", mono_font, WHITE, 790, 172)
        draw_text(screen, f"Right:  {ultrasonic['right']}", mono_font, WHITE, 790, 202)

        if joystick is None:
            draw_text(screen, "Joystick: not detected", small_font, RED, 790, 242)
        else:
            draw_text(screen, f"Joystick: {joystick.get_name()}", small_font, GREEN, 790, 242)

        if connected and connect_info:
            draw_text(screen, f"Device: {connect_info['name']}", small_font, WHITE, 790, 286)
            draw_text(screen, f"Address: {connect_info['address']}", mono_font, GRAY, 790, 316)
            draw_text(screen, f"Mode: {connect_info['mode']}", small_font, GRAY, 790, 346)
            draw_text(screen, f"RX: {connect_info['rx_uuid']}", mono_font, GRAY, 790, 376)
            draw_text(screen, f"TX: {connect_info['tx_uuid']}", mono_font, GRAY, 790, 406)
            draw_text(screen, f"RX props: {connect_info['rx_props']}", small_font, GRAY, 790, 436)
            draw_text(screen, f"TX props: {connect_info['tx_props']}", small_font, GRAY, 790, 466)

        draw_text(screen, "Right-wall follower", font, MAGENTA, 790, 500)
        draw_text(screen, f"Mode: {'ACTIVE' if right_wall.enabled else 'OFF'}", small_font, GREEN if right_wall.enabled else RED, 790, 545)
        draw_text(screen, f"State: {right_wall.state}", small_font, WHITE, 790, 570)
        draw_text(screen, f"Last cmd: L={right_wall.last_command[0]} R={right_wall.last_command[1]}", small_font, WHITE, 790, 595)
        draw_text(screen, f"Front block: {right_wall.front_block_cm} cm  (Q/W)", small_font, CYAN, 790, 620)
        draw_text(screen, f"Right open:  {right_wall.right_open_cm} cm  (A/S)", small_font, CYAN, 790, 645)
        draw_text(screen, f"Right target:{right_wall.right_target_cm} cm  (Z/X)", small_font, CYAN, 790, 670)
        draw_text(screen, f"Base speed:  {right_wall.base_speed}  (C/V)", small_font, CYAN, 790, 695)
        draw_text(screen, f"Burst ms:    {getattr(right_wall, 'follow_burst_ms', '--')}  (B/N)", small_font, CYAN, 790, 720)
        draw_text(screen, f"Turn speed:  {right_wall.turn_speed}  (I/O)", small_font, CYAN, 790, 745)
        draw_text(screen, f"Turn speed:  {right_wall.turn_speed}  (N/M)", small_font, CYAN, 790, 780)

        if state == "menu":
            draw_text(screen, "Main Menu", font, BLUE, 30, 210)
            draw_text(screen, "1 - Scan for robot", small_font, WHITE, 60, 265)
            draw_text(screen, "2 / ENTER - Drive Mode", small_font, WHITE, 60, 295)
            draw_text(screen, "3 - Start right-wall follower", small_font, WHITE, 60, 325)
            draw_text(screen, "4 - Read ultrasonic once", small_font, WHITE, 60, 355)
            draw_text(screen, "P - Ping robot", small_font, WHITE, 60, 385)
            draw_text(screen, "D - Disconnect", small_font, WHITE, 60, 415)
            draw_text(screen, "ESC - Quit", small_font, WHITE, 60, 445)
            draw_text(screen, "F/G right turn   H/J left turn   K/L gain", small_font, WHITE, 60, 495)
            draw_text(screen, "B/N burst ms   I/O turn speed", small_font, WHITE, 60, 523)

        elif state == "scan":
            draw_text(screen, "Robot BLE Picker", font, BLUE, 30, 210)
            draw_text(screen, "R - Rescan", small_font, WHITE, 60, 270)
            draw_text(screen, "UP / DOWN - Select robot", small_font, WHITE, 60, 300)
            draw_text(screen, "ENTER - Connect selected robot", small_font, WHITE, 60, 330)
            draw_text(screen, "A - Auto-connect top result", small_font, WHITE, 60, 360)
            draw_text(screen, "ESC - Back", small_font, WHITE, 60, 390)

            x = 380
            y = 245
            if not devices:
                draw_text(screen, "No robot devices found", small_font, RED, x, y)
            else:
                for i, dev in enumerate(devices[:8]):
                    color = GREEN if i == selected_device else WHITE
                    prefix = "> " if i == selected_device else "  "
                    draw_text(screen, f"{prefix}{dev['name']}  RSSI={dev['rssi']}", small_font, color, x, y + i * 52)
                    draw_text(screen, dev["address"], mono_font, GRAY, x + 25, y + i * 52 + 22)

        elif state == "drive":
            draw_text(screen, "Drive Mode", font, BLUE, 30, 210)
            draw_text(screen, "LX steer   RT forward   LT reverse", small_font, WHITE, 60, 270)
            draw_text(screen, "Turning requires RT or LT", small_font, WHITE, 60, 298)
            draw_text(screen, "SPACE stop   U ultrasonic   M auto", small_font, WHITE, 60, 326)
            draw_text(screen, "D disconnect   ESC menu", small_font, WHITE, 60, 354)

            if joystick is not None:
                pygame.event.pump()
                draw_text(screen, f"LX: {joystick.get_axis(0): .2f}", mono_font, WHITE, 60, 410)
                draw_text(screen, f"LT a4: {joystick.get_axis(4): .2f}", mono_font, WHITE, 60, 438)
                draw_text(screen, f"RT a5: {joystick.get_axis(5): .2f}", mono_font, WHITE, 60, 466)

        elif state == "auto_maze":
            draw_text(screen, "Auto Maze: Right-Wall Follower", font, BLUE, 30, 210)
            draw_text(screen, "SPACE - Stop auto mode", small_font, WHITE, 60, 280)
            draw_text(screen, "U - Read ultrasonic once", small_font, WHITE, 60, 320)
            draw_text(screen, "Q/W A/S Z/X C/V B/N I/O F/G H/J K/L tune live", small_font, WHITE, 60, 360)
            draw_text(screen, "D - Disconnect", small_font, WHITE, 60, 400)
            draw_text(screen, "ESC - Stop and return to menu", small_font, WHITE, 60, 440)
            draw_text(screen, right_wall.last_status, small_font, MAGENTA, 60, 500)

        pygame.display.flip()

    if connected:
        right_wall.stop()
        worker.submit("request", {"line": "STOP"})
        time.sleep(0.1)
        worker.submit("disconnect")

    pygame.quit()
    sys.exit()


if __name__ == "__main__":
    main()
