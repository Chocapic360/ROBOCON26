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

SCREEN_W = 1180
SCREEN_H = 760
FPS = 30

BG = (18, 18, 18)
WHITE = (235, 235, 235)
GRAY = (140, 140, 140)
GREEN = (70, 200, 110)
RED = (220, 80, 80)
BLUE = (90, 150, 230)
YELLOW = (230, 220, 90)
CYAN = (90, 220, 220)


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
                elif cmd == "send_only":
                    result = await self._send_only(payload["line"])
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

    async def _send_only(self, line):
        if not self.client or not self.connected:
            raise RuntimeError("Not connected")
        if self.rx_char is None:
            raise RuntimeError("RX characteristic not ready")

        props = {p.lower() for p in self.rx_char.properties}
        use_response = False
        if "write-without-response" not in props and "write" in props:
            use_response = True

        await self.client.write_gatt_char(
            self.rx_char,
            (line + "\n").encode("utf-8"),
            response=use_response,
        )
        return {"status": "sent", "line": line}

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
        use_response = False
        if "write-without-response" not in props and "write" in props:
            use_response = True

        await self.client.write_gatt_char(
            self.rx_char,
            (line + "\n").encode("utf-8"),
            response=use_response,
        )

        resp = await asyncio.wait_for(self.response_queue.get(), timeout=2.0)
        if resp is None:
            raise RuntimeError("Empty BLE response")

        resp = str(resp).strip()
        if not resp:
            raise RuntimeError("Blank BLE response")
        return resp


def main():
    pygame.init()
    pygame.joystick.init()

    screen = pygame.display.set_mode((SCREEN_W, SCREEN_H))
    pygame.display.set_caption("Maze Robot BLE Control (Linux)")
    clock = pygame.time.Clock()

    font = pygame.font.SysFont(None, 38)
    small_font = pygame.font.SysFont(None, 28)
    big_font = pygame.font.SysFont(None, 52)
    mono_font = pygame.font.SysFont("monospace", 22)

    joystick = None
    if pygame.joystick.get_count() > 0:
        joystick = pygame.joystick.Joystick(0)
        joystick.init()

    worker = BLEWorker()

    state = "menu"
    status = "Not connected"
    devices = []
    selected_device = 0
    connected = False
    connect_info = None
    pending_request = None
    ultrasonic = {"left": "--", "center": "--", "right": "--"}

    maze_front_block = 14
    maze_side_open = 18
    maze_fwd_speed = 145
    maze_turn_speed = 145
    maze_turn90_ms = 270
    maze_heading = 1  # EAST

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
                state = "menu"
                status = "Disconnected"

            elif cmd == "request":
                pending_request = None
                if err:
                    connected = False
                    connect_info = None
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
                            status = "Ultrasonic updated"
                        except Exception as e:
                            status = f"Bad ultrasonic response: {e}"
                    else:
                        status = payload

            elif cmd == "send_only":
                if err:
                    connected = False
                    connect_info = None
                    state = "menu"
                    status = f"BLE send failed: {err}"

            result = worker.get_result_nowait()

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    if state == "drive":
                        if connected and pending_request is None:
                            worker.submit("send_only", {"line": "STOP"})
                        state = "menu"
                    elif state == "scan":
                        state = "menu"
                    else:
                        running = False

                elif event.key == pygame.K_d:
                    if connected:
                        worker.submit("disconnect")

                elif state == "menu":
                    if event.key == pygame.K_1:
                        status = "Scanning for robot BLE device..."
                        devices = []
                        selected_device = 0
                        worker.submit("scan")

                    elif event.key in (pygame.K_RETURN, pygame.K_2) and connected:
                        state = "drive"
                        status = "Drive mode active"

                    elif event.key == pygame.K_3 and connected and pending_request is None:
                        cmd = f"SET_MAZE {maze_front_block} {maze_side_open} {maze_fwd_speed} {maze_turn_speed} {maze_turn90_ms} {maze_heading}"
                        worker.submit("request", {"line": cmd})
                        pending_request = "set_maze"

                    elif event.key == pygame.K_4 and connected and pending_request is None:
                        worker.submit("request", {"line": "START_MAZE"})
                        pending_request = "start_maze"

                    elif event.key == pygame.K_5 and connected and pending_request is None:
                        worker.submit("request", {"line": "STOP_MAZE"})
                        pending_request = "stop_maze"

                    elif event.key == pygame.K_6 and connected and pending_request is None:
                        worker.submit("request", {"line": "READ_ULTRASONIC"})
                        pending_request = "ultrasonic"

                    elif event.key == pygame.K_p and connected and pending_request is None:
                        worker.submit("request", {"line": "PING"})
                        pending_request = "ping"

                    elif event.key == pygame.K_q:
                        maze_front_block = max(5, maze_front_block - 1)
                    elif event.key == pygame.K_w:
                        maze_front_block = min(100, maze_front_block + 1)
                    elif event.key == pygame.K_a:
                        maze_side_open = max(5, maze_side_open - 1)
                    elif event.key == pygame.K_s:
                        maze_side_open = min(100, maze_side_open + 1)
                    elif event.key == pygame.K_z:
                        maze_fwd_speed = max(60, maze_fwd_speed - 5)
                    elif event.key == pygame.K_x:
                        maze_fwd_speed = min(255, maze_fwd_speed + 5)
                    elif event.key == pygame.K_c:
                        maze_turn_speed = max(60, maze_turn_speed - 5)
                    elif event.key == pygame.K_v:
                        maze_turn_speed = min(255, maze_turn_speed + 5)
                    elif event.key == pygame.K_n:
                        maze_turn90_ms = max(100, maze_turn90_ms - 5)
                    elif event.key == pygame.K_m:
                        maze_turn90_ms = min(1000, maze_turn90_ms + 5)
                    elif event.key == pygame.K_h:
                        maze_heading = (maze_heading - 1) % 4
                    elif event.key == pygame.K_j:
                        maze_heading = (maze_heading + 1) % 4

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
                    if event.key == pygame.K_SPACE and connected:
                        worker.submit("send_only", {"line": "STOP"})
                        status = "Stop sent"
                    elif event.key == pygame.K_u and connected and pending_request is None:
                        worker.submit("request", {"line": "READ_ULTRASONIC"})
                        pending_request = "ultrasonic"

        if state == "drive" and connected and joystick is not None:
            if now - last_drive_send > 0.035:
                pygame.event.pump()
                forward = -joystick.get_axis(1)
                turn = joystick.get_axis(0)

                deadzone = 0.12
                if abs(forward) < deadzone:
                    forward = 0.0
                if abs(turn) < deadzone:
                    turn = 0.0

                left, right = tank_mix(forward, turn)
                left_cmd = scale_motor(left)
                right_cmd = scale_motor(right)

                worker.submit("send_only", {"line": f"DRIVE {left_cmd} {right_cmd}"})
                last_drive_send = now

            # No automatic ultrasonic polling during manual drive on Linux.
            # Use U for on-demand reads so sensor requests do not interrupt motion.

        screen.fill(BG)

        draw_text(screen, "Maze Robot BLE Control (Linux)", big_font, WHITE, 30, 20)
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

        heading_names = ["NORTH", "EAST", "SOUTH", "WEST"]

        if connected and connect_info:
            draw_text(screen, f"Device: {connect_info['name']}", small_font, WHITE, 790, 286)
            draw_text(screen, f"Address: {connect_info['address']}", mono_font, GRAY, 790, 316)
            draw_text(screen, f"Mode: {connect_info['mode']}", small_font, GRAY, 790, 346)
            draw_text(screen, f"RX: {connect_info['rx_uuid']}", mono_font, GRAY, 790, 376)
            draw_text(screen, f"TX: {connect_info['tx_uuid']}", mono_font, GRAY, 790, 406)
            draw_text(screen, f"RX props: {connect_info['rx_props']}", small_font, GRAY, 790, 436)
            draw_text(screen, f"TX props: {connect_info['tx_props']}", small_font, GRAY, 790, 466)

        if state == "menu":
            draw_text(screen, "Main Menu", font, BLUE, 30, 210)
            draw_text(screen, "1 - Scan for robot", small_font, WHITE, 60, 265)
            draw_text(screen, "2 / ENTER - Drive Mode", small_font, WHITE, 60, 295)
            draw_text(screen, "3 - Send maze settings", small_font, WHITE, 60, 325)
            draw_text(screen, "4 - Start maze", small_font, WHITE, 60, 355)
            draw_text(screen, "5 - Stop maze", small_font, WHITE, 60, 385)
            draw_text(screen, "6 - Read ultrasonic", small_font, WHITE, 60, 415)
            draw_text(screen, "P - Ping robot", small_font, WHITE, 60, 445)
            draw_text(screen, "D - Disconnect", small_font, WHITE, 60, 475)
            draw_text(screen, "ESC - Quit", small_font, WHITE, 60, 505)

            draw_text(screen, f"Front block: {maze_front_block} cm   (Q/W)", small_font, CYAN, 60, 560)
            draw_text(screen, f"Side open:   {maze_side_open} cm   (A/S)", small_font, CYAN, 60, 590)
            draw_text(screen, f"Fwd speed:   {maze_fwd_speed}      (Z/X)", small_font, CYAN, 60, 620)
            draw_text(screen, f"Turn speed:  {maze_turn_speed}      (C/V)", small_font, CYAN, 60, 650)
            draw_text(screen, f"Turn 90 ms:  {maze_turn90_ms}      (N/M)", small_font, CYAN, 60, 680)
            draw_text(screen, f"Heading:     {heading_names[maze_heading]}   (H/J)", small_font, CYAN, 60, 710)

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
            draw_text(screen, "Left stick controls forward/back + turning", small_font, WHITE, 60, 280)
            draw_text(screen, "Linux mode streams DRIVE without waiting for ACK", small_font, CYAN, 60, 300)
            draw_text(screen, "SPACE - Stop robot", small_font, WHITE, 60, 340)
            draw_text(screen, "U - Read ultrasonic once", small_font, WHITE, 60, 380)
            draw_text(screen, "D - Disconnect", small_font, WHITE, 60, 420)
            draw_text(screen, "ESC - Return to menu", small_font, WHITE, 60, 460)

            if joystick is not None:
                pygame.event.pump()
                draw_text(screen, f"Axis 0: {joystick.get_axis(0): .2f}", mono_font, WHITE, 60, 540)
                draw_text(screen, f"Axis 1: {joystick.get_axis(1): .2f}", mono_font, WHITE, 60, 570)

        pygame.display.flip()

    if connected:
        worker.submit("disconnect")

    pygame.quit()
    sys.exit()


if __name__ == "__main__":
    main()
