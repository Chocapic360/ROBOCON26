import pygame
import socket
import json
import sys
import time

PI_IP = "192.168.1.212"
PI_PORT = 5000

SCREEN_W = 1000
SCREEN_H = 650
FPS = 30

BG = (18, 18, 18)
WHITE = (235, 235, 235)
GRAY = (140, 140, 140)
GREEN = (70, 200, 110)
RED = (220, 80, 80)
BLUE = (90, 150, 230)
YELLOW = (230, 220, 90)
CYAN = (90, 220, 220)


class PiClient:
    def __init__(self):
        self.sock = None
        self.file_r = None
        self.file_w = None
        self.connected = False

    def connect(self, host, port):
        self.disconnect()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.settimeout(5)
        self.sock.connect((host, port))
        self.sock.settimeout(None)
        self.file_r = self.sock.makefile("r")
        self.file_w = self.sock.makefile("w")
        self.connected = True

    def disconnect(self):
        try:
            if self.file_r:
                self.file_r.close()
        except Exception:
            pass

        try:
            if self.file_w:
                self.file_w.close()
        except Exception:
            pass

        try:
            if self.sock:
                self.sock.close()
        except Exception:
            pass

        self.sock = None
        self.file_r = None
        self.file_w = None
        self.connected = False

    def send(self, data):
        if not self.connected:
            raise RuntimeError("Not connected")
        self.file_w.write(json.dumps(data) + "\n")
        self.file_w.flush()

    def recv(self):
        if not self.connected:
            raise RuntimeError("Not connected")
        line = self.file_r.readline()
        if not line:
            self.disconnect()
            raise RuntimeError("Disconnected")
        return json.loads(line)

    def request(self, data):
        self.send(data)
        return self.recv()


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def draw_text(screen, text, font, color, x, y):
    surf = font.render(text, True, color)
    screen.blit(surf, (x, y))


def tank_mix(forward, turn):
    left = forward + turn
    right = forward - turn
    left = clamp(left, -1.0, 1.0)
    right = clamp(right, -1.0, 1.0)
    return left, right


def scale_motor(v):
    return int(v * 255)


def try_request(client, payload):
    try:
        return client.request(payload), None
    except Exception as e:
        client.disconnect()
        return None, str(e)


def main():
    pygame.init()
    pygame.joystick.init()

    screen = pygame.display.set_mode((SCREEN_W, SCREEN_H))
    pygame.display.set_caption("Maze Robot Control")
    clock = pygame.time.Clock()

    font = pygame.font.SysFont(None, 38)
    small_font = pygame.font.SysFont(None, 28)
    big_font = pygame.font.SysFont(None, 56)
    mono_font = pygame.font.SysFont("monospace", 28)

    joystick = None
    if pygame.joystick.get_count() > 0:
        joystick = pygame.joystick.Joystick(0)
        joystick.init()

    client = PiClient()

    state = "menu"  # menu, drive, algorithms, algorithm_running
    status = "Not connected"
    algorithms = []
    selected_algorithm = 0
    current_algorithm_name = None
    current_algorithm_info = None

    last_drive_send = 0.0
    last_status_poll = 0.0
    last_ultrasonic_poll = 0.0

    ultrasonic = {"left": "--", "center": "--", "right": "--"}

    running = True
    while running:
        clock.tick(FPS)
        now = time.time()

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

            elif event.type == pygame.KEYDOWN:
                # global keys
                if event.key == pygame.K_ESCAPE:
                    if state == "menu":
                        running = False
                    elif state == "drive":
                        if client.connected:
                            _, err = try_request(client, {"type": "stop"})
                            if err:
                                status = f"Stop failed: {err}"
                            else:
                                status = "Robot stopped"
                        state = "menu"
                    else:
                        state = "menu"

                elif event.key == pygame.K_d:
                    if client.connected:
                        client.disconnect()
                        state = "menu"
                        status = "Disconnected from Pi"

                # menu
                elif state == "menu":
                    if event.key == pygame.K_1:
                        try:
                            client.connect(PI_IP, PI_PORT)
                            resp = client.request({"type": "ping"})
                            status = f"Connected: {resp.get('message', 'ok')}"
                        except Exception as e:
                            client.disconnect()
                            status = f"Connect failed: {e}"

                    elif event.key == pygame.K_2:
                        if client.connected:
                            state = "drive"
                            status = "Drive mode active"

                    elif event.key == pygame.K_3:
                        if client.connected:
                            resp, err = try_request(client, {"type": "list_algorithms"})
                            if err:
                                status = f"List failed: {err}"
                                state = "menu"
                            else:
                                algorithms = resp.get("algorithms", [])
                                selected_algorithm = 0
                                state = "algorithms"
                                status = f"Loaded {len(algorithms)} algorithms"

                    elif event.key == pygame.K_4:
                        if client.connected:
                            resp, err = try_request(client, {"type": "read_ultrasonic"})
                            if err:
                                status = f"Sensor read failed: {err}"
                            else:
                                ultrasonic = resp.get("distances", ultrasonic)
                                status = "Ultrasonic updated"

                # drive
                elif state == "drive":
                    if event.key == pygame.K_SPACE:
                        resp, err = try_request(client, {"type": "stop"})
                        if err:
                            status = f"Stop failed: {err}"
                            state = "menu"
                        else:
                            status = "Robot stopped"

                    elif event.key == pygame.K_u:
                        resp, err = try_request(client, {"type": "read_ultrasonic"})
                        if err:
                            status = f"Sensor read failed: {err}"
                            state = "menu"
                        else:
                            ultrasonic = resp.get("distances", ultrasonic)
                            status = "Ultrasonic updated"

                # algorithms list
                elif state == "algorithms":
                    if event.key == pygame.K_UP and algorithms:
                        selected_algorithm = (selected_algorithm - 1) % len(algorithms)

                    elif event.key == pygame.K_DOWN and algorithms:
                        selected_algorithm = (selected_algorithm + 1) % len(algorithms)

                    elif event.key == pygame.K_l:
                        resp, err = try_request(client, {"type": "list_algorithms"})
                        if err:
                            status = f"Refresh failed: {err}"
                            state = "menu"
                        else:
                            algorithms = resp.get("algorithms", [])
                            selected_algorithm = 0
                            status = f"Loaded {len(algorithms)} algorithms"

                    elif event.key == pygame.K_r and algorithms:
                        name = algorithms[selected_algorithm]
                        resp, err = try_request(client, {
                            "type": "run_algorithm",
                            "name": name
                        })
                        if err:
                            status = f"Run failed: {err}"
                            state = "menu"
                        else:
                            if resp.get("status") == "ok":
                                current_algorithm_name = name
                                current_algorithm_info = {
                                    "running": True,
                                    "name": name,
                                    "pid": None,
                                    "returncode": None,
                                }
                                state = "algorithm_running"
                                status = f"Started {name}"
                            else:
                                status = f"Run error: {resp.get('reason', 'unknown')}"

                    elif event.key == pygame.K_u:
                        resp, err = try_request(client, {"type": "read_ultrasonic"})
                        if err:
                            status = f"Sensor read failed: {err}"
                            state = "menu"
                        else:
                            ultrasonic = resp.get("distances", ultrasonic)
                            status = "Ultrasonic updated"

                # algorithm running
                elif state == "algorithm_running":
                    if event.key == pygame.K_s:
                        resp, err = try_request(client, {"type": "stop_algorithm"})
                        if err:
                            status = f"Stop algorithm failed: {err}"
                            state = "menu"
                        else:
                            status = "Algorithm stopped"
                            current_algorithm_info = {
                                "running": False,
                                "name": current_algorithm_name,
                                "pid": None,
                                "returncode": None,
                            }

                    elif event.key == pygame.K_p:
                        resp, err = try_request(client, {"type": "algorithm_status"})
                        if err:
                            status = f"Status poll failed: {err}"
                            state = "menu"
                        else:
                            current_algorithm_info = resp.get("algorithm", {})
                            if not current_algorithm_info.get("running", False):
                                status = "Algorithm finished"
                            else:
                                status = "Algorithm still running"

                    elif event.key == pygame.K_u:
                        resp, err = try_request(client, {"type": "read_ultrasonic"})
                        if err:
                            status = f"Sensor read failed: {err}"
                            state = "menu"
                        else:
                            ultrasonic = resp.get("distances", ultrasonic)
                            status = "Ultrasonic updated"

        # background polling while in algorithm running screen
        if state == "algorithm_running" and client.connected:
            if now - last_status_poll > 0.5:
                resp, err = try_request(client, {"type": "algorithm_status"})
                if err:
                    status = f"Status poll failed: {err}"
                    state = "menu"
                else:
                    current_algorithm_info = resp.get("algorithm", {})
                    if current_algorithm_info.get("name"):
                        current_algorithm_name = current_algorithm_info.get("name")
                    if not current_algorithm_info.get("running", False):
                        rc = current_algorithm_info.get("returncode")
                        status = f"Algorithm finished, return code {rc}"
                last_status_poll = now

        # optional periodic ultrasonic polling outside drive
        if state in ("menu", "algorithms", "algorithm_running") and client.connected:
            if now - last_ultrasonic_poll > 1.0:
                resp, err = try_request(client, {"type": "read_ultrasonic"})
                if not err and resp.get("status") == "ok":
                    ultrasonic = resp.get("distances", ultrasonic)
                last_ultrasonic_poll = now

        # drive mode control loop
        if state == "drive" and client.connected and joystick is not None:
            if now - last_drive_send > 0.05:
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

                resp, err = try_request(client, {
                    "type": "drive",
                    "left": left_cmd,
                    "right": right_cmd
                })

                if err:
                    status = f"Drive error: {err}"
                    state = "menu"
                else:
                    status = f"Drive L={left_cmd} R={right_cmd}"

                last_drive_send = now

            if now - last_ultrasonic_poll > 0.25:
                resp, err = try_request(client, {"type": "read_ultrasonic"})
                if not err and resp.get("status") == "ok":
                    ultrasonic = resp.get("distances", ultrasonic)
                last_ultrasonic_poll = now

        screen.fill(BG)

        draw_text(screen, "Maze Robot Control", big_font, WHITE, 30, 20)
        draw_text(
            screen,
            f"Connection: {'Connected' if client.connected else 'Disconnected'}",
            font,
            GREEN if client.connected else RED,
            30,
            95,
        )
        draw_text(screen, f"Status: {status}", small_font, YELLOW, 30, 140)

        # right panel: sensors
        draw_text(screen, "Ultrasonic", font, CYAN, 700, 95)
        draw_text(screen, f"Left:   {ultrasonic['left']}", mono_font, WHITE, 700, 145)
        draw_text(screen, f"Center: {ultrasonic['center']}", mono_font, WHITE, 700, 180)
        draw_text(screen, f"Right:  {ultrasonic['right']}", mono_font, WHITE, 700, 215)

        if joystick is None:
            draw_text(screen, "Joystick: not detected", small_font, RED, 700, 270)
        else:
            draw_text(screen, f"Joystick: {joystick.get_name()}", small_font, GREEN, 700, 270)

        if state == "menu":
            draw_text(screen, "Main Menu", font, BLUE, 30, 220)
            draw_text(screen, "1 - Connect to Pi", small_font, WHITE, 60, 280)
            draw_text(screen, "2 - Drive Mode", small_font, WHITE, 60, 320)
            draw_text(screen, "3 - Algorithms Menu", small_font, WHITE, 60, 360)
            draw_text(screen, "4 - Read Ultrasonic Once", small_font, WHITE, 60, 400)
            draw_text(screen, "D - Disconnect", small_font, WHITE, 60, 440)
            draw_text(screen, "ESC - Quit", small_font, WHITE, 60, 480)

        elif state == "drive":
            draw_text(screen, "Drive Mode", font, BLUE, 30, 220)
            draw_text(screen, "Left stick controls forward/back + turning", small_font, WHITE, 60, 280)
            draw_text(screen, "SPACE - Stop robot", small_font, WHITE, 60, 320)
            draw_text(screen, "U - Refresh ultrasonic", small_font, WHITE, 60, 360)
            draw_text(screen, "D - Disconnect", small_font, WHITE, 60, 400)
            draw_text(screen, "ESC - Return to menu", small_font, WHITE, 60, 440)

            if joystick is not None:
                pygame.event.pump()
                draw_text(screen, f"Axis 0: {joystick.get_axis(0): .2f}", mono_font, WHITE, 60, 510)
                draw_text(screen, f"Axis 1: {joystick.get_axis(1): .2f}", mono_font, WHITE, 60, 545)

        elif state == "algorithms":
            draw_text(screen, "Algorithms Menu", font, BLUE, 30, 220)
            draw_text(screen, "UP / DOWN - Select", small_font, WHITE, 60, 270)
            draw_text(screen, "R - Run selected algorithm on Pi", small_font, WHITE, 60, 310)
            draw_text(screen, "L - Refresh list", small_font, WHITE, 60, 350)
            draw_text(screen, "U - Refresh ultrasonic", small_font, WHITE, 60, 390)
            draw_text(screen, "D - Disconnect", small_font, WHITE, 60, 430)
            draw_text(screen, "ESC - Back to menu", small_font, WHITE, 60, 470)

            y = 270
            x = 470
            if not algorithms:
                draw_text(screen, "No algorithms found", small_font, RED, x, y)
            else:
                for i, name in enumerate(algorithms):
                    color = GREEN if i == selected_algorithm else WHITE
                    prefix = "> " if i == selected_algorithm else "  "
                    draw_text(screen, prefix + name, small_font, color, x, y + i * 34)

        elif state == "algorithm_running":
            draw_text(screen, "Algorithm Running", font, BLUE, 30, 220)
            draw_text(screen, f"Name: {current_algorithm_name}", small_font, WHITE, 60, 280)

            if current_algorithm_info is None:
                draw_text(screen, "No status available yet", small_font, GRAY, 60, 320)
            else:
                draw_text(
                    screen,
                    f"Running: {current_algorithm_info.get('running')}",
                    small_font,
                    GREEN if current_algorithm_info.get("running") else RED,
                    60,
                    320,
                )
                draw_text(screen, f"PID: {current_algorithm_info.get('pid')}", small_font, WHITE, 60, 355)
                draw_text(
                    screen,
                    f"Return code: {current_algorithm_info.get('returncode')}",
                    small_font,
                    WHITE,
                    60,
                    390,
                )

            draw_text(screen, "P - Poll algorithm status now", small_font, WHITE, 60, 450)
            draw_text(screen, "S - Stop algorithm", small_font, WHITE, 60, 490)
            draw_text(screen, "U - Refresh ultrasonic", small_font, WHITE, 60, 530)
            draw_text(screen, "D - Disconnect", small_font, WHITE, 60, 570)
            draw_text(screen, "ESC - Back to menu", small_font, WHITE, 60, 610)

        pygame.display.flip()

    try:
        if client.connected:
            try_request(client, {"type": "stop"})
    except Exception:
        pass

    client.disconnect()
    pygame.quit()
    sys.exit()


if __name__ == "__main__":
    main()