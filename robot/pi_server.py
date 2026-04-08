import socket
import json
import os
import subprocess
import threading
import time
import signal

from robot_i2c import RobotI2C

HOST = "0.0.0.0"
PORT = 5000

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
ALGORITHM_DIR = os.path.join(BASE_DIR, "algorithms")

WATCHDOG_TIMEOUT_S = 0.5

current_algorithm_process = None
current_algorithm_lock = threading.Lock()

last_drive_time = 0.0
last_drive_lock = threading.Lock()

robot = RobotI2C()


def send_json(conn, data):
    conn.sendall((json.dumps(data) + "\n").encode("utf-8"))


def clamp_motor(value):
    return max(-255, min(255, int(value)))


def update_drive_timestamp():
    global last_drive_time
    with last_drive_lock:
        last_drive_time = time.monotonic()


def get_drive_age():
    with last_drive_lock:
        if last_drive_time == 0.0:
            return None
        return time.monotonic() - last_drive_time


def list_algorithms():
    if not os.path.isdir(ALGORITHM_DIR):
        return []

    files = []
    for name in os.listdir(ALGORITHM_DIR):
        full_path = os.path.join(ALGORITHM_DIR, name)

        if (
            os.path.isfile(full_path)
            and name.endswith(".py")
            and not name.startswith("_")
        ):
            files.append(name)

    files.sort()
    return files


def stop_current_algorithm():
    global current_algorithm_process

    with current_algorithm_lock:
        if current_algorithm_process is not None:
            if current_algorithm_process.poll() is None:
                current_algorithm_process.terminate()
                try:
                    current_algorithm_process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    current_algorithm_process.kill()
                    current_algorithm_process.wait()

            current_algorithm_process = None


def get_algorithm_status():
    with current_algorithm_lock:
        if current_algorithm_process is None:
            return {
                "running": False,
                "name": None,
                "pid": None,
                "returncode": None,
            }

        returncode = current_algorithm_process.poll()
        if returncode is None:
            return {
                "running": True,
                "name": getattr(current_algorithm_process, "_algorithm_name", None),
                "pid": current_algorithm_process.pid,
                "returncode": None,
            }

        name = getattr(current_algorithm_process, "_algorithm_name", None)
        pid = current_algorithm_process.pid
        current_algorithm_process = None  # noqa: F841

        return {
            "running": False,
            "name": name,
            "pid": pid,
            "returncode": returncode,
        }


def run_algorithm(name):
    global current_algorithm_process

    allowed = list_algorithms()
    if name not in allowed:
        return False, "algorithm_not_found"

    stop_current_algorithm()
    robot.stop()

    full_path = os.path.join(ALGORITHM_DIR, name)

    env = os.environ.copy()
    env["PYTHONPATH"] = BASE_DIR + os.pathsep + env.get("PYTHONPATH", "")

    with current_algorithm_lock:
        proc = subprocess.Popen(
            ["python3", full_path],
            cwd=BASE_DIR,
            env=env,
        )
        proc._algorithm_name = name
        current_algorithm_process = proc

    return True, "algorithm_started"


def watchdog_loop():
    while True:
        time.sleep(0.05)

        algo_running = False
        with current_algorithm_lock:
            if current_algorithm_process is not None:
                algo_running = current_algorithm_process.poll() is None

        if algo_running:
            continue

        age = get_drive_age()
        if age is not None and age > WATCHDOG_TIMEOUT_S:
            try:
                robot.stop()
            except Exception as e:
                print(f"[WATCHDOG] Failed to stop robot: {e}")


def handle_message(msg):
    msg_type = msg.get("type")

    if msg_type == "ping":
        return {"status": "ok", "message": "pong"}

    elif msg_type == "drive":
        stop_current_algorithm()

        left = clamp_motor(msg.get("left", 0))
        right = clamp_motor(msg.get("right", 0))

        robot.set_motors(left, right)
        update_drive_timestamp()

        return {"status": "ok", "left": left, "right": right}

    elif msg_type == "stop":
        stop_current_algorithm()
        robot.stop()
        return {"status": "ok"}

    elif msg_type == "list_algorithms":
        return {"status": "ok", "algorithms": list_algorithms()}

    elif msg_type == "run_algorithm":
        name = msg.get("name", "")
        ok, reason = run_algorithm(name)
        if ok:
            return {"status": "ok", "message": reason}
        return {"status": "error", "reason": reason}

    elif msg_type == "stop_algorithm":
        stop_current_algorithm()
        robot.stop()
        return {"status": "ok"}

    elif msg_type == "algorithm_status":
        return {"status": "ok", "algorithm": get_algorithm_status()}

    elif msg_type == "read_ultrasonic":
        distances = robot.scan_distances()
        return {"status": "ok", "distances": distances}

    else:
        return {"status": "error", "reason": "unknown_command"}


def cleanup():
    print("Cleaning up...")
    try:
        stop_current_algorithm()
    except Exception as e:
        print(f"Failed stopping algorithm: {e}")

    try:
        robot.stop()
    except Exception as e:
        print(f"Failed stopping robot: {e}")

    try:
        robot.close()
    except Exception as e:
        print(f"Failed closing I2C: {e}")


def run_server():
    watchdog_thread = threading.Thread(target=watchdog_loop, daemon=True)
    watchdog_thread.start()

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((HOST, PORT))
        server.listen(1)

        print(f"Listening on {HOST}:{PORT}")
        print(f"Algorithm directory: {ALGORITHM_DIR}")

        while True:
            conn, addr = server.accept()
            print(f"Client connected: {addr}")

            with conn:
                file = conn.makefile("r")
                try:
                    for line in file:
                        line = line.strip()
                        if not line:
                            continue

                        try:
                            msg = json.loads(line)
                            response = handle_message(msg)
                            send_json(conn, response)
                        except json.JSONDecodeError:
                            send_json(conn, {
                                "status": "error",
                                "reason": "invalid_json"
                            })
                        except Exception as e:
                            print(f"Error handling message: {e}")
                            send_json(conn, {
                                "status": "error",
                                "reason": str(e)
                            })
                except Exception as e:
                    print(f"Connection error: {e}")

            print("Client disconnected")
            try:
                robot.stop()
            except Exception as e:
                print(f"Failed to stop robot on disconnect: {e}")


if __name__ == "__main__":
    try:
        run_server()
    except KeyboardInterrupt:
        print("\nShutting down from keyboard interrupt")
    finally:
        cleanup()