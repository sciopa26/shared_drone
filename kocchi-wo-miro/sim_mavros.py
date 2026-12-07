# sim_mavros.py - pretends to be the drone/mavros and sends MAVLink packets over UDP
# pip install pymavlink
import argparse, socket, threading, time
from pymavlink import mavutil

mav = mavutil.mavlink

# ======================= SETTINGS: edit here =======================
HOST = "127.0.0.1"   # where kira_alert.py is running (same laptop = 127.0.0.1)
PORT = 14560         # must match PORT in kira_alert.py
# ===================================================================

class UdpOut:
    """File-like object: pymavlink writes packets here, we send them as UDP."""
    def __init__(self, host, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addr = (host, port)

    def write(self, data):
        self.sock.sendto(data, self.addr)


class Link:
    def __init__(self, host, port):
        self.mav = mav.MAVLink(UdpOut(host, port), srcSystem=1, srcComponent=1)


state = {"armed": False, "battery": 100}
lock = threading.Lock()


def send_heartbeat(conn):
    base = mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
    if state["armed"]:
        base |= mav.MAV_MODE_FLAG_SAFETY_ARMED
    conn.mav.heartbeat_send(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_PX4,
                            base, 0, mav.MAV_STATE_ACTIVE)


def send_sys_status(conn):
    conn.mav.sys_status_send(0, 0, 0, 500, 16000, -1, state["battery"], 0, 0, 0, 0, 0, 0)


def send_text(conn, text):
    conn.mav.statustext_send(mav.MAV_SEVERITY_INFO, text.encode())
    print("sent status text:", text)


def sender(conn):
    """Like a real autopilot: heartbeat + status once per second."""
    while True:
        with lock:
            send_heartbeat(conn)
            send_sys_status(conn)
        time.sleep(1)


HELP = """commands (type then Enter):
  a        arm (status text now, heartbeat flag on the next 1 s tick)
  h        arm by heartbeat only (no status text)
  d        disarm
  b 15     set battery to 15 %
  f        send a failsafe message
  q        quit"""


def auto(conn):
    steps = [
        (3, "disarmed, idling", lambda: None),
        (0, "arming", lambda: (state.update(armed=True), send_text(conn, "Armed by RC"))),
        (4, "flying", lambda: None),
        (0, "battery 15%", lambda: state.update(battery=15)),
        (4, "low battery", lambda: None),
        (0, "failsafe", lambda: send_text(conn, "Failsafe activated")),
        (4, "waiting", lambda: None),
        (0, "disarming", lambda: (state.update(armed=False), send_text(conn, "Disarmed by RC"))),
        (3, "done", lambda: None),
    ]
    for wait, label, fn in steps:
        print("auto:", label)
        with lock:
            fn()
        time.sleep(wait)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=HOST)
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--auto", action="store_true", help="run a demo sequence and exit")
    args = ap.parse_args()

    conn = Link(args.host, args.port)
    threading.Thread(target=sender, args=(conn,), daemon=True).start()
    print(f"sending to {args.host}:{args.port}")

    if args.auto:
        auto(conn)
        return

    print(HELP)
    while True:
        try:
            cmd = input("> ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            break
        if cmd == "q":
            break
        with lock:
            if cmd == "a":
                state["armed"] = True
                send_text(conn, "Armed by RC")
            elif cmd == "h":
                state["armed"] = True
                print("armed flag set, will appear in the next heartbeat")
            elif cmd == "d":
                state["armed"] = False
                send_text(conn, "Disarmed by RC")
            elif cmd.startswith("b"):
                try:
                    state["battery"] = int(cmd[1:].strip())      # works for "b15" and "b 15"
                    print("battery set to", state["battery"], "(sent in the next 1 s tick)")
                except ValueError:
                    print("usage: b 15")
            elif cmd == "f":
                send_text(conn, "Failsafe activated")
            else:
                print(HELP)


main()
