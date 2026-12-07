# kira_alert.py  (Windows)
# pip install pymavlink pycaw comtypes
import argparse, ctypes, os, threading, time
import winsound
from pymavlink import mavutil

# ======================= SETTINGS: edit here =======================
HOST = "0.0.0.0"            # listen on all network interfaces
PORT = 14560                # UDP port the MAVLink packets arrive on
LOW_BATTERY_PERCENT = 20    # battery % that triggers the low-battery sound
LOWBAT_ONLY_WHEN_ARMED = False   # ignore battery readings while disarmed (boot, USB power)
SET_VOLUME_PERCENT = 100    # volume to set on allowed output devices; None = never touch volume
KEEP_VOLUME = True          # re-check/re-apply every 5 s (follows device changes)
VOLUME_ALLOWED_NAMES = ["speaker", "altoparlanti"]       # device name must contain one of these (case-insensitive)
VOLUME_BLOCKED_NAMES = ["headphone", "headset", "hands-free", "bluetooth", "earbuds", "airpods"]
SOUND_DIR = os.path.dirname(os.path.abspath(__file__))   # wav files live next to this script
SOUNDS = {                  # event -> wav file (missing files are skipped)
    "arm":      "kocchi-wo-miro.wav",
    "disarm":   "disarm.wav",
    "lowbat":   "S-H-I-T.wav",
    "failsafe": "failsafe.wav",
}
# ===================================================================

mav = mavutil.mavlink
IGNORE_TYPES = {mav.MAV_TYPE_GCS, mav.MAV_TYPE_ONBOARD_CONTROLLER}

armed = None                # None = no heartbeat seen yet
lowbat_fired = False
battery_ok_seen = False     # monitoring starts only after a healthy reading
last_failsafe = 0.0
DEBUG = False


last_report = None


def device_name(AudioUtilities, dev):
    try:
        if getattr(dev, "FriendlyName", None):
            return dev.FriendlyName
        dev_id = dev.GetId()
        for d in AudioUtilities.GetAllDevices():
            if d.id == dev_id:
                return d.FriendlyName or ""
    except Exception:
        pass
    return ""


def adjust_volume():
    """Set the volume only on allowed output devices. Safe to call from any thread."""
    global last_report
    if SET_VOLUME_PERCENT is None:
        return
    cm = None
    try:
        import comtypes
        cm = comtypes
        comtypes.CoInitialize()          # COM must be initialised in each thread
        from comtypes import CLSCTX_ALL
        from pycaw.pycaw import AudioUtilities, IAudioEndpointVolume
        dev = AudioUtilities.GetSpeakers()
        name = device_name(AudioUtilities, dev)
        low = name.lower()
        allowed = (any(a in low for a in VOLUME_ALLOWED_NAMES)
                   and not any(b in low for b in VOLUME_BLOCKED_NAMES))
        if allowed:
            vol = getattr(dev, "EndpointVolume", None)
            if vol is None:              # older pycaw versions
                iface = dev.Activate(IAudioEndpointVolume._iid_, CLSCTX_ALL, None)
                vol = ctypes.cast(iface, ctypes.POINTER(IAudioEndpointVolume))
            level = max(0, min(100, SET_VOLUME_PERCENT)) / 100
            vol.SetMute(0, None)
            vol.SetMasterVolumeLevelScalar(level, None)
        if allowed:
            result = f"volume set to {SET_VOLUME_PERCENT}%"
        elif any(b in low for b in VOLUME_BLOCKED_NAMES):
            result = "volume left untouched (name matches VOLUME_BLOCKED_NAMES)"
        else:
            result = ("volume left untouched (to boost this device, add part of its name "
                      "to VOLUME_ALLOWED_NAMES)")
        report = f"audio device: '{name or 'unknown'}' -> {result}"
        if report != last_report:
            print(report)
            last_report = report
    except Exception as e:
        print("could not check/set volume:", e)
    finally:
        if cm is not None:
            try:
                cm.CoUninitialize()
            except Exception:
                pass


def volume_keeper():
    while True:
        time.sleep(5)
        adjust_volume()


def play(event):
    name = SOUNDS.get(event)
    path = os.path.join(SOUND_DIR, name) if name else None
    if path and os.path.exists(path):
        winsound.PlaySound(path, winsound.SND_FILENAME | winsound.SND_ASYNC)
        print(f"{time.strftime('%H:%M:%S')}  {event}")
    else:
        print(f"{time.strftime('%H:%M:%S')}  {event} (no sound file)")


def set_armed(now, from_text=False):
    global armed
    if armed is None:
        if not from_text:
            armed = now              # first heartbeat: just learn the state
            return
        armed = not now              # status text arrived first: treat as a change
    if now == armed:
        return
    armed = now
    play("arm" if now else "disarm")


def main():
    global lowbat_fired, last_failsafe, DEBUG, battery_ok_seen
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=HOST)
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--lowbat", type=int, default=LOW_BATTERY_PERCENT)
    ap.add_argument("--test", action="store_true", help="play each sound once and exit")
    ap.add_argument("--debug", action="store_true", help="print every message received")
    args = ap.parse_args()
    DEBUG = args.debug

    adjust_volume()
    for name, f in SOUNDS.items():
        if not os.path.exists(os.path.join(SOUND_DIR, f)):
            print(f"note: {f} not found, '{name}' will be silent")

    if args.test:
        for name in SOUNDS:
            play(name)
            time.sleep(3)
        return

    if SET_VOLUME_PERCENT is not None and KEEP_VOLUME:
        threading.Thread(target=volume_keeper, daemon=True).start()

    link = mavutil.mavlink_connection(f"udpin:{args.host}:{args.port}")
    print(f"listening on {args.host}:{args.port}  (Ctrl+C to stop)")

    try:
        while True:
            msg = link.recv_match(type=["HEARTBEAT", "STATUSTEXT", "SYS_STATUS"], blocking=True)
            if msg is None:
                continue
            t = msg.get_type()
            if DEBUG:
                if t == "SYS_STATUS":
                    print(f"rx SYS_STATUS battery={msg.battery_remaining}% {msg.voltage_battery} mV")
                else:
                    print("rx", t, getattr(msg, "text", ""))

            if t == "HEARTBEAT":
                if msg.type in IGNORE_TYPES or msg.autopilot == mav.MAV_AUTOPILOT_INVALID:
                    continue
                set_armed(bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED))

            elif t == "STATUSTEXT":
                text = msg.text if isinstance(msg.text, str) else msg.text.decode(errors="ignore")
                text = text.lower()
                if "disarmed" in text:               # check first: contains "armed"
                    set_armed(False, from_text=True)
                elif "armed by" in text:
                    set_armed(True, from_text=True)
                elif "failsafe" in text and time.time() - last_failsafe > 10:
                    last_failsafe = time.time()
                    play("failsafe")

            elif t == "SYS_STATUS":
                rem = msg.battery_remaining          # percent, -1 if unknown
                # 0 mV / 65535 mV mean "no voltage measurement" (e.g. powered from USB)
                if rem < 0 or msg.voltage_battery in (0, 65535):
                    continue
                if rem > args.lowbat:
                    battery_ok_seen = True           # a healthy reading: monitoring is now on
                if rem > args.lowbat + 5:
                    lowbat_fired = False
                elif (rem <= args.lowbat and battery_ok_seen and not lowbat_fired
                      and (armed or not LOWBAT_ONLY_WHEN_ARMED)):
                    lowbat_fired = True
                    play("lowbat")
    except KeyboardInterrupt:
        print("\nstopped")


main()
