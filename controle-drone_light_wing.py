import time
import threading

import cflib.crtp
from cflib.crazyflie import Crazyflie
from pynput import keyboard

# ================== CONFIG ==================
DRONE_URI = "udp://192.168.43.45"

# Max/min values – tune for your drone
ROLL_MAX = 20.0      # degrees
PITCH_MAX = 20.0     # degrees
YAW_RATE_MAX = 200   # deg/s
THRUST_MIN = 10000   # from your script
THRUST_MAX = 60000

ROLL_STEP = 2.0      # per key press
PITCH_STEP = 2.0
YAW_STEP = 20
THRUST_STEP = 1500

SEND_RATE_HZ = 20    # how often to send setpoints
# ============================================

# Current control state
roll = 0.0
pitch = 0.0
yaw_rate = 0
thrust = THRUST_MIN

running = True
armed = False

cf = Crazyflie(rw_cache=None)


def limit(val, min_v, max_v):
    return max(min(val, max_v), min_v)


def send_loop():
    """Continuously send setpoints to the drone."""
    global roll, pitch, yaw_rate, thrust, running, armed

    dt = 1.0 / SEND_RATE_HZ

    while running:
        if armed:
            cf.commander.send_setpoint(roll, pitch, yaw_rate, thrust)
        else:
            # keep sending zeros before we arm to keep link alive
            cf.commander.send_setpoint(0.0, 0.0, 0, 0)
        time.sleep(dt)

    # On exit: send stop
    cf.commander.send_setpoint(0.0, 0.0, 0, 0)
    time.sleep(0.1)


def on_press(key):
    """Handle key press events."""
    global roll, pitch, yaw_rate, thrust, running, armed

    try:
        k = key.char
    except AttributeError:
        # Special keys (Esc, arrows, etc.)
        if key == keyboard.Key.esc:
            print("[*] ESC pressed, landing and exiting...")
            running = False
        return

    # WASD for horizontal movement
    if k == 'w':
        pitch = limit(pitch + PITCH_STEP, -PITCH_MAX, PITCH_MAX)
        print(f"[W] Forward, pitch={pitch:.1f}")
    elif k == 's':
        pitch = limit(pitch - PITCH_STEP, -PITCH_MAX, PITCH_MAX)
        print(f"[S] Backward, pitch={pitch:.1f}")
    elif k == 'a':
        roll = limit(roll - ROLL_STEP, -ROLL_MAX, ROLL_MAX)
        print(f"[A] Left, roll={roll:.1f}")
    elif k == 'd':
        roll = limit(roll + ROLL_STEP, -ROLL_MAX, ROLL_MAX)
        print(f"[D] Right, roll={roll:.1f}")

    # Q/E for yaw (rotate)
    elif k == 'q':
        yaw_rate = limit(yaw_rate - YAW_STEP, -YAW_RATE_MAX, YAW_RATE_MAX)
        print(f"[Q] Yaw left, yaw_rate={yaw_rate}")
    elif k == 'e':
        yaw_rate = limit(yaw_rate + YAW_STEP, -YAW_RATE_MAX, YAW_RATE_MAX)
        print(f"[E] Yaw right, yaw_rate={yaw_rate}")

    # R/F for up/down (thrust)
    elif k == 'r':
        thrust = limit(thrust + THRUST_STEP, THRUST_MIN, THRUST_MAX)
        armed = True    # start flying once we add thrust
        print(f"[R] Up, thrust={thrust}")
    elif k == 'f':
        thrust = limit(thrust - THRUST_STEP, THRUST_MIN, THRUST_MAX)
        print(f"[F] Down, thrust={thrust}")

    # Space = emergency cut
    elif k == ' ':
        print("[SPACE] EMERGENCY STOP – thrust=0, disarming")
        thrust = 0
        roll = 0.0
        pitch = 0.0
        yaw_rate = 0
        armed = False


def on_release(key):
    # You can implement “return to level” on release if you want,
    # e.g. reset roll/pitch/yaw_rate when WASD/QE keys are released.
    pass


def main():
    global running, armed

    # Initialize CRTP
    print("[*] Initializing CRTP...")
    cflib.crtp.init_drivers()

    print(f"[*] Connecting to drone at {DRONE_URI} ...")
    cf.open_link(DRONE_URI)

    # Send a couple of zero setpoints to arm safety
    print("[*] Sending zero setpoint to unlock safety...")
    for _ in range(10):
        cf.commander.send_setpoint(0.0, 0.0, 0, 0)
        time.sleep(0.05)

    print("[*] Controls:")
    print("    W/S = forward/back")
    print("    A/D = left/right")
    print("    R/F = up/down (thrust)")
    print("    Q/E = yaw left/right")
    print("    SPACE = EMERGENCY STOP")
    print("    ESC = exit\n")

    # Start background sender
    sender_thread = threading.Thread(target=send_loop, daemon=True)
    sender_thread.start()

    # Keyboard listener (blocks until ESC or error)
    with keyboard.Listener(on_press=on_press, on_release=on_release) as listener:
        listener.join()

    # After ESC, land (gently reduce thrust)
    print("[*] Landing...")
    while thrust > THRUST_MIN:
        thrust_step = THRUST_STEP
        new_thrust = thrust - thrust_step
        thrust = new_thrust if new_thrust > THRUST_MIN else THRUST_MIN
        time.sleep(0.1)

    # Stop sending and close link
    running = False
    time.sleep(0.2)
    print("[*] Closing link...")
    cf.close_link()
    print("[*] Done.")


if __name__ == "__main__":
    main()
