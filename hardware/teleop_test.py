
#!/usr/bin/env python3
"""
CartMate Keyboard Teleoperation & Motor Test

W : Forward
S : Backward
A : Turn Left
D : Turn Right
SPACE / X : Emergency Stop
Q : Quit

Safety:
- Movement commands are sent only when a keypress is detected.
- No background movement-command refresh.
- Arduino watchdog stops motors when commands expire.
- SPACE/X sends an immediate stop command.
"""

import os
import sys
import select
import termios
import tty
import time

# ---------------------------------------------------------
# PROJECT PATH
# ---------------------------------------------------------

project_root = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..")
)

if project_root not in sys.path:
    sys.path.insert(0, project_root)

from hardware.arduino_bridge import ArduinoBridge


# ---------------------------------------------------------
# CONFIGURATION
# ---------------------------------------------------------

BAUDRATE = 115200


# ---------------------------------------------------------
# MAIN
# ---------------------------------------------------------

def main():

    port = sys.argv[1] if len(sys.argv) > 1 else None

    bridge = ArduinoBridge(
        port=port,
        baudrate=BAUDRATE
    )

    if not bridge.connect():

        print("ERROR: Could not connect to Arduino.")
        print("Check USB cable and serial port.")

        return

    print("\n" + "=" * 55)
    print("      CARTMATE KEYBOARD TELEOPERATION")
    print("=" * 55)

    print("""
    W : Forward
    S : Backward
    A : Turn Left
    D : Turn Right

    SPACE / X : Emergency Stop

    Q : Quit

    NOTE:
    Movement commands are sent on keypress.
    Holding a key may generate repeated commands
    depending on your terminal keyboard-repeat settings.

    Arduino watchdog timeout: 1.5 seconds.
    If commands stop arriving, motors should stop.
    """)

    print("=" * 55)

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)

    command_map = {
        "w": "MOVE_FORWARD",
        "s": "MOVE_BACKWARD",
        "a": "TURN_LEFT",
        "d": "TURN_RIGHT",
    }

    try:

        tty.setraw(fd)

        while True:

            # Wait for keyboard input.
            ready, _, _ = select.select(
                [sys.stdin],
                [],
                [],
                0.05
            )

            if not ready:
                continue

            key = sys.stdin.read(1).lower()

            # -------------------------------------------------
            # QUIT
            # -------------------------------------------------

            if key == "q":

                print("\nExiting...")

                bridge.send_command("EMERGENCY_STOP")

                break

            # -------------------------------------------------
            # STOP
            # -------------------------------------------------

            elif key == " " or key == "x":

                response = bridge.send_command(
                    "EMERGENCY_STOP"
                )

                print(
                    "\r[STOP] Motors stopped.                    ",
                    flush=True
                )

            # -------------------------------------------------
            # MOVEMENT
            # -------------------------------------------------

            elif key in command_map:

                command = command_map[key]

                response = bridge.send_command(command)

                messages = {
                    "w": "FORWARD",
                    "s": "BACKWARD",
                    "a": "TURN LEFT",
                    "d": "TURN RIGHT",
                }

                print(
                    f"\r[{messages[key]}] Command sent.       ",
                    flush=True
                )

            # -------------------------------------------------
            # UNSUPPORTED MOTOR TEST COMMANDS
            # -------------------------------------------------

            elif key in ("1", "2", "3", "4"):

                print(
                    "\rMotor test commands are not implemented "
                    "in the current Arduino firmware.       ",
                    flush=True
                )

            # -------------------------------------------------
            # LOOP DELAY
            # -------------------------------------------------

            time.sleep(0.02)

    except KeyboardInterrupt:

        print("\nKeyboard interrupt.")

    finally:

        # Restore normal terminal behavior.
        termios.tcsetattr(
            fd,
            termios.TCSADRAIN,
            old_settings
        )

        # Attempt to stop the motors before disconnecting.
        try:

            bridge.send_command("EMERGENCY_STOP")

        except Exception as e:

            print(f"Emergency stop communication error: {e}")

        try:

            bridge.close()

        except Exception as e:

            print(f"Bridge close error: {e}")

        print("Disconnected.")


if __name__ == "__main__":
    main()
