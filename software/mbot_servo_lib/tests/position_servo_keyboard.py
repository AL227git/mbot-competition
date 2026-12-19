import time
import os
import sys
import tty
import termios
import select

from mbot_servo_library import (
    initialize_GPIO,
    close_GPIO,
    GPIOPacketHandler
)
from mbot_servo_library.xseries_wrapper import *

# ==============================
# SERVO CONFIGURATION
# ==============================

SERVO_ID = 1
PORT = "/dev/ttyAMA0"

COUNTS_PER_REVOLUTION = 4096
STEP_DEGREES = 15

MIN_POSITION = 0
MAX_POSITION = 4095

STEP_COUNTS = round(
    COUNTS_PER_REVOLUTION * STEP_DEGREES / 360
)

# Movement monitoring
MOVEMENT_TIMEOUT = 5.0
STUCK_TIMEOUT = 1.5
POSITION_TOLERANCE = 20


# ==============================
# KEYBOARD INPUT
# ==============================

def getch():
    """Read keyboard input without waiting for Enter."""

    if os.name == "nt":
        import msvcrt
        if msvcrt.kbhit():
            return msvcrt.getch().decode(errors="ignore")
        return None

    fd = sys.stdin.fileno()

    # Return immediately if no key is waiting
    ready, _, _ = select.select([sys.stdin], [], [], 0)

    if not ready:
        return None

    ch = sys.stdin.read(1)

    if ch == "\x1b":
        # Read arrow-key sequence without blocking
        ready, _, _ = select.select([sys.stdin], [], [], 0.03)

        if ready:
            next_char = sys.stdin.read(1)

            if next_char == "[":
                ready, _, _ = select.select(
                    [sys.stdin], [], [], 0.03
                )

                if ready:
                    direction = sys.stdin.read(1)

                    if direction == "A":
                        return "UP"
                    elif direction == "B":
                        return "DOWN"

        return "ESC"

    return ch.lower()


# ==============================
# MAIN PROGRAM
# ==============================

def main():

    initialize_GPIO()
    portHandler = PortHandler(PORT)
    port_open = False

    try:
        if not portHandler.openPort():
            print("Failed to open servo port")
            return

        port_open = True

        if not portHandler.setBaudRate(BAUDRATE):
            print("Failed to set baud rate")
            return

        packetHandler = GPIOPacketHandler()
        time.sleep(1)

        servo = Servo(
            SERVO_ID,
            portHandler,
            packetHandler
        )

        servo.led_switch(LED_ON)
        servo.disable_torque()
        servo.set_control_mode("position")
        servo.enable_torque()
        servo.set_pos_ctl_speed(100) # 200

        current_position = servo.get_position()

        if current_position is None:
            print("Cannot read servo position")
            return

        print("\n===== SERVO KEYBOARD CONTROL =====")
        print("W / UP ARROW   : Move up 15 degrees")
        print("S / DOWN ARROW : Move down 15 degrees")
        print("Q / ESC        : Exit")
        print("----------------------------------")
        print(f"Starting position: {current_position}")
        print(f"Step size: {STEP_COUNTS} counts")
        print("----------------------------------")

        target_position = current_position
        moving = False

        start_time = 0
        last_progress_time = 0
        last_position = current_position

        while True:

            # --------------------------
            # 1. CHECK KEYBOARD FIRST
            # --------------------------

            key = getch()

            if key in ("q", "ESC"):
                print("\nExit requested")
                break

            if key in ("w", "UP", "s", "DOWN"):

                if key in ("w", "UP"):
                    new_target = target_position + STEP_COUNTS
                else:
                    new_target = target_position - STEP_COUNTS

                if not MIN_POSITION <= new_target <= MAX_POSITION:
                    print("\nPosition limit reached")
                    continue

                target_position = new_target

                servo.set_position(target_position)

                moving = True
                start_time = time.monotonic()
                last_progress_time = start_time
                last_position = current_position

                print(
                    f"\nNew target: {target_position} "
                    f"({STEP_DEGREES} degree step)"
                )

            # --------------------------
            # 2. MONITOR SERVO MOVEMENT
            # --------------------------

            if moving:

                now = time.monotonic()

                # Overall movement timeout
                if now - start_time > MOVEMENT_TIMEOUT:
                    print("\nMovement timed out!")
                    moving = False
                    continue

                measured_position = servo.get_position()

                if measured_position is None:
                    print("\nPosition read failed")
                    moving = False
                    continue

                current_position = measured_position

                print(
                    f"\rCurrent: {current_position} | "
                    f"Target: {target_position}   ",
                    end="",
                    flush=True
                )

                # Check if target reached
                if abs(target_position - current_position) <= POSITION_TOLERANCE:
                    print("\nTarget reached")
                    moving = False
                    continue

                # Check whether servo is making progress
                if abs(current_position - last_position) >= 2:
                    last_position = current_position
                    last_progress_time = now

                elif now - last_progress_time > STUCK_TIMEOUT:
                    print("\nServo appears stuck! Check the mechanism.")
                    moving = False
                    continue

            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\nKeyboard interrupt received")

    finally:

        if port_open:
            portHandler.closePort()

        close_GPIO()

        print("\nServo test closed")


if __name__ == "__main__":
    main()
