import subprocess
import time
from gpiozero import InputDevice

# --- CONFIGURATION ---
# Index 0 (GPIO 4)  -> Right
# Index 1 (GPIO 17) -> Down
# Index 2 (GPIO 27) -> Select
# Index 3 (GPIO 22) -> Up
# Index 4 (GPIO 5)  -> Left

pins = [
    InputDevice(4, pull_up=False),
    InputDevice(17, pull_up=False),
    InputDevice(27, pull_up=False),
    InputDevice(22, pull_up=False),
    InputDevice(5, pull_up=False)
]


def execute_action(command_type, command_val):
    try:
        # We target surf specifically
        cmd = f"xdotool search --onlyvisible --class surf windowactivate --sync {command_type} {command_val}"
        subprocess.call(cmd, shell=True)
        print(f"Executed: {command_val}")
    except Exception as e:
        print(f"Error: {e}")


print("Joystick Strict Controller Running...")
print("Logic: One Press -> One Action -> Wait for Release")

try:
    while True:
        # Read all pins: [Right, Down, Select, Up, Left]
        values = [pin.value for pin in pins]

        action_taken = False

        # --- CHECK INPUTS ---

        # Priority: Up/Down first (Vertical menus), then Left/Right

        # UP (Index 3)
        if values[3] == 1:
            execute_action("key", "Up")
            action_taken = True

        # DOWN (Index 1)
        elif values[1] == 1:
            execute_action("key", "Down")
            action_taken = True

        # LEFT (Index 4)
        elif values[4] == 1:
            execute_action("key", "Left")
            action_taken = True

        # RIGHT (Index 0)
        elif values[0] == 1:
            execute_action("key", "Right")
            action_taken = True

        # SELECT (Index 2)
        elif values[2] == 1:
            execute_action("key", "Return")
            action_taken = True

        # --- THE FIX: WAIT FOR RELEASE ---
        if action_taken:
            # We stay in this loop forever until the user lets go of the stick
            # This prevents double-jumping completely.
            print("Waiting for release...")
            while True:
                # Read pins again
                current_values = [pin.value for pin in pins]

                # If sum is 0, it means all pins are Low (Neutral/Released)
                if sum(current_values) == 0:
                    break  # User let go, exit the wait loop

                time.sleep(0.05)  # Check 20 times a second

            print("Released. Ready.")
            # Optional: Tiny debounce after release to handle spring wobble
            time.sleep(0.05)

        time.sleep(0.01)

except KeyboardInterrupt:
    print("\nExiting...")