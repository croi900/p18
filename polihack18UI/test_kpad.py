import time
from gpiozero import InputDevice

# --- CONFIGURATION ---
# Using only "Safe" pins (No permanent resistors)
# Pin 7  -> GPIO 4
# Pin 11 -> GPIO 17
# Pin 13 -> GPIO 27
# Pin 15 -> GPIO 22  <-- NEW (Moved from GPIO 2)
# Pin 29 -> GPIO 5   <-- NEW (Moved from GPIO 3)

pins = [
    InputDevice(4, pull_up=False),
    InputDevice(17, pull_up=False),
    InputDevice(27, pull_up=False),
    InputDevice(22, pull_up=False),
    InputDevice(5, pull_up=False)
]

print("Reading Pins: [4, 17, 27, 22, 5]")
print("Format: 11111 (High/Low)")

try:
    while True:
        # Construct binary string
        binary_string = "".join([str(int(pin.value)) for pin in pins])

        print(binary_string)
        time.sleep(0.1)

except KeyboardInterrupt:
    print("\nExiting...")

"""
up 3
right 0
down 1
left 4
select 2
"""