import sys
import time

try:
    # Ensure we're using pyserial, not the similarly named "serial" package
    from serial import Serial, SerialException  # type: ignore
except ImportError as exc:
    sys.exit(
        "pyserial is required. Install it with `pip install pyserial` (or "
        "`sudo apt install python3-serial` on Raspberry Pi). "
        "If you have the wrong `serial` package installed, remove it with "
        "`pip uninstall serial` first."
    )

# --- CONFIGURATION ---
# Try /dev/ttyACM0 first (standard for Uno/Mega)
# If that fails, try /dev/ttyUSB0 (standard for clones/Nano)
SERIAL_PORT = '/dev/ttyACM0' 
BAUD_RATE = 9600

def setup_serial():
    try:
        ser = Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        # Allow time for Arduino to reset after connection
        print(f"Connected to {SERIAL_PORT}. Waiting for Arduino boot...")
        time.sleep(2) 
        
        # Clear any startup garbage data
        ser.reset_input_buffer()
        print("Ready! Type your G-Code (e.g., 'G1 F10') or 'exit' to quit.")
        return ser
    except SerialException:
        print(f"Error: Could not open {SERIAL_PORT}.")
        print("Try changing the code to use '/dev/ttyUSB0'")
        sys.exit(1)

def listen_for_response(ser):
    """
    Reads lines from Arduino until the buffer is empty.
    The Arduino code sends "Done." at the end of a move, 
    so we can use that to know when to stop waiting if we wanted,
    but checking in_waiting is safer for general monitoring.
    """
    time.sleep(0.1) # Give Arduino a moment to process and reply
    while ser.in_waiting > 0:
        try:
            line = ser.readline().decode('utf-8').strip()
            if line:
                print(f"[Arduino]: {line}")
        except UnicodeDecodeError:
            # Sometimes startup garbage causes decode errors, just ignore
            pass

def main():
    arduino = setup_serial()

    while True:
        try:
            # 1. Get User Input
            user_command = input("You > ")

            if user_command.lower() in ['exit', 'quit']:
                print("Closing connection.")
                break
            
            if not user_command.strip():
                continue # Ignore empty enters

            # 2. Send to Arduino (Must add \n for your code to recognize it)
            arduino.write((user_command + "\n").encode('utf-8'))

            # 3. Read Arduino Response
            # We loop briefly to catch the immediate acknowledgement
            # Your Arduino prints "Cmd: ..." immediately, then "Done." later.
            
            # Simple read loop (blocks briefly to catch immediate response)
            start_time = time.time()
            while (time.time() - start_time) < 0.5: 
                listen_for_response(arduino)

        except KeyboardInterrupt:
            print("\nExiting...")
            break
        except Exception as e:
            print(f"Error: {e}")
            break

    arduino.close()

if __name__ == "__main__":
    main()
