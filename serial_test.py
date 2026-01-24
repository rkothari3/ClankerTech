import serial  


with serial.Serial('/dev/cu.usbserial-0001', 115200, timeout=1) as ser:
    time.sleep(2) # Give the connection time to establish
    print(f"Port opened: {ser.name}")

    # Write a byte string (e.g., 'A') to the port
    ser.write(b'A')
    print("Data 'A' sent")

    # Read a line from the port (up to a newline character)
    line = ser.readline()
    if line:
        # Decode the bytes to a string and strip extra characters
        decoded_line = line.decode('utf-8').rstrip()
        print(f"Received: {decoded_line}")