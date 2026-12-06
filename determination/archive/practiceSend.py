import socket
import numpy as np
import struct

# Send data to FSW
TARGET_IP = "127.0.0.1"
TARGET_PORT = 5005
ADCS_UUID = 1

number_to_send = struct.pack('>I', ADCS_UUID) + np.array([7.1, 7.2, 7.3, 7.4, 7.5, 7.6, 7.7], dtype='>f4').tobytes()
packed = struct.pack('>f', num)
# Create a UDP socket
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# Convert the number to string, then encode to bytes, and send
#message = str(number_to_send).encode("utf-8")
message = number_to_send
sock.sendto(message, (TARGET_IP, TARGET_PORT))

print(f"Sent: {number_to_send}")
sock.close()