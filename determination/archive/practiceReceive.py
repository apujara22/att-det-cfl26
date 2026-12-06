import socket

LISTEN_IP = "127.0.0.1"
LISTEN_PORT = 5005

# Create and bind the UDP socket
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((LISTEN_IP, LISTEN_PORT))

print(f"Listening on {LISTEN_IP}:{LISTEN_PORT}...")

# Wait for a packet (buffer size 1024 bytes)
data, addr = sock.recvfrom(1024)
data = int(data)

sunZ = data & 0xFFFF
data = data >> 32

sunY = data & 0xFFFF
data = data >> 32

sunX = data & 0xFFFF
data = data >> 32

q4 = data & 0xFFFF
data = data >> 32

q3 = data & 0xFFFF
data = data >> 32

q2 = data & 0xFFFF
data = data >> 32

q1 = data & 0xFFFF

received_number = int(data.decode("utf-8")).to_bytes

print(f"Received data from: {addr}")
print(f"state quaternion: [{q1}, {q2}, {q3}, {q4}]")
print(f"sun vector: [{sunX}, {sunY}, {sunZ}]\n")
sock.close()