import socket
import numpy as np

# Import your AttitudePlotter class here
# from attitude_plotter import AttitudePlotter

HOST = "127.0.0.1"
PORT = 5000

plotter = AttitudePlotter()

with socket.create_connection((HOST, PORT)) as sock:

    file = sock.makefile("r")

    for line in file:
        try:
            q = np.array(
                [float(x) for x in line.strip().split(",")]
            )

            if len(q) == 4:
                plotter.update(q)

        except ValueError:
            print("Invalid quaternion received:", line)