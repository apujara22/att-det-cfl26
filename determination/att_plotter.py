import numpy as np
import matplotlib
matplotlib.use("QtAgg")

import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from ahrs import DCM
from ahrs import Quaternion


class AttitudePlotter:

    def __init__(self):
        print(matplotlib.get_backend())
        
        plt.ion()

        self.fig = plt.figure(figsize=(8, 8))
        self.ax = self.fig.add_subplot(111, projection="3d")

        self.ax.set_xlim([-1, 1])
        self.ax.set_ylim([-1, 1])
        self.ax.set_zlim([-1, 1])
        self.ax.set_box_aspect([1, 1, 1])

        self.ax.set_xlabel("North")
        self.ax.set_ylabel("East")
        self.ax.set_zlabel("Down")
        self.ax.set_title("Estimated Spacecraft Attitude")

        # Cube vertices in body frame
        self.vertices = np.array([
            [-0.3, -0.3, -0.3],
            [ 0.3, -0.3, -0.3],
            [ 0.3,  0.3, -0.3],
            [-0.3,  0.3, -0.3],
            [-0.3, -0.3,  0.3],
            [ 0.3, -0.3,  0.3],
            [ 0.3,  0.3,  0.3],
            [-0.3,  0.3,  0.3]
        ])

        self.faces = [
            [0, 1, 2, 3],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [2, 3, 7, 6],
            [0, 3, 7, 4],
            [1, 2, 6, 5]
        ]

        self.cube = Poly3DCollection(
            self.vertices[self.faces],
            alpha=0.35,
            edgecolor="black"
        )
        self.ax.add_collection3d(self.cube)

        # Body axes: X = red, Y = green, Z = blue
        self.body_axes = [
            self.ax.plot([], [], [], color="red", linewidth=3)[0],
            self.ax.plot([], [], [], color="green", linewidth=3)[0],
            self.ax.plot([], [], [], color="blue", linewidth=3)[0]
        ]

        # Fixed NED reference axes
        self.ax.quiver(0, 0, 0, 0.8, 0, 0, color="gray")
        self.ax.quiver(0, 0, 0, 0, 0.8, 0, color="gray")
        self.ax.quiver(0, 0, 0, 0, 0, 0.8, color="gray")

        plt.show(block=False)

    def update(self, q):

        # Normalize quaternion
        q = np.asarray(q, dtype=float)
        q = q / np.linalg.norm(q)

        # Convert quaternion [w, x, y, z] to DCM
        q = Quaternion(q)
        R = q.to_DCM()

        # Rotate cube vertices into inertial frame
        rotated_vertices = (R @ self.vertices.T).T

        self.cube.set_verts([
            rotated_vertices[face] for face in self.faces
        ])

        # Rotate body-frame unit vectors
        body_basis = np.eye(3)
        rotated_axes = (R @ body_basis.T).T

        for i, axis in enumerate(rotated_axes):
            self.body_axes[i].set_data_3d(
                [0, axis[0]],
                [0, axis[1]],
                [0, axis[2]]
            )

        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()
        plt.pause(0.001)