"""EKF-SLAM: Simultaneous Localisation And Mapping with an Extended Kalman Filter.

A robot drives forward while turning slightly and measures the range and
bearing to three landmarks. One state vector holds the robot pose
(x, y, theta) and every landmark position (mx, my), and one covariance
matrix holds how uncertain each of those numbers is and how they relate.

Each step has two parts:
  predict  move the robot with the unicycle motion model and grow the
           uncertainty (Jacobian G plus motion noise Q)
  update   compare each real measurement with the expected one and correct
           both the robot pose and the landmark positions (Jacobian H,
           Kalman gain K)
"""
import numpy as np


def wrap_angle(a):
    """Keep an angle between -pi and pi."""
    return (a + np.pi) % (2 * np.pi) - np.pi


class EKF_SLAM:

    def __init__(self, numLandMark):

        self.numLandMark = numLandMark
        self.stateSize = 3 + 2 * numLandMark

        # state vector: robot pose then landmark positions
        self.mu = np.zeros((self.stateSize, 1))

        # covariance matrix: the robot starts close to known, landmarks are
        # unknown until they are first seen
        self.Sigma = np.eye(self.stateSize) * 1e6
        self.Sigma[0:3, 0:3] = np.eye(3) * 0.1
        self.seen = [False] * numLandMark

        # motion noise covariance
        self.Q = np.diag([0.1, 0.1, 0.05])

        # measurement noise covariance (range, bearing)
        self.R = np.diag([0.1, 0.05])

    def predict(self, v, w, dt):

        x, y, theta = self.mu[0:3].flatten()
        x_new = x + v * dt * np.cos(theta)
        y_new = y + v * dt * np.sin(theta)
        newTheta = wrap_angle(theta + w * dt)

        self.mu[0] = x_new
        self.mu[1] = y_new
        self.mu[2] = newTheta

        G = np.eye(self.stateSize)
        G[0, 2] = -v * dt * np.sin(theta)
        G[1, 2] = v * dt * np.cos(theta)

        self.Sigma = np.dot(np.dot(G, self.Sigma), G.T)
        self.Sigma[0:3, 0:3] += self.Q

    def update(self, landMark_Id, z):
        """z is a 2x1 measurement: [range, bearing] to the landmark."""

        lx = 3 + 2 * landMark_Id
        ly = lx + 1
        x, y, theta = self.mu[0:3].flatten()

        # First sighting: place the landmark where the measurement says it is
        if not self.seen[landMark_Id]:
            r, phi = z.flatten()
            self.mu[lx] = x + r * np.cos(phi + theta)
            self.mu[ly] = y + r * np.sin(phi + theta)
            self.seen[landMark_Id] = True

        mx, my = self.mu[lx:ly + 1].flatten()
        dx = mx - x
        dy = my - y
        q = dx**2 + dy**2

        z_pred = np.array([
            [np.sqrt(q)],
            [wrap_angle(np.arctan2(dy, dx) - theta)]
        ])

        H = np.zeros((2, self.stateSize))
        H[0, 0] = -dx / np.sqrt(q)
        H[0, 1] = -dy / np.sqrt(q)
        H[1, 0] = dy / q
        H[1, 1] = -dx / q
        H[1, 2] = -1
        H[0, lx] = dx / np.sqrt(q)
        H[0, ly] = dy / np.sqrt(q)
        H[1, lx] = -dy / q
        H[1, ly] = dx / q

        innovation = z - z_pred
        innovation[1] = wrap_angle(innovation[1])

        S = np.dot(np.dot(H, self.Sigma), H.T) + self.R
        K = np.dot(np.dot(self.Sigma, H.T), np.linalg.inv(S))
        self.mu = self.mu + np.dot(K, innovation)
        self.mu[2] = wrap_angle(self.mu[2])
        I = np.eye(self.stateSize)
        self.Sigma = np.dot((I - np.dot(K, H)), self.Sigma)


if __name__ == "__main__":
    slam = EKF_SLAM(numLandMark=3)

    v = 1.0   # forward speed (m/s)
    w = 0.1   # turn rate (rad/s)
    dt = 0.1  # time step (s)

    slam.predict(v, w, dt)

    # Measurements [range, bearing] to the 3 static landmarks
    measurements = [
        np.array([[5.0], [0.2]]),
        np.array([[4.2], [-0.1]]),
        np.array([[6.0], [0.5]])
    ]

    for i, z in enumerate(measurements):
        slam.update(i, z)

    print("robot pose estimate\n")
    print("X position: ", slam.mu[0][0])
    print("Y position: ", slam.mu[1][0])
    print("orientation (θ): ", slam.mu[2][0], "\n")

    for i in range(3):
        lx = 3 + 2 * i
        ly = lx + 1
        print(f"landmark {i+1} pos")
        print("X: ", slam.mu[lx][0])
        print("Y: ", slam.mu[ly][0])
