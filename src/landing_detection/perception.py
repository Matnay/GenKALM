"""Image enhancement, box-to-state conversion and Kalman filtering of the landing pad."""
import cv2
import numpy as np


def enhance(gray):
    """Apply CLAHE to a grayscale image and return it with three channels."""
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    return cv2.cvtColor(clahe.apply(gray), cv2.COLOR_GRAY2BGR)


def wrap_angle(theta):
    """Wrap degrees to [-45, 45); a rectangle's edges repeat every 90 degrees."""
    return (theta + 45.0) % 90.0 - 45.0


def corners_to_state(corners):
    """Convert four ordered box corners to [xc, yc, w, h, theta]."""
    corners = np.asarray(corners, dtype=float).reshape(4, 2)
    edge_a, edge_b = corners[1] - corners[0], corners[2] - corners[1]
    # The width is the edge closest to the image x axis.
    if abs(edge_a[0]) * np.linalg.norm(edge_b) < abs(edge_b[0]) * np.linalg.norm(edge_a):
        edge_a, edge_b = edge_b, edge_a
    theta = wrap_angle(np.degrees(np.arctan2(edge_a[1], edge_a[0])))
    return np.array([*corners.mean(axis=0), np.linalg.norm(edge_a), np.linalg.norm(edge_b), theta])


class PadKalmanFilter:
    """Constant-velocity Kalman filter over [xc, yc, w, h, theta]."""

    N = 5

    def __init__(self, process_noise=200.0, measurement_noise=4.0):
        self.q = process_noise  # Acceleration standard deviation (px/s^2, deg/s^2)
        self.R = np.eye(self.N) * measurement_noise ** 2
        self.x = None
        self.P = None

    def reset(self):
        self.x = None

    def predict(self, dt):
        eye = np.eye(self.N)
        F = np.block([[eye, dt * eye], [0 * eye, eye]])
        G = np.vstack([0.5 * dt ** 2 * eye, dt * eye])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + self.q ** 2 * G @ G.T

    def update(self, z):
        if self.x is None:
            self.x = np.concatenate([z, np.zeros(self.N)])
            self.P = np.diag([self.R[0, 0]] * self.N + [100.0 ** 2] * self.N)
            return
        innovation = z - self.x[:self.N]
        innovation[4] = wrap_angle(innovation[4])
        K = self.P[:, :self.N] @ np.linalg.inv(self.P[:self.N, :self.N] + self.R)
        self.x = self.x + K @ innovation
        self.P = self.P - K @ self.P[:self.N, :]

    @property
    def state(self):
        state = self.x[:self.N].copy()
        state[4] = wrap_angle(state[4])
        return state
