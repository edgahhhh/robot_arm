"""quaternion module

contains helpers for dealing with going from euler angles to quaternions
"""

import numpy as np


def euler2quaternion(euler: tuple[float, float, float]) -> np.ndarray:
    """get a quaternion from an euler angle"""
    cos_f_phi = np.cos(euler[0] / 2.0)
    sin_f_phi = np.sin(euler[0] / 2.0)
    cos_f_theta = np.cos(euler[1] / 2.0)
    sin_f_theta = np.sin(euler[1] / 2.0)
    cos_f_psi = np.cos(euler[2] / 2.0)
    sin_f_psi = np.sin(euler[2] / 2.0)

    x = np.zeros((4,))

    # equations for computing the quaternion components from euler angles
    x[0] = cos_f_phi * cos_f_theta * cos_f_psi + sin_f_phi * sin_f_theta * sin_f_psi
    x[1] = sin_f_phi * cos_f_theta * cos_f_psi - cos_f_phi * sin_f_theta * sin_f_psi
    x[2] = cos_f_phi * sin_f_theta * cos_f_psi + sin_f_phi * cos_f_theta * sin_f_psi
    x[3] = cos_f_phi * cos_f_theta * sin_f_psi - sin_f_phi * sin_f_theta * cos_f_psi

    return x


class Quaternion:
    """quaternion object"""

    def __init__(self, x: tuple[float, float, float, float] | None = None):
        """create quaternion object"""
        if x is None:
            self._x = np.array((1.0, 0.0, 0.0, 0.0))
        else:
            self._x = np.array(x)
        self._euler: tuple[float, float, float] | None = None

    @property
    def x(self) -> np.ndarray:
        """get quaternion in [w,x,y,z] as an numpy array"""
        return self._x

    @x.setter
    def x(self, x: tuple[float, float, float, float]):
        """set quaternion"""
        self._x = np.array(x)

    def from_euler(self, euler: tuple[float, float, float]):
        """set quaternion from euler angle"""
        self.x = tuple(euler2quaternion(euler).squeeze())

    @property
    def phi(self):
        """Compute the equivalent phi angle for an euler triplet

        Arguments:
            no arguments

        Returns:
            phi: angle in radians
        """
        c23 = 2.0 * (self.x[2] * self.x[3] + self.x[0] * self.x[1])
        c33 = (
            pow(self.x[0], 2.0)
            - pow(self.x[1], 2.0)
            - pow(self.x[2], 2.0)
            + pow(self.x[3], 2.0)
        )
        phi = np.arctan2(c23, c33)

        return phi

    @property
    def theta(self):
        """Compute the equivalent theta angle for an euler triplet

        Arguments:
            no arguments

        Returns:
            theta: angle in radians
        """
        c13 = 2.0 * (self.x[1] * self.x[3] - self.x[0] * self.x[2])
        theta = -np.arcsin(c13)

        return theta

    @property
    def psi(self):
        """Compute the equivalent psi angle for an euler triplet

        Arguments:
            no arguments

        Returns:
            psi: angle in radians
        """
        c12 = 2.0 * (self.x[1] * self.x[2] + self.x[0] * self.x[3])
        c11 = (
            pow(self.x[0], 2.0)
            + pow(self.x[1], 2.0)
            - pow(self.x[2], 2.0)
            - pow(self.x[3], 2.0)
        )
        psi = np.arctan2(c12, c11)

        return psi

    @property
    def euler(self):
        """Compute the equivalent euler triplet

        Arguments:
            no arguments

        Returns:
            euler_array: 3, numpy array of euler angles
        """
        euler_array = np.array([self.phi, self.theta, self.psi])

        return euler_array
