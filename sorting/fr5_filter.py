"""Optional constant-velocity filter for timestamped FR5 camera observations."""

import numpy as np

from .tracking import Tracker


class KalmanTracker(Tracker):
    """Reuse the label/distance gates. X and Y have independent, equal noise."""

    def __init__(self):
        super().__init__()
        self.filters = {}

    def update(self, detections, stamp, epoch):
        if stamp <= self.last_stamp:
            return
        super().update(detections, stamp, epoch)
        # Only propagate consecutive matches. A missed frame, retirement or
        # changed belt epoch must never carry a velocity into a new approach.
        previous, self.filters = self.filters, {}
        for key, track in self.tracks.items():
            if not track.hits:
                track.vx = track.vy = 0.
                continue
            observation = np.array([track.x, track.y])
            if track.hits == 1 or key not in previous:
                state = np.array([observation, [0., 0.]])
                covariance = np.diag([1.5**2, 60.**2])
            else:
                then, state, covariance = previous[key]
                dt = stamp-then
                transition = np.array([[1., dt], [0., 1.]])
                noise = np.array([dt**2/2, dt])*35.  # acceleration std in mm/s²
                state = transition @ state
                covariance = transition @ covariance @ transition.T + np.outer(noise, noise)
                gain = covariance[:, 0]/(covariance[0, 0]+1.5**2)
                state += np.outer(gain, observation-state[0])
                covariance -= np.outer(gain, covariance[0])
            self.filters[key] = stamp, state, covariance
            (track.x, track.y), (track.vx, track.vy) = state
