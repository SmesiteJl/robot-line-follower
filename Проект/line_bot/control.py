import numpy as np


class Controller:
    def __init__(self):
        self.state = 'drive'

    def step(self, frame):
        if self.state != 'drive':
            return self.state, 0.0, 0.0, 0.0

        dark = frame[:, :, 1] < 110
        widths = np.count_nonzero(dark, axis=1)
        if np.count_nonzero(widths >= 128) >= 40:
            self.state = 'finish'
            return self.state, 0.0, 0.0, 0.0

        columns = np.nonzero(dark[36:44])[1]
        if columns.size < 24:
            self.state = 'lost'
            return self.state, 0.0, 0.0, 0.0

        error = (79.5 - float(columns.mean())) * (0.24 / 160)
        curvature = 2 * error / (0.13 ** 2 + error ** 2)
        v = 0.28 / (1 + 0.07 * abs(curvature))
        w = v * curvature
        return self.state, v, w, error
