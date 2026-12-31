import cv2
import numpy as np


class ColorDetector:

    COLORS = {
        "RED": np.array([255, 0, 0], dtype=float),
        "GREEN": np.array([0, 255, 0], dtype=float),
        "BLUE": np.array([0, 0, 255], dtype=float),
        "YELLOW": np.array([255, 255, 0], dtype=float)
    }

    MAX_COLOR_DISTANCE = 0.38
    MIN_DISTANCE_MARGIN = 0.04
    MIN_BRIGHTNESS = 80

    # Compute the median RGB values of a tile region.
    def extract_rgb(self, roi):

        if roi is None or roi.size == 0:
            raise ValueError("Invalid ROI")

        # OpenCV images are BGR.
        rgb_image = cv2.cvtColor(roi, cv2.COLOR_BGR2RGB)

        # Calculate representative RGB values.
        rgb_values = np.median(rgb_image.reshape(-1, 3), axis=0)

        return rgb_values

    # Normalize RGB by total brightness and discard readings that are too dark.
    def normalize_rgb(self, rgb):

        total = np.sum(rgb)
        if total < self.MIN_BRIGHTNESS:
            return None

        return rgb / total

    # Match normalized RGB to the closest reference within the confidence thresholds.
    def classify_color(self, rgb):

        normalized_rgb = self.normalize_rgb(rgb)
        if normalized_rgb is None:
            return None

        distances = {}

        for color_name, reference in self.COLORS.items():
            normalized_reference = (reference / np.sum(reference))
            distance = np.linalg.norm(normalized_rgb - normalized_reference)
            distances[color_name] = distance

        sorted_colors = sorted(distances.items(), key=lambda item: item[1])
        best_color, best_distance = sorted_colors[0]
        second_distance = sorted_colors[1][1]

        if best_distance > self.MAX_COLOR_DISTANCE:
            return None

        if second_distance - best_distance < self.MIN_DISTANCE_MARGIN:
            return None

        return best_color

    # Return a tile's color classification and measured RGB values.
    def detect_color(self, roi):

        rgb = self.extract_rgb(roi)
        color = self.classify_color(rgb)

        return {
            "color": color,
            "rgb": tuple(int(value) for value in rgb)
        }

    # Detect the color of every supplied tile region.
    def detect_all(self, regions):

        results = {}
        for tile_name, roi in regions.items():
            results[tile_name] = self.detect_color(roi)

        return results
