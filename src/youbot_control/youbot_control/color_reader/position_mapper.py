import cv2


class PositionMapper:

    IMAGE_WIDTH = 640
    IMAGE_HEIGHT = 480

    # The camera sees the world tiles in reverse order, with TILE_08 at
    # the upper left and TILE_01 at the lower right.
    TILE_ROIS = {
        "TILE_01": (515, 150, 590, 205),
        "TILE_02": (360, 155, 430, 210),
        "TILE_03": (200, 155, 275, 205),
        "TILE_04": (40, 155, 120, 210),

        "TILE_05": (500, 40, 560, 80),
        "TILE_06": (360, 42, 420, 82),
        "TILE_07": (215, 45, 275, 85),
        "TILE_08": (70, 45, 135, 85),
    }

    # Validate image dimensions and crop the fixed region for each tile.
    def extract_rois(self, image):

        if image is None:
            raise ValueError("Camera image is unavailable")

        height, width = image.shape[:2]

        if width != self.IMAGE_WIDTH or height != self.IMAGE_HEIGHT:
            raise ValueError(f"Unexpected image dimensions: {width}x{height}")

        regions = {}

        for tile_name, coordinates in self.TILE_ROIS.items():
            x1, y1, x2, y2 = coordinates
            roi = image[y1:y2, x1:x2]
            if roi.size == 0:
                raise ValueError(f"Empty ROI for {tile_name}")

            regions[tile_name] = roi

        return regions

    # Draw and label the tile regions on a copy of the image.
    def draw_rois(self, image):

        preview = image.copy()
        for tile_name, coordinates in self.TILE_ROIS.items():
            x1, y1, x2, y2 = coordinates
            cv2.rectangle(preview, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(preview, tile_name, (x1, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)

        return preview
