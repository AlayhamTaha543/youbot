import numpy as np
import cv2


class CameraAcquisition:

    # Store the Webots camera and its frame dimensions.
    def __init__(self, camera):

        self.camera = camera

        self.width = camera.getWidth()
        self.height = camera.getHeight()

    # Read a Webots frame and convert it from BGRA to BGR.
    def capture_image(self):

        raw_image = self.camera.getImage()
        if raw_image is None:
            return None

        image = np.frombuffer(raw_image, dtype=np.uint8)
        expected_size = (self.width * self.height * 4)

        if image.size != expected_size:
            return None

        image = image.reshape((self.height, self.width, 4))
        image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)

        return image

    # Write the captured image to disk when a frame is available.
    def save_image(self, image, path):

        if image is None:
            return False

        return cv2.imwrite(path, image)
