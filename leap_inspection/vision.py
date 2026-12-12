"""ArUco generation and detection shared by the simulated sign and camera probe."""

import cv2


def aruco_dictionary():
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def marker_pixels(marker_id, side_pixels):
    dictionary = aruco_dictionary()
    # Ubuntu 22.04's packaged OpenCV uses the older Python API.
    if hasattr(cv2.aruco, 'generateImageMarker'):
        return cv2.aruco.generateImageMarker(dictionary, marker_id, side_pixels)
    return cv2.aruco.drawMarker(dictionary, marker_id, side_pixels)


class MarkerDetector:
    def __init__(self):
        self.dictionary = aruco_dictionary()
        self.detector = (cv2.aruco.ArucoDetector(self.dictionary)
                         if hasattr(cv2.aruco, 'ArucoDetector') else None)

    def detect(self, gray):
        if self.detector is None:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary)
        else:
            corners, ids, _ = self.detector.detectMarkers(gray)
        return corners, ids
