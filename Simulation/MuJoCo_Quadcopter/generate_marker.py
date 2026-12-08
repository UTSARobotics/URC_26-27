import cv2
import numpy as np

dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
marker_img = cv2.aruco.generateImageMarker(dictionary, 0, 200)

# Add a white quiet-zone border so OpenCV can detect the outer black square
padded = cv2.copyMakeBorder(
    marker_img, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255
)
cv2.imwrite("aruco_id0.png", padded)
print("Saved aruco_id0.png")
