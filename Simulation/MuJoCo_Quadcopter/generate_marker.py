import cv2

dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

for marker_id in range(4):
    marker_img = cv2.aruco.generateImageMarker(dictionary, marker_id, 200)
    padded = cv2.copyMakeBorder(
        marker_img, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255
    )
    filename = f"aruco_id{marker_id}.png"
    cv2.imwrite(filename, padded)
    print(f"Saved {filename}")
