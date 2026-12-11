import numpy as np
#import matplotlib.pyplot as plt
import cv2 as cv

pixel_pts = np.float32([[412, 205], [1530, 198], [1548, 890], [395, 902]])
real_cm   = np.float32([[0, 20], [30, 20], [30, 0], [0, 0]])

M = cv.getPerspectiveTransform(pixel_pts, real_cm)
def pxconversion(x,y):
    point = np.float32([[[x,y]]])
    result = cv.perspectiveTransform(point, M)
    real_x, real_y = result[0][0]
    return round(float(real_x), 2), round (float(real_y), 2)

field = cv.imread(r"C:\Users\willh\OneDrive\Documents\picturefortest.png")
red_filter = cv.cvtColor(field, cv.COLOR_BGR2HSV)
actual_red = cv.inRange(red_filter, (0, 120, 70), (10, 255, 255)) | cv.inRange(red_filter, (170, 120, 70), (179, 255, 255))
#if it doesnt pick up the red we can tweak the values

circles, _ = cv.findContours(actual_red, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)

if circles:
    middle = cv.moments(max(circles, key=cv.contourArea))
    x, y = int(middle['m10']/middle['m00']), int(middle['m01']/middle['m00'])
    real_x, real_y = pxconversion(x, y)
    print(f"Real coordinates: ({real_x}, {real_y})")    
    