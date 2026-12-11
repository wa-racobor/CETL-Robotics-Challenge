

#from peripherals_client import PeripheralsClient, PeripheralsApiError 
import numpy as np
#import matplotlib.pyplot as plt
import cv2 as cv

irl_cm = np.float32([[0,0],[0,350],[400,0],[400,350]])
pixels = np.float32([[0,1040],[0,0],[1750,1040],[1750,0]])


M = cv.getPerspectiveTransform(pixels, irl_cm)
def pxconversion(x,y):
    point = np.float32([[[x,y]]])
    result = cv.perspectiveTransform(point, M)
    real_x, real_y = result[0][0]
    return real_x, real_y




print(pxconversion(1530, 198))   # should print about (30.0, 0.0)