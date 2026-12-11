

from peripherals_client import PeripheralsClient, PeripheralsApiError 
import numpy as np
import matplotlib.pyplot as plt
import cv2 as cv

def pxconversion(x,y):
    point = np.float32([[[x,y]]])
    result = cv2.perspectiveTransform(point, M)
    real_x, real_y = result[0][0]
    return real_x, real_y

client = PeripheralsClient("http://192.168.1.11:8000")

client.acquire_session()
irl_cm = np.float32([[0,0],[0,350],[400,0],[400,350]])
pixels = np.float32([[0,1040],[0,0],[1750,1040],[1750,0]])
#fix pixels for closer values
M = cv.getPerspectiveTransform(pixels, irl_cm)

client.set_buzzer(True, duration_seconds=3)

image_buffer=client.capture_image()
plt.title("RGB Circle Picture")
plt.imshow(image_buffer.to_numpy())
plt.savefig("Circle_positioning.png")
plt.show()



client.drop_session()

