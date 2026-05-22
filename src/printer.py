import numpy as np
import matplotlib.pyplot as plt

data = np.load("Coord_samples.npz")
c_raw = data["raw_coordinates"]
c_kal = data["Kalman_coordinates"]
c_kal_py = data["Kalman_py_coordinates"]

plt.figure()
plt.plot(c_raw[2:10000,0], c = 'r')
#plt.plot(c_kal[2:10000,0], c = 'b')
plt.plot(c_kal_py[2:10000,0], c = 'y')
plt.show()

plt.figure()
plt.plot(c_raw[2:10000,0], c = 'r')
plt.plot(c_kal[2:10000,0], c = 'b')
#plt.plot(c_kal_py[2:10000,0], c = 'y')
plt.show()