import numpy as np

### Example final positions from 10 runs ###
positions = [
    [-0.9, 0.4],

    [1.3, 3.2],

    [-0.7, -1],

    [1.5, 0.6],

    [0.2, -0.9],

    [-1, -1.3],

    [-0.8, 0.9],

    [-1.7, 0.9],

    [0.1, 0],

    [-0.3, 0.5]
]
print("2D array:")
print(positions)

### Convert to numpy array ###
positions = np.array(positions)

### Calculate the mean for x and y ###
mean_x = np.mean(positions[:, 0])
mean_y = np.mean(positions[:, 1])
# print("Mean x and Mean y:")
# print(mean_x, mean_y)


### Subtract the mean ###
adjusted_positions = positions - np.array([mean_x, mean_y])
#print("Position - [mean x, mean y]:")
#print(adjusted_positions)

### Compute the covariance matrix ###
cov_matrix = np.cov(adjusted_positions, rowvar=False)

### Print the covariance matrix ###
print("Covariance Matrix:")
print(cov_matrix)
