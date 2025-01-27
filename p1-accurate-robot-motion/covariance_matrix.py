import numpy as np

# Example final positions from 10 runs
positions = [
    [0.5, -0.3],
    [-1.2, 0.8],
    [0.3, -0.1],
    [0.6, -0.4],
    [-0.9, 0.7],
    [0.2, -0.2],
    [0.4, -0.5],
    [-1.0, 0.6],
    [0.1, -0.3],
    [-0.8, 0.5]
]

# Convert to numpy array
positions = np.array(positions)

# Calculate the mean for x and y
mean_x = np.mean(positions[:, 0])
mean_y = np.mean(positions[:, 1])

# Subtract the mean
adjusted_positions = positions - np.array([mean_x, mean_y])

# Compute the covariance matrix
cov_matrix = np.cov(adjusted_positions, rowvar=False)

print("Covariance Matrix:")
print(cov_matrix)
