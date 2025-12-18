import argparse
import os
# Import any necessary libraries
import open3d as o3d
import numpy as np
import copy
from scipy.spatial import KDTree
from tqdm import tqdm

def cost_map(source_path, elevation_thres_min, elevation_thres_max, nearest_neighbors, image_size, voxel_size):
    
    IMAGE_SIZE = image_size
    IMAGE_WIDTH = IMAGE_SIZE
    IMAGE_HEIGHT = IMAGE_SIZE
    
    voxel_size = voxel_size
    
    print(f'Reading Point Cloud ............')
    pcd = o3d.io.read_point_cloud(source_path)
    print(f'Down sampling Point Cloud to given voxel size............')
    pcd_down = pcd.voxel_down_sample(voxel_size)
    pcd_points = np.asarray(pcd_down.points)
    mask = (pcd_points[:, 2] <= elevation_thres_max) & (pcd_points[:, 2] >= elevation_thres_min)
    filtered_points = pcd_points[mask]
    min_x = filtered_points[:, 0].min()
    max_x = filtered_points[:, 0].max()
    min_y = filtered_points[:, 1].min()
    max_y = filtered_points[:, 1].max()

    total_width = max_x - min_x
    total_height = max_y - min_y
    
    SCALE_FACTOR = max(total_height, total_width)
    x_offset = (SCALE_FACTOR - total_width) / 2
    y_offset = (SCALE_FACTOR - total_height) / 2

    
    tree = KDTree(filtered_points)
    
    max_cost = float('-inf')
    min_cost = float('inf')
    cost_map = {}
    epsilon = 1e-6
    for idx, point in enumerate(tqdm(filtered_points, desc="Processing points to extract cost")):
        _, indices = tree.query(point, k=nearest_neighbors)
        neighbor_indices = [i for i in indices if i != idx]
        
        if not nearest_neighbors:
            current_cost = 0.0
        else:
            gradient = set()
            current_point = filtered_points[idx]
            neighbor_points = filtered_points[neighbor_indices]
            
            delta_z = neighbor_points[:, 2]-current_point[2]
            delta_x = neighbor_points[:, 0]-current_point[0]
            delta_y = neighbor_points[:, 1]-current_point[1]
            x_gradients = delta_z / (delta_x+epsilon)
            y_gradients = delta_z / (delta_y+epsilon)
            
            magnitudes = np.sqrt(np.square(x_gradients) + np.square(y_gradients))
            unique_magnitudes = np.array(list(set(magnitudes)), dtype=np.float32)
            current_cost = np.median(unique_magnitudes)
            
            cost_map[idx] = current_cost
        if current_cost > max_cost:
            max_cost = current_cost
        
        if current_cost < min_cost:
            min_cost = current_cost
    
    image_grid = np.zeros((IMAGE_HEIGHT, IMAGE_WIDTH))
    for point_idx in cost_map:
        current_x = filtered_points[point_idx][0]
        current_y = filtered_points[point_idx][1]
        normalized_cost = (cost_map[point_idx] - min_cost)/(max_cost-min_cost)
        grid_col = int(((current_x-min_x+x_offset)/SCALE_FACTOR)*(IMAGE_WIDTH-1))
        grid_row = int(((current_y-min_y+y_offset)/SCALE_FACTOR)*(IMAGE_HEIGHT-1))
        if image_grid[grid_row, grid_col] < normalized_cost:
            image_grid[grid_row, grid_col] = normalized_cost

    return image_grid, min_x, min_y