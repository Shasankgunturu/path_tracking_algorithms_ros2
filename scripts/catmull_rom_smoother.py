#!/usr/bin/env python3

import numpy as np
import matplotlib.pyplot as plt
from typing import List, Tuple
import re

def load_waypoints(filename: str) -> List[Tuple[float, float]]:
    waypoints = []
    with open(filename, 'r') as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            match = re.match(r'Waypoint \d+: ([^,]+), (.+)', line)
            if match:
                x = float(match.group(1))
                y = float(match.group(2))
                waypoints.append((x, y))
    return waypoints

def save_waypoints(waypoints: List[Tuple[float, float]], filename: str):
    with open(filename, 'w') as f:
        for i, (x, y) in enumerate(waypoints, 1):
            f.write(f"Waypoint {i}: {x}, {y}\n")

def catmull_rom_spline(p0, p1, p2, p3, t, alpha=0.5):
    def get_t(t, p0, p1, alpha):
        a = np.power(np.linalg.norm(p1 - p0), alpha)
        return a + t
    p0, p1, p2, p3 = np.array(p0), np.array(p1), np.array(p2), np.array(p3)
    t0 = 0.0
    t1 = get_t(t0, p0, p1, alpha)
    t2 = get_t(t1, p1, p2, alpha)
    t3 = get_t(t2, p2, p3, alpha)
    t = t1 + t * (t2 - t1)
    A1 = (t1 - t) / (t1 - t0) * p0 + (t - t0) / (t1 - t0) * p1
    A2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2
    A3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3
    B1 = (t2 - t) / (t2 - t0) * A1 + (t - t0) / (t2 - t0) * A2
    B2 = (t3 - t) / (t3 - t1) * A2 + (t - t1) / (t3 - t1) * A3
    C = (t2 - t) / (t2 - t1) * B1 + (t - t1) / (t2 - t1) * B2
    return C

def smooth_path_catmull_rom(waypoints: List[Tuple[float, float]],
                           points_per_segment: int = 10) -> List[Tuple[float, float]]:
    if len(waypoints) < 4:
        return waypoints
    smoothed_points = []
    smoothed_points.append(waypoints[0])
    for i in range(1, len(waypoints) - 2):
        p0 = waypoints[i - 1]
        p1 = waypoints[i]
        p2 = waypoints[i + 1]
        p3 = waypoints[i + 2]
        for j in range(points_per_segment):
            t = j / points_per_segment
            point = catmull_rom_spline(p0, p1, p2, p3, t, alpha=0.5)
            smoothed_points.append((point[0], point[1]))
    smoothed_points.append(waypoints[-1])
    return smoothed_points

def plot_comparison(original_waypoints: List[Tuple[float, float]],
                   smoothed_waypoints: List[Tuple[float, float]]):
    orig_x = [p[0] for p in original_waypoints]
    orig_y = [p[1] for p in original_waypoints]
    smooth_x = [p[0] for p in smoothed_waypoints]
    smooth_y = [p[1] for p in smoothed_waypoints]
    plt.figure(figsize=(12, 8))
    plt.subplot(1, 2, 1)
    plt.plot(orig_x, orig_y, 'ro-', linewidth=2, markersize=4, label='Original Waypoints')
    plt.plot(orig_x[0], orig_y[0], 'go', markersize=8, label='Start')
    plt.plot(orig_x[-1], orig_y[-1], 'ro', markersize=8, label='End')
    plt.title('Original Downsampled Waypoints')
    plt.xlabel('X (m)')
    plt.ylabel('Y (m)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.axis('equal')
    plt.subplot(1, 2, 2)
    plt.plot(smooth_x, smooth_y, 'b-', linewidth=2, label='Smoothed Path (Catmull-Rom)')
    plt.plot(orig_x, orig_y, 'ro', markersize=4, alpha=0.6, label='Original Waypoints')
    plt.plot(smooth_x[0], smooth_y[0], 'go', markersize=8, label='Start')
    plt.plot(smooth_x[-1], smooth_y[-1], 'ro', markersize=8, label='End')
    plt.title('Catmull-Rom Smoothed Path')
    plt.xlabel('X (m)')
    plt.ylabel('Y (m)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.axis('equal')
    plt.tight_layout()
    plt.savefig('catmull_rom_smoothing_comparison.png', dpi=300, bbox_inches='tight')
    plt.show()

def main():
    input_file = "/home/shasankgunturu/10x/src/simple_controllers/input/waypoints_downsampled.txt"
    output_file = "/home/shasankgunturu/10x/src/simple_controllers/input/waypoints_smoothed.txt"
    waypoints = load_waypoints(input_file)
    if len(waypoints) < 4:
        return
    smoothed_waypoints = smooth_path_catmull_rom(waypoints, points_per_segment=15)
    save_waypoints(smoothed_waypoints, output_file)
    plot_comparison(waypoints, smoothed_waypoints)

if __name__ == "__main__":
    main()