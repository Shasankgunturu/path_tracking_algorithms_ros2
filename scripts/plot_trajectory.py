#!/usr/bin/env python3

import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import argparse
import glob
import os
from pathlib import Path

def load_waypoints(waypoints_file):
    waypoints = []
    try:
        with open(waypoints_file, 'r') as f:
            for line in f:
                if 'Waypoint' in line and ':' in line:
                    coords = line.split(':')[1].strip()
                    x, y = map(float, coords.split(','))
                    waypoints.append((x, y))
    except Exception as e:
        print(f"Warning: Could not load waypoints from {waypoints_file}: {e}")
    return waypoints

def plot_trajectory_comparison(csv_file, waypoints_file=None, output_dir=None):
    try:
        df = pd.read_csv(csv_file)
    except Exception as e:
        print(f"Error loading CSV file {csv_file}: {e}")
        return
    waypoints = []
    if waypoints_file and os.path.exists(waypoints_file):
        waypoints = load_waypoints(waypoints_file)
    fig = plt.figure(figsize=(15, 10))

    ax1 = plt.subplot(2, 2, 1)
    plt.plot(df['x'], df['y'], 'b-', linewidth=2, label='Recorded Path', alpha=0.8)
    plt.scatter(df['x'].iloc[0], df['y'].iloc[0], color='green', s=100,
                marker='o', label='Start', zorder=5)
    plt.scatter(df['x'].iloc[-1], df['y'].iloc[-1], color='red', s=100,
                marker='s', label='End', zorder=5)
    if waypoints:
        wp_x, wp_y = zip(*waypoints)
        plt.plot(wp_x, wp_y, 'r--', alpha=0.5, label='Reference Path')
        plt.scatter(wp_x[::50], wp_y[::50], color='red', s=20, alpha=0.6)
    plt.xlabel('X Position (m)')
    plt.ylabel('Y Position (m)')
    plt.title('Robot Trajectory')
    plt.legend()
    plt.grid(True, alpha=0.3)
    plt.axis('equal')

    ax2 = plt.subplot(2, 2, 2)
    plt.plot(df['timestamp'], df['linear_vel'], 'b-', label='Actual Linear Velocity')
    plt.plot(df['timestamp'], df['cmd_linear_vel'], 'r--', alpha=0.7, label='Commanded Linear Velocity')
    plt.xlabel('Time (s)')
    plt.ylabel('Linear Velocity (m/s)')
    plt.title('Linear Velocity vs Time')
    plt.legend()
    plt.grid(True, alpha=0.3)

    ax5 = plt.subplot(2, 2, 3)
    plt.plot(df['timestamp'], np.degrees(df['yaw']), 'g-', linewidth=2)
    plt.xlabel('Time (s)')
    plt.ylabel('Heading (degrees)')
    plt.title('Robot Heading vs Time')
    plt.grid(True, alpha=0.3)


    plt.tight_layout()
    if output_dir:
        os.makedirs(output_dir, exist_ok=True)
        base_name = Path(csv_file).stem
        plot_file = os.path.join(output_dir, f"{base_name}_analysis.png")
        plt.savefig(plot_file, dpi=300, bbox_inches='tight')
    plt.show()

def print_statistics(csv_file):
    try:
        df = pd.read_csv(csv_file)
    except Exception as e:
        print(f"Error loading CSV file {csv_file}: {e}")
        return
    total_distance = 0
    for i in range(1, len(df)):
        dx = df['x'].iloc[i] - df['x'].iloc[i-1]
        dy = df['y'].iloc[i] - df['y'].iloc[i-1]
        total_distance += np.sqrt(dx**2 + dy**2)
    duration = df['timestamp'].iloc[-1] - df['timestamp'].iloc[0]
    avg_speed = total_distance / duration if duration > 0 else 0
    print(f"\n=== Trajectory Statistics ===")
    print(f"Duration: {duration:.2f} seconds")
    print(f"Total Distance: {total_distance:.2f} meters")
    print(f"Average Speed: {avg_speed:.2f} m/s")
    print(f"Max Linear Velocity: {df['linear_vel'].max():.2f} m/s")
    print(f"Max Angular Velocity: {df['angular_vel'].abs().max():.2f} rad/s")
    print(f"Start: ({df['x'].iloc[0]:.2f}, {df['y'].iloc[0]:.2f})")
    print(f"End: ({df['x'].iloc[-1]:.2f}, {df['y'].iloc[-1]:.2f})")

def main():
    parser = argparse.ArgumentParser(description='Plot robot trajectory analysis')
    parser.add_argument('--csv', type=str, help='Path to recorded trajectory CSV file')
    parser.add_argument('--data_dir', type=str, default='./trajectory_data',
                       help='Directory containing trajectory data (will use latest if no CSV specified)')
    parser.add_argument('--waypoints', type=str, default='/home/shasankgunturu/10x/waypoints.txt',
                       help='Path to reference waypoints file')
    parser.add_argument('--output', type=str, default='./plots',
                       help='Output directory for plots')
    parser.add_argument('--stats', action='store_true',
                       help='Print statistics only (no plots)')

    args = parser.parse_args()
    csv_file = args.csv
    if not csv_file:
        pattern = os.path.join(args.data_dir, "recorded_path_*.csv")
        csv_files = glob.glob(pattern)
        if csv_files:
            csv_file = max(csv_files, key=os.path.getctime)
        else:
            return
    if not os.path.exists(csv_file):
        return
    print_statistics(csv_file)
    if not args.stats:
        plot_trajectory_comparison(csv_file, args.waypoints, args.output)

if __name__ == '__main__':
    main()