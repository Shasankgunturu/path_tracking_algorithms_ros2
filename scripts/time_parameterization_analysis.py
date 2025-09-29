#!/usr/bin/env python3

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import re
import os

def load_waypoints_with_time(filename):
    """Load waypoints from time-parameterized trajectory file"""
    waypoints = []
    with open(filename, 'r') as f:
        for line in f:
            line = line.strip()
            if line.startswith('#') or not line:
                continue

            # Parse: "Waypoint N: x, y, t, v, yaw"
            match = re.match(r'Waypoint \d+: ([^,]+), ([^,]+), ([^,]+), ([^,]+), (.+)', line)
            if match:
                x = float(match.group(1))
                y = float(match.group(2))
                t = float(match.group(3))
                v = float(match.group(4))
                yaw = float(match.group(5))
                waypoints.append((x, y, t, v, yaw))
    return waypoints

def load_recorded_trajectory(csv_file):
    """Load actual recorded trajectory from CSV"""
    df = pd.read_csv(csv_file)
    return df

def compute_planned_vs_actual_comparison(planned_trajectory, recorded_df):
    """Compare planned trajectory timing with actual execution"""

    # Extract planned data
    planned_x = [p[0] for p in planned_trajectory]
    planned_y = [p[1] for p in planned_trajectory]
    planned_t = [p[2] for p in planned_trajectory]
    planned_v = [p[3] for p in planned_trajectory]

    # Calculate planned distances
    planned_distances = [0.0]
    for i in range(1, len(planned_trajectory)):
        dx = planned_x[i] - planned_x[i-1]
        dy = planned_y[i] - planned_y[i-1]
        planned_distances.append(planned_distances[-1] + np.sqrt(dx**2 + dy**2))

    # Calculate actual distances
    actual_distances = [0.0]
    for i in range(1, len(recorded_df)):
        dx = recorded_df['x'].iloc[i] - recorded_df['x'].iloc[i-1]
        dy = recorded_df['y'].iloc[i] - recorded_df['y'].iloc[i-1]
        actual_distances.append(actual_distances[-1] + np.sqrt(dx**2 + dy**2))

    # Normalize timestamps to start from 0
    actual_time = recorded_df['timestamp'] - recorded_df['timestamp'].iloc[0]

    return {
        'planned_distances': planned_distances,
        'planned_time': planned_t,
        'planned_velocity': planned_v,
        'actual_distances': actual_distances,
        'actual_time': actual_time.values,
        'actual_velocity': recorded_df['linear_vel'].values,
        'commanded_velocity': recorded_df['cmd_linear_vel'].values
    }

def plot_time_parameterization_analysis(comparison_data, output_file=None):
    """Create the 3 analysis plots you requested"""

    fig, axes = plt.subplots(1, 3, figsize=(18, 6))

    # Plot 1: Velocity Profile - Estimated vs Followed
    ax1 = axes[0]
    ax1.plot(comparison_data['actual_time'], comparison_data['actual_velocity'],
             'b-', linewidth=2, label='Actual Velocity', alpha=0.8)
    ax1.plot(comparison_data['actual_time'], comparison_data['commanded_velocity'],
             'r--', linewidth=2, label='Commanded Velocity', alpha=0.8)

    # Interpolate planned velocity to actual time for comparison
    planned_v_interp = np.interp(comparison_data['actual_time'],
                                comparison_data['planned_time'],
                                comparison_data['planned_velocity'])
    ax1.plot(comparison_data['actual_time'], planned_v_interp,
             'g:', linewidth=2, label='Planned Velocity', alpha=0.8)

    ax1.set_xlabel('Time (s)')
    ax1.set_ylabel('Velocity (m/s)')
    ax1.set_title('Velocity Profile: Planned vs Commanded vs Actual')
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    # Plot 2: Time Parameterization vs Actual Time
    ax2 = axes[1]
    max_planned_dist = max(comparison_data['planned_distances'])
    max_actual_dist = max(comparison_data['actual_distances'])
    max_dist = min(max_planned_dist, max_actual_dist)

    # Interpolate to common distance grid
    common_distances = np.linspace(0, max_dist, 100)
    planned_time_interp = np.interp(common_distances,
                                   comparison_data['planned_distances'],
                                   comparison_data['planned_time'])
    actual_time_interp = np.interp(common_distances,
                                  comparison_data['actual_distances'],
                                  comparison_data['actual_time'])

    ax2.plot(common_distances, planned_time_interp, 'g-', linewidth=2, label='Planned Time')
    ax2.plot(common_distances, actual_time_interp, 'b-', linewidth=2, label='Actual Time')

    ax2.set_xlabel('Distance (m)')
    ax2.set_ylabel('Time (s)')
    ax2.set_title('Time Parameterization: Planned vs Actual')
    ax2.legend()
    ax2.grid(True, alpha=0.3)

    # Plot 3: Time Difference Analysis
    ax3 = axes[2]
    time_difference = actual_time_interp - planned_time_interp
    ax3.plot(common_distances, time_difference, 'r-', linewidth=2, label='Time Difference (Actual - Planned)')
    ax3.axhline(y=0, color='k', linestyle='--', alpha=0.5)
    ax3.fill_between(common_distances, time_difference, 0,
                     where=(time_difference >= 0), alpha=0.3, color='red', label='Behind Schedule')
    ax3.fill_between(common_distances, time_difference, 0,
                     where=(time_difference < 0), alpha=0.3, color='green', label='Ahead of Schedule')

    ax3.set_xlabel('Distance (m)')
    ax3.set_ylabel('Time Difference (s)')
    ax3.set_title('Schedule Deviation Analysis')
    ax3.legend()
    ax3.grid(True, alpha=0.3)

    plt.tight_layout()

    if output_file:
        plt.savefig(output_file, dpi=300, bbox_inches='tight')
        print(f"Analysis plot saved to: {output_file}")

    plt.show()

    # Print summary statistics
    print("\n=== Time Parameterization Analysis ===")
    print(f"Planned total time: {max(comparison_data['planned_time']):.2f} s")
    print(f"Actual total time: {max(comparison_data['actual_time']):.2f} s")
    print(f"Time difference: {max(comparison_data['actual_time']) - max(comparison_data['planned_time']):.2f} s")
    print(f"Planned total distance: {max(comparison_data['planned_distances']):.2f} m")
    print(f"Actual total distance: {max(comparison_data['actual_distances']):.2f} m")
    print(f"Planned avg velocity: {max(comparison_data['planned_distances'])/max(comparison_data['planned_time']):.2f} m/s")
    print(f"Actual avg velocity: {max(comparison_data['actual_distances'])/max(comparison_data['actual_time']):.2f} m/s")

def main():
    import argparse

    parser = argparse.ArgumentParser(description='Analyze time parameterization vs actual trajectory')
    parser.add_argument('--planned', type=str, default="/home/shasankgunturu/10x/trajectory_trapezoidal.txt",
                       help='Path to planned trajectory file')
    parser.add_argument('--recorded', type=str,
                       help='Path to recorded trajectory CSV file')
    parser.add_argument('--data_dir', type=str, default="./trajectory_data",
                       help='Directory to search for recorded trajectory files')

    args = parser.parse_args()

    planned_trajectory_file = args.planned

    # Find recorded trajectory
    if args.recorded:
        csv_file = args.recorded
        if not os.path.exists(csv_file):
            print(f"Recorded trajectory file not found: {csv_file}")
            return
    else:
        # Find latest recorded trajectory
        import glob
        recorded_trajectory_pattern = os.path.join(args.data_dir, "recorded_path_*.csv")
        csv_files = glob.glob(recorded_trajectory_pattern)
        if not csv_files:
            print(f"No recorded trajectory files found matching {recorded_trajectory_pattern}")
            print("Please run your ROS2 simulation first to generate trajectory data")
            return
        csv_file = max(csv_files, key=os.path.getctime)

    print(f"Using recorded trajectory: {csv_file}")

    # Check if planned trajectory exists
    if not os.path.exists(planned_trajectory_file):
        print(f"Planned trajectory file not found: {planned_trajectory_file}")
        print("Please run trajectory_generator.py first to generate time-parameterized trajectories")
        return

    # Load data
    print("Loading planned trajectory...")
    planned_trajectory = load_waypoints_with_time(planned_trajectory_file)
    print(f"Loaded {len(planned_trajectory)} planned waypoints")

    print("Loading recorded trajectory...")
    recorded_df = load_recorded_trajectory(csv_file)
    print(f"Loaded {len(recorded_df)} recorded data points")

    # Compute comparison
    print("Computing comparison...")
    comparison_data = compute_planned_vs_actual_comparison(planned_trajectory, recorded_df)

    # Generate plots
    output_file = "time_parameterization_analysis.png"
    plot_time_parameterization_analysis(comparison_data, output_file)

if __name__ == "__main__":
    main()