#!/usr/bin/env python3

import numpy as np
import matplotlib.pyplot as plt
from typing import List, Tuple
import re

class TrajectoryPoint:
    def __init__(self, x: float, y: float, t: float = 0.0, v: float = 0.0, yaw: float = 0.0):
        self.x = x
        self.y = y
        self.t = t
        self.v = v
        self.yaw = yaw

class TrajectoryGenerator:
    def __init__(self):
        pass

    def load_waypoints(self, filename: str) -> List[Tuple[float, float]]:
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

    def compute_path_distances(self, waypoints: List[Tuple[float, float]]) -> List[float]:
        distances = [0.0]
        for i in range(1, len(waypoints)):
            dx = waypoints[i][0] - waypoints[i-1][0]
            dy = waypoints[i][1] - waypoints[i-1][1]
            segment_dist = np.sqrt(dx**2 + dy**2)
            distances.append(distances[-1] + segment_dist)
        return distances

    def compute_headings(self, waypoints: List[Tuple[float, float]]) -> List[float]:
        headings = []
        for i in range(len(waypoints)):
            if i == len(waypoints) - 1:
                headings.append(headings[-1])
            else:
                dx = waypoints[i+1][0] - waypoints[i][0]
                dy = waypoints[i+1][1] - waypoints[i][1]
                heading = np.arctan2(dy, dx)
                headings.append(heading)
        return headings

    def compute_curvatures(self, waypoints: List[Tuple[float, float]]) -> List[float]:
        curvatures = []
        for i in range(len(waypoints)):
            if i == 0 or i == len(waypoints) - 1:
                curvatures.append(0.0)
            else:
                p1 = np.array(waypoints[i-1])
                p2 = np.array(waypoints[i])
                p3 = np.array(waypoints[i+1])
                a = np.linalg.norm(p2 - p1)
                b = np.linalg.norm(p3 - p2)
                c = np.linalg.norm(p3 - p1)
                if a * b * c == 0:
                    curvatures.append(0.0)
                else:
                    area = 0.5 * np.abs(np.cross(p2 - p1, p3 - p1))
                    curvature = 4 * area / (a * b * c) if (a * b * c) > 1e-6 else 0.0
                    curvatures.append(curvature)
        return curvatures

    def generate_constant_velocity_profile(self, distances: List[float], velocity: float) -> List[float]:
        return [velocity] * len(distances)

    def generate_trapezoidal_velocity_profile(self, distances: List[float],
                                            max_velocity: float,
                                            max_acceleration: float) -> List[float]:
        total_distance = distances[-1]
        velocities = []
        accel_distance = max_velocity**2 / (2 * max_acceleration)
        decel_distance = accel_distance
        if accel_distance + decel_distance > total_distance:
            peak_velocity = np.sqrt(max_acceleration * total_distance / 2)
            accel_distance = total_distance / 2
            decel_distance = total_distance / 2
        else:
            peak_velocity = max_velocity
        for dist in distances:
            if dist <= accel_distance:
                v = np.sqrt(2 * max_acceleration * dist)
            elif dist >= total_distance - decel_distance:
                remaining_dist = total_distance - dist
                v = np.sqrt(2 * max_acceleration * remaining_dist)
            else:
                v = peak_velocity
            velocities.append(min(v, max_velocity))
        return velocities

    def generate_curvature_adaptive_velocity_profile(self, distances: List[float],
                                                   curvatures: List[float],
                                                   max_velocity: float,
                                                   max_acceleration: float,
                                                   max_lateral_acceleration: float = 2.0) -> List[float]:
        velocities = []
        for i, (dist, curvature) in enumerate(zip(distances, curvatures)):
            base_velocities = self.generate_trapezoidal_velocity_profile(distances, max_velocity, max_acceleration)
            base_v = base_velocities[i]
            if curvature > 1e-6:
                max_curve_velocity = np.sqrt(max_lateral_acceleration / curvature)
                curve_limited_v = min(base_v, max_curve_velocity)
            else:
                curve_limited_v = base_v
            velocities.append(curve_limited_v)
        return velocities

    def compute_time_parameterization(self, distances: List[float], velocities: List[float]) -> List[float]:
        times = [0.0]
        for i in range(1, len(distances)):
            segment_distance = distances[i] - distances[i-1]
            avg_velocity = (velocities[i] + velocities[i-1]) / 2
            if avg_velocity > 1e-6:
                dt = segment_distance / avg_velocity
            else:
                dt = 0.0
            times.append(times[-1] + dt)
        return times

    def generate_trajectory(self, waypoints: List[Tuple[float, float]],
                          profile_type: str = "trapezoidal",
                          max_velocity: float = 1.0,
                          max_acceleration: float = 0.5,
                          max_lateral_acceleration: float = 2.0) -> List[TrajectoryPoint]:
        distances = self.compute_path_distances(waypoints)
        headings = self.compute_headings(waypoints)
        curvatures = self.compute_curvatures(waypoints)
        if profile_type == "constant":
            velocities = self.generate_constant_velocity_profile(distances, max_velocity)
        elif profile_type == "trapezoidal":
            velocities = self.generate_trapezoidal_velocity_profile(distances, max_velocity, max_acceleration)
        elif profile_type == "curvature_adaptive":
            velocities = self.generate_curvature_adaptive_velocity_profile(
                distances, curvatures, max_velocity, max_acceleration, max_lateral_acceleration)
        else:
            raise ValueError(f"Unknown profile type: {profile_type}")
        times = self.compute_time_parameterization(distances, velocities)
        trajectory = []
        for i, ((x, y), t, v, yaw) in enumerate(zip(waypoints, times, velocities, headings)):
            trajectory.append(TrajectoryPoint(x, y, t, v, yaw))
        return trajectory

    def save_trajectory(self, trajectory: List[TrajectoryPoint], filename: str):
        with open(filename, 'w') as f:
            f.write("# Trajectory format: Waypoint N: x, y, t, v, yaw\n")
            for i, point in enumerate(trajectory, 1):
                f.write(f"Waypoint {i}: {point.x}, {point.y}, {point.t:.3f}, {point.v:.3f}, {point.yaw:.3f}\n")

    def plot_trajectory_analysis(self, trajectory: List[TrajectoryPoint], title_suffix: str = ""):
        x = [p.x for p in trajectory]
        y = [p.y for p in trajectory]
        t = [p.t for p in trajectory]
        v = [p.v for p in trajectory]
        yaw = [p.yaw for p in trajectory]
        distances = [0.0]
        for i in range(1, len(trajectory)):
            dx = x[i] - x[i-1]
            dy = y[i] - y[i-1]
            distances.append(distances[-1] + np.sqrt(dx**2 + dy**2))

        fig, axes = plt.subplots(2, 3, figsize=(18, 12))
        fig.suptitle(f'Trajectory Analysis {title_suffix}', fontsize=16)
        axes[0, 0].plot(x, y, 'b-', linewidth=2, label='Trajectory')
        axes[0, 0].plot(x[0], y[0], 'go', markersize=8, label='Start')
        axes[0, 0].plot(x[-1], y[-1], 'ro', markersize=8, label='End')
        axes[0, 0].set_xlabel('X Position (m)')
        axes[0, 0].set_ylabel('Y Position (m)')
        axes[0, 0].set_title('Trajectory Path')
        axes[0, 0].grid(True, alpha=0.3)
        axes[0, 0].legend()
        axes[0, 0].axis('equal')
        axes[0, 1].plot(t, v, 'r-', linewidth=2)
        axes[0, 1].set_xlabel('Time (s)')
        axes[0, 1].set_ylabel('Velocity (m/s)')
        axes[0, 1].set_title('Velocity Profile vs Time')
        axes[0, 1].grid(True, alpha=0.3)
        axes[0, 2].plot(distances, v, 'g-', linewidth=2)
        axes[0, 2].set_xlabel('Distance (m)')
        axes[0, 2].set_ylabel('Velocity (m/s)')
        axes[0, 2].set_title('Velocity Profile vs Distance')
        axes[0, 2].grid(True, alpha=0.3)
        axes[1, 0].plot(distances, t, 'purple', linewidth=2)
        axes[1, 0].set_xlabel('Distance (m)')
        axes[1, 0].set_ylabel('Time (s)')
        axes[1, 0].set_title('Time Parameterization')
        axes[1, 0].grid(True, alpha=0.3)
        axes[1, 1].plot(distances, np.degrees(yaw), 'orange', linewidth=2)
        axes[1, 1].set_xlabel('Distance (m)')
        axes[1, 1].set_ylabel('Heading (degrees)')
        axes[1, 1].set_title('Heading Profile')
        axes[1, 1].grid(True, alpha=0.3)
        scatter = axes[1, 2].scatter(x, y, c=v, cmap='viridis', s=20)
        axes[1, 2].plot(x[0], y[0], 'go', markersize=8, label='Start')
        axes[1, 2].plot(x[-1], y[-1], 'ro', markersize=8, label='End')
        axes[1, 2].set_xlabel('X Position (m)')
        axes[1, 2].set_ylabel('Y Position (m)')
        axes[1, 2].set_title('Trajectory Colored by Velocity')
        axes[1, 2].axis('equal')
        plt.colorbar(scatter, ax=axes[1, 2], label='Velocity (m/s)')
        plt.tight_layout()
        filename = f'trajectory_analysis_{title_suffix.lower().replace(" ", "_")}.png'
        plt.savefig(filename, dpi=300, bbox_inches='tight')
        plt.show()

def main():
    generator = TrajectoryGenerator()
    input_file = "/home/shasankgunturu/10x/waypoints_smoothed.txt"
    waypoints = generator.load_waypoints(input_file)
    profiles = [
        ("constant", "Constant Velocity"),
        ("trapezoidal", "Trapezoidal Velocity"),
        ("curvature_adaptive", "Curvature Adaptive")
    ]
    for profile_type, profile_name in profiles:
        trajectory = generator.generate_trajectory(
            waypoints,
            profile_type=profile_type,
            max_velocity=0.35,
            max_acceleration=0.2,
            max_lateral_acceleration=1.0
        )
        output_file = f"/home/shasankgunturu/10x/src/simple_controllers/input/trajectory_{profile_type}.txt"
        generator.save_trajectory(trajectory, output_file)
        generator.plot_trajectory_analysis(trajectory, profile_name)

if __name__ == "__main__":
    main()