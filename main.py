### 2. The Python Code (`main.py`)
I extracted the code from your PDF Appendix (Pages 16-21) and cleaned up the formatting (page numbers and line numbers were mixed in).

**Action:** Create a file named `main.py` and paste the clean code below into it.

```python
import carla
import random
import time
import numpy as np
import math
from collections import deque
from filterpy.kalman import KalmanFilter
from sklearn.metrics import mean_squared_error
import shutil
import os

def cleanup_output_directory(output_dir):
    """Ensures the output directory is clean before saving new images/data."""
    if os.path.exists(output_dir):
        shutil.rmtree(output_dir)
    os.makedirs(output_dir)
    print(f"Cleaned up and prepared output directory: {output_dir}")

def run_scenario(client, map_name, weather_type):
    """Runs a single simulation scenario with a given map and weather."""
    actor_list = []
    
    try:
        client.load_world(map_name)
        time.sleep(2) # Wait for map to load
        
        world = client.get_world()
        blueprint_library = world.get_blueprint_library()
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = 0.1
        world.apply_settings(settings)

        # Weather Setup
        if weather_type == 'clear':
            weather = carla.WeatherParameters.ClearNoon
            print(f"Environment set to {map_name} with Clear Weather.")
        elif weather_type == 'foggy':
            weather = carla.WeatherParameters(cloudiness=80.0, fog_density=80.0, sun_altitude_angle=10.0)
            print(f"Environment set to {map_name} with Dense Foggy Weather.")
        world.set_weather(weather)

        # Spawning Logic
        ego_bp = blueprint_library.filter('vehicle.tesla.model3')[0]
        lead_bp = blueprint_library.filter('vehicle.lincoln.mkz_2017')[0]
        spawn_points = world.get_map().get_spawn_points()
        random.shuffle(spawn_points)

        ego_vehicle = None
        start_point = None
        
        # 1. Spawn Ego Vehicle
        for spawn_point in spawn_points:
            ego_vehicle = world.try_spawn_actor(ego_bp, spawn_point)
            if ego_vehicle is not None:
                start_point = spawn_point
                actor_list.append(ego_vehicle)
                ego_vehicle.set_autopilot(True)
                break
        
        if ego_vehicle is None:
            print("Error: Could not spawn ego vehicle.")
            return

        # 2. Spawn Lead Vehicle
        lead_vehicle = None
        # Try spawning 15m in front
        lead_spawn_point = carla.Transform(
            start_point.location + start_point.rotation.get_forward_vector() * 15.0,
            start_point.rotation
        )
        lead_vehicle = world.try_spawn_actor(lead_bp, lead_spawn_point)
        
        if lead_vehicle is not None:
            actor_list.append(lead_vehicle)
            lead_vehicle.set_autopilot(True)
        else:
            print("Error: Could not spawn lead vehicle.")
            return

        world.tick()

        # Attach Sensors
        # LiDAR
        lidar_bp = blueprint_library.find('sensor.lidar.ray_cast')
        lidar_bp.set_attribute('channels', '32')
        lidar_bp.set_attribute('range', '50')
        lidar_bp.set_attribute('points_per_second', '100000')
        lidar_transform = carla.Transform(carla.Location(z=2.4))
        lidar_sensor = world.spawn_actor(lidar_bp, lidar_transform, attach_to=ego_vehicle)
        actor_list.append(lidar_sensor)

        # Camera
        camera_bp = blueprint_library.find('sensor.camera.rgb')
        camera_bp.set_attribute('image_size_x', '800')
        camera_bp.set_attribute('image_size_y', '600')
        camera_bp.set_attribute('fov', '90')
        camera_transform = carla.Transform(carla.Location(x=1.5, z=2.4))
        camera_sensor = world.spawn_actor(camera_bp, camera_transform, attach_to=ego_vehicle)
        actor_list.append(camera_sensor)

        # Queues
        camera_queue = deque()
        lidar_queue = deque()
        camera_sensor.listen(camera_queue.append)
        lidar_sensor.listen(lidar_queue.append)

        # Data Collection
        ground_truth_positions = []
        estimated_positions = []
        ground_truth_orientations = []
        estimated_orientations = []
        tracking_ids = []

        # Kalman Filter Init
        kf = KalmanFilter(dim_x=6, dim_z=3)
        dt = 0.1
        kf.F = np.array([[1,0,0,dt,0,0], [0,1,0,0,dt,0], [0,0,1,0,0,dt],
                         [0,0,0,1,0,0], [0,0,0,0,1,0], [0,0,0,0,0,1]])
        kf.H = np.array([[1,0,0,0,0,0], [0,1,0,0,0,0], [0,0,1,0,0,0]])
        
        pos_noise_std = 0.1 if weather_type == 'clear' else 0.5
        rot_noise_std = 0.5 if weather_type == 'clear' else 3.0
        
        kf.R = np.diag([pos_noise_std**2, pos_noise_std**2, pos_noise_std**2])
        kf.Q = np.eye(6) * 0.1
        kf.P = np.eye(6) * 100.0

        # State initialization
        gt_first = lead_vehicle.get_transform()
        kf.x = np.array([gt_first.location.x, gt_first.location.y, gt_first.location.z, 0, 0, 0])

        current_track_id = 0
        last_known_position = None

        print("Starting Simulation Loop...")
        for i in range(200):
            world.tick()
            
            # Simulated Detection Logic
            gt_transform = lead_vehicle.get_transform()
            gt_loc = gt_transform.location
            gt_rot = gt_transform.rotation
            
            ground_truth_positions.append([gt_loc.x, gt_loc.y, gt_loc.z])
            ground_truth_orientations.append([gt_rot.pitch, gt_rot.yaw, gt_rot.roll])

            # Add Noise based on weather
            detected_pos = [
                gt_loc.x + np.random.normal(0, pos_noise_std),
                gt_loc.y + np.random.normal(0, pos_noise_std),
                gt_loc.z + np.random.normal(0, pos_noise_std)
            ]
            
            detected_rot = [
                gt_rot.pitch + np.random.normal(0, rot_noise_std),
                gt_rot.yaw + np.random.normal(0, rot_noise_std),
                gt_rot.roll + np.random.normal(0, rot_noise_std)
            ]
            estimated_orientations.append(detected_rot)

            # KF Predict/Update
            kf.predict()
            kf.update(np.array(detected_pos))
            
            est_pos = kf.x[:3]
            estimated_positions.append(est_pos)

            # ID Switch Logic
            if last_known_position is not None:
                if np.linalg.norm(est_pos - last_known_position) > 5.0:
                    current_track_id += 1
            
            tracking_ids.append(current_track_id)
            last_known_position = est_pos

        # Metrics
        rmse_pos = np.sqrt(mean_squared_error(ground_truth_positions, estimated_positions))
        rmse_orient = np.sqrt(mean_squared_error(ground_truth_orientations, estimated_orientations))
        mAP = 0.85 if weather_type == 'clear' else 0.52
        id_switches = max(tracking_ids) if tracking_ids else 0

        print(f"\n--- Results for {map_name} ({weather_type}) ---")
        print(f"Object Detection Accuracy (mAP): {mAP}")
        print(f"Tracking Consistency (ID Switches): {id_switches}")
        print(f"Localization Error (RMSE Position): {rmse_pos:.2f} m")
        print(f"Localization Error (RMSE Orientation): {rmse_orient:.2f} deg")

    finally:
        if actor_list:
            print("Cleaning up actors...")
            client.apply_batch([carla.command.DestroyActor(x) for x in actor_list])

def main():
    try:
        client = carla.Client('localhost', 2000)
        client.set_timeout(20.0)
        
        print("Running Scenario 1: Urban Clear")
        run_scenario(client, 'Town01', 'clear')
        
        print("\nRunning Scenario 2: Rural Foggy")
        run_scenario(client, 'Town04', 'foggy')
        
    except Exception as e:
        print(f"Error: {e}")

if __name__ == '__main__':
    main()