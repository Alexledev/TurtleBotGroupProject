
#!/usr/bin/env python3

import os
import math
import yaml
import time
import threading

import rclpy

from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor

from tf2_ros import Buffer, TransformListener
from nav2_simple_commander.robot_navigator import BasicNavigator
from geometry_msgs.msg import PoseStamped


LOCATION_FILE = os.path.expanduser(
    "~/nav2_location_manager/locations.yaml"
)


class LocationManager:

    def __init__(self):
        rclpy.init()

        # Nav2 navigator
        self.navigator = BasicNavigator()

        # Dedicated TF node
        self.tfNode = Node("location_manager_tf")

        self.tfBuffer = Buffer()

        self.tfListener = TransformListener(
            self.tfBuffer,
            self.tfNode
        )

        # Dedicated executor for TF
        self.tfExecutor = SingleThreadedExecutor()
        self.tfExecutor.add_node(self.tfNode)

        # Background TF thread
        self.tfThread = threading.Thread(
            target=self.tfExecutor.spin,
            daemon=True
        )

        self.tfThread.start()

        print("Location Manager initialized.")


    def getCurrentPose(self):
        try:
            timeout = 5.0
            startTime = time.monotonic()

            # Wait for TF to become available
            while True:

                if self.tfBuffer.can_transform("map", "base_footprint", rclpy.time.Time()):
                    break

                if time.monotonic() - startTime >= timeout:
                    print("Timed out waiting for "
                        "map -> base_footprint.")
                    return None

                time.sleep(0.1)

            # Get latest transform
            transform = self.tfBuffer.lookup_transform("map", "base_footprint", rclpy.time.Time())

            translation = transform.transform.translation
            rotation = transform.transform.rotation

            # Quaternion to yaw
            yaw = math.atan2(
                2.0 * (
                    rotation.w * rotation.z
                    + rotation.x * rotation.y
                ),
                1.0 - 2.0 * (
                    rotation.y ** 2
                    + rotation.z ** 2
                )
            )

            pose = {
                "x": translation.x,
                "y": translation.y,
                "yaw": yaw
            }

            print(
                f"\nCurrent TF pose:"
                f"\nX:   {pose['x']:.3f} m"
                f"\nY:   {pose['y']:.3f} m"
                f"\nYaw: {pose['yaw']:.3f} rad"
            )

            return pose

        except Exception as e:
            print(f"Unable to get current pose: {e}")
            return None


    def loadLocations(self):

        if not os.path.exists(LOCATION_FILE):
            return {}

        try:
            with open(LOCATION_FILE, "r") as file:
                data = yaml.safe_load(file) or {}

            return data.get("locations", {})

        except Exception as e:
            print(f"Error loading locations: {e}")
            return {}


    def saveLocations(self, locations):

        os.makedirs(
            os.path.dirname(LOCATION_FILE),
            exist_ok=True
        )

        try:
            with open(LOCATION_FILE, "w") as file:
                yaml.safe_dump({"locations": locations}, file, sort_keys=False)

        except Exception as e:
            print(f"Error saving locations: {e}")


    def saveCurrentLocation(self):
        name = input("\nEnter location name: ").strip()

        if not name:
            print("Invalid location name.")
            return

        # Retrieve current TF pose
        pose = self.getCurrentPose()

        if pose is None:
            print("TF pose is not available.")
            return

        locations = self.loadLocations()

        # Add or overwrite location
        locations[name] = pose

        self.saveLocations(locations)

        print(f"\nSaved location: {name}")
        print(f"X: {pose['x']:.3f} m")
        print(f"Y: {pose['y']:.3f} m")
        print(f"Yaw: {pose['yaw']:.3f} rad")

    def navigateToLocation(self):

        locations = self.loadLocations()

        if not locations:
            print("\nNo saved locations.")
            return

        print("\n=== Saved Locations ===")

        for name in locations:
            print(f"- {name}")

        name = input("\nEnter destination name: ").strip()

        if name not in locations:
            print("Location not found.")
            return

        location = locations[name]

        # Create navigation goal
        goal = PoseStamped()

        goal.header.frame_id = "map"
        goal.header.stamp = (
            self.navigator.get_clock().now().to_msg()
        )

        goal.pose.position.x = float(location["x"])
        goal.pose.position.y = float(location["y"])
        goal.pose.position.z = 0.0

        yaw = float(location["yaw"])

        goal.pose.orientation.x = 0.0
        goal.pose.orientation.y = 0.0
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)

        print(f"\nNavigating to {name}...")

        # Send goal to Nav2
        self.navigator.goToPose(goal)

        # Monitor navigation
        while not self.navigator.isTaskComplete():
            feedback = self.navigator.getFeedback()

            if feedback is not None:
                distance = feedback.distance_remaining
                print(f"\rDistance remaining: {distance:.2f} m", end="", flush=True)

        # Navigation completed
        result = self.navigator.getResult()

        print("\n")
        print(f"Navigation result: {result}")


    def showLocations(self):

        locations = self.loadLocations()

        print("\n=== Saved Locations ===")

        if not locations:
            print("No saved locations.")
            return

        for name, pose in locations.items():

            print(
                f"{name}: "
                f"x={pose['x']:.3f}, "
                f"y={pose['y']:.3f}, "
                f"yaw={pose['yaw']:.3f}"
            )

    def run(self):

        try:

            while rclpy.ok():

                print("\n==========================")
                print("     LOCATION MANAGER")
                print("==========================")
                print("1. Save current location")
                print("2. Go to saved location")
                print("3. Show saved locations")
                print("4. Exit")

                choice = input("\nSelect option: ").strip()

                if choice == "1":
                    self.saveCurrentLocation()
                elif choice == "2":
                    self.navigateToLocation()
                elif choice == "3":
                    self.showLocations()
                elif choice == "4":
                    break
                else:
                    print("Invalid option.")

        except KeyboardInterrupt:

            pass

        finally:

            self.shutdown()


    def shutdown(self):

        print("\nShutting down Location Manager...")

        # Stop TF executor
        self.tfExecutor.shutdown()

        # Wait for TF thread
        if self.tfThread.is_alive():
            self.tfThread.join(timeout=2.0)

        # Destroy nodes
        self.tfNode.destroy_node()
        self.navigator.destroy_node()

        # Shutdown ROS
        if rclpy.ok():
            rclpy.shutdown()

        print("Shutdown complete.")



def main():

    manager = LocationManager()
    manager.run()


if __name__ == "__main__":
    main()
