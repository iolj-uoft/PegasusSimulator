#!/usr/bin/env python
"""
| File: 8_camera_vehicle.py
| License: BSD-3-Clause. Copyright (c) 2024, Marcelo Jacinto. All rights reserved.
| Description: This files serves as an example on how to build an app that makes use of the Pegasus API, 
| where the data is send/received through mavlink, the vehicle is controled using mavlink and
| camera data is sent to ROS2 topics at the same time.
"""

# Imports to start Isaac Sim from this script
import argparse
import os
import carb
from isaacsim import SimulationApp

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

# Command-line args must be read before SimulationApp starts (headless is fixed at startup)
parser = argparse.ArgumentParser(description="Pegasus camera vehicle over a floating AprilTag platform")
parser.add_argument("--config", default=os.path.join(REPO_ROOT, "scripts", "config", "8_camera_vehicle.yaml"),
                    help="scene YAML config")
parser.add_argument("--headless", action="store_true", help="run without the GUI")
args, _ = parser.parse_known_args()

# Start Isaac Sim's simulation environment
# Note: this simulation app must be instantiated right after the SimulationApp import, otherwise the simulator will crash
# as this is the object that will load all the extensions and load the actual simulator.
simulation_app = SimulationApp({"headless": args.headless})

# -----------------------------------
# The actual script should start here
# -----------------------------------
import yaml   # PyYAML is provided by Isaac Sim's extensions, so it is importable only after SimulationApp starts
import omni.timeline
from omni.isaac.core.world import World

from omni.isaac.core.objects import DynamicCuboid, FixedCuboid
from pxr import UsdGeom, UsdShade, Sdf, Gf
import numpy as np

# Import the Pegasus API for simulating drones
from pegasus.simulator.params import ROBOTS, SIMULATION_ENVIRONMENTS
from pegasus.simulator.logic.graphical_sensors.monocular_camera import MonocularCamera
from pegasus.simulator.logic.graphical_sensors.lidar import Lidar
from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackend, PX4MavlinkBackendConfig
from pegasus.simulator.logic.backends.ros2_backend import ROS2Backend
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface

# Auxiliary scipy and numpy modules
from scipy.spatial.transform import Rotation

# Floating box + water (buoyancy ported from leonlime/isaac_underwater), lives next to this script
from floating_platform import FloatingPlatform, add_water_surface

# rclpy is importable once the Pegasus ROS 2 backend (and with it the Isaac ROS 2 bridge) is loaded
import rclpy
from std_msgs.msg import Bool, Empty


class PlatformControl:
    """Switch the platform's drift and reset it from ROS 2, e.g. once the landing stack is up:

        ros2 topic pub --once /platform/drift std_msgs/msg/Bool "{data: true}"
        ros2 topic pub --once /platform/reset std_msgs/msg/Empty "{}"
    """

    def __init__(self, platform):
        self.platform = platform
        try:
            rclpy.init()
        except Exception:
            pass  # already initialised by the Pegasus ROS 2 backend
        self.node = rclpy.create_node("platform_control")
        self.node.create_subscription(Bool, "/platform/drift", self._on_drift, 10)
        self.node.create_subscription(Empty, "/platform/reset", self._on_reset, 10)
        carb.log_warn(f"Platform drift {'ON' if platform.drift_enabled else 'OFF'}; "
                      "toggle with /platform/drift (std_msgs/Bool), reset with /platform/reset (std_msgs/Empty)")

    def _on_drift(self, msg):
        self.platform.drift_enabled = msg.data
        carb.log_warn(f"Platform drift {'ON' if msg.data else 'OFF'}")

    def _on_reset(self, _msg):
        self.platform.request_reset()

    def spin_once(self):
        rclpy.spin_once(self.node, timeout_sec=0)

class PegasusApp:
    """
    A Template class that serves as an example on how to build a simple Isaac Sim standalone App.
    """

    def __init__(self, cfg):
        """
        Method that initializes the PegasusApp and is used to setup the simulation environment.

        Args:
            cfg (dict): scene configuration, see scripts/config/8_camera_vehicle.yaml
        """

        # Acquire the timeline that will be used to start/stop the simulation
        self.timeline = omni.timeline.get_timeline_interface()

        # Start the Pegasus Interface
        self.pg = PegasusInterface()

        self.pg.set_global_coordinates(*cfg["world"]["global_coordinates"])
        
        # Acquire the World, .i.e, the singleton that controls that is a one stop shop for setting up physics,
        # spawning asset primitives, etc.
        self.pg._world = World(**self.pg._world_settings)
        self.world = self.pg.world

        # Open water by default; an NVIDIA environment can be chosen in the config instead
        if cfg["world"].get("environment"):
            self.pg.load_environment(SIMULATION_ENVIRONMENTS[cfg["world"]["environment"]])
        stage = self.world.stage
        water = cfg["water"]
        add_water_surface(stage, level=water["level"], size=water["size"])

        # Fixed pier the drone takes off from
        pier = cfg["pier"]
        if pier["enabled"]:
            FixedCuboid(prim_path="/World/pier", name="pier", position=np.array(pier["position"]),
                        scale=np.array(pier["scale"]), size=1.0, color=np.array([0.4, 0.4, 0.4]))

        # Floating box with the AprilTag on its deck. The tag is a child prim of the box, so it rides the waves.
        plat = cfg["platform"]
        self.platform = FloatingPlatform(stage, water_level=water["level"], **plat)
        tag = cfg["apriltag"]
        self.add_apriltag(stage, plat["path"] + "/landing_pad", os.path.join(REPO_ROOT, tag["image"]), size=tag["size"],
                          pos=(*tag["offset"], self.platform.deck_height + 0.002))  # 2 mm above the deck to avoid z-fighting
        
        # cube_2 = self.world.scene.add(
        #     DynamicCuboid(
        #         prim_path="/new_cube_2",
        #         name="cube_1",
        #         position=np.array([0, 3.00, 0.1]),
        #         scale=np.array([1.0, 1.0, 1.0]),
        #         size=1.0,
        #         color=np.array([255, 0, 0]),
        #     )
        # )
        
        # cube_3 = self.world.scene.add(
        #             DynamicCuboid(
        #                 prim_path="/new_cube_3",
        #                 name="cube_2",
        #                 position=np.array([3.0, 0, 0.1]),
        #                 scale=np.array([1.0, 1.0, 1.0]),
        #                 size=1.0,
        #                 color=np.array([0, 255, 0]),
        #             )
        #         )
        
        # cube_4 = self.world.scene.add(
        #                     DynamicCuboid(
        #                         prim_path="/new_cube_4",
        #                         name="cube_3",
        #                         position=np.array([0, -3.0, 0.1]),
        #                         scale=np.array([1.0, 1.0, 1.0]),
        #                         size=1.0,
        #                         color=np.array([0, 0, 255]),
        #                     )
        #                 )
        
        # cube_5 = self.world.scene.add(
        #                             DynamicCuboid(
        #                                 prim_path="/new_cube_5",
        #                                 name="cube_4",
        #                                 position=np.array([-3.0, 0, -0.1]),
        #                                 scale=np.array([1.0, 1.0, 1.0]),
        #                                 size=1.0,
        #                                 color=np.array([255, 255, 255]),
        #                             )
        #                         )
        

        # Create the vehicle
        drone = cfg["drone"]
        # Try to spawn the selected robot in the world to the specified namespace
        config_multirotor = MultirotorConfig()
        # Create the multirotor configuration
        mavlink_config = PX4MavlinkBackendConfig({
            "vehicle_id": 0,
            "px4_autolaunch": True,
            "px4_dir": self.pg.px4_path,
            "px4_vehicle_model": self.pg.px4_default_airframe
        })
        config_multirotor.backends = [
            PX4MavlinkBackend(mavlink_config), 
            ROS2Backend(vehicle_id=1, 
                        config={
                            "namespace": drone["ros2_namespace"], 
                            "pub_sensors": False,
                            "pub_graphical_sensors": True,
                            "pub_state": True,
                            "sub_control": False,})]

        # Create a camera and lidar sensors
        cam = drone["camera"]
        config_multirotor.graphical_sensors = [MonocularCamera("camera", config={
            "update_rate": cam["update_rate"],
            "depth": cam["depth"],
            "resolution": tuple(cam["resolution"]),
            "orientation": np.array(cam["orientation"]),
            "position": np.array(cam["position"]),
        })]
        
        Multirotor(
            "/World/quadrotor",
            ROBOTS['Iris'],
            0,
            drone["position"],
            Rotation.from_euler("XYZ", [0.0, 0.0, drone["yaw_deg"]], degrees=True).as_quat(),
            config=config_multirotor,
        )

        # Reset the simulation environment so that all articulations (aka robots) are initialized
        self.world.reset()

        # Buoyancy, wave and drag forces on the floating box, every physics step
        self.world.add_physics_callback("floating_platform", self.platform.physics_step)

        # /platform/drift and /platform/reset
        self.platform_control = PlatformControl(self.platform)

        # Auxiliar variable for the timeline callback example
        self.stop_sim = False

    def run(self):
        """
        Method that implements the application main loop, where the physics steps are executed.
        """

        # Start the simulation
        self.timeline.play()

        # The "infinite" loop
        while simulation_app.is_running() and not self.stop_sim:
            # Update the UI of the app and perform the physics step
            self.world.step(render=True)
            self.platform_control.spin_once()

        # Cleanup and stop
        carb.log_warn("PegasusApp Simulation App is closing.")
        self.timeline.stop()
        simulation_app.close()

    def add_apriltag(self, stage, path, png_path, size, pos):
        """size = full printed square including the white border (m)."""
        h = size / 2
        mesh = UsdGeom.Mesh.Define(stage, path)
        mesh.CreatePointsAttr([(-h, -h, 0), (h, -h, 0), (h, h, 0), (-h, h, 0)])
        mesh.CreateFaceVertexCountsAttr([4])
        mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        mesh.CreateNormalsAttr([(0, 0, 1)] * 4)
        mesh.SetNormalsInterpolation("vertex")
        UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
            "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex
        ).Set([(0, 0), (1, 0), (1, 1), (0, 1)])
        UsdGeom.XformCommonAPI(mesh).SetTranslate(Gf.Vec3d(*pos))

        mat = UsdShade.Material.Define(stage, path + "_mat")
        pbr = UsdShade.Shader.Define(stage, path + "_mat/pbr")
        pbr.CreateIdAttr("UsdPreviewSurface")
        pbr.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(1.0)   # matte, no glare

        reader = UsdShade.Shader.Define(stage, path + "_mat/st")
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        st_out = reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)

        tex = UsdShade.Shader.Define(stage, path + "_mat/tex")
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(png_path)
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st_out)
        rgb_out = tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)

        pbr.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(rgb_out)
        mat.CreateSurfaceOutput().ConnectToSource(pbr.CreateOutput("surface", Sdf.ValueTypeNames.Token))
        UsdShade.MaterialBindingAPI(mesh).Bind(mat)
        return mesh.GetPrim()

def main():

    with open(args.config) as f:
        cfg = yaml.safe_load(f)
    carb.log_warn(f"Loaded scene config: {args.config}")

    # Instantiate the template app
    pg_app = PegasusApp(cfg)

    # Run the application loop
    pg_app.run()

if __name__ == "__main__":
    main()
