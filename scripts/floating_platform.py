"""
| File: floating_platform.py
| Description: A floating box (USV / landing-pad stand-in) on a simple wavy water surface.
|
| Buoyancy model adapted from leonlime/isaac_underwater (MIT License, Copyright (c) Leonardo Lima),
| scripts/buoyancy_forces.py + scripts/damping.py. Differences from the original:
|   * runs as a World physics callback instead of OmniGraph Script Nodes (no script-node opt-in,
|     no relative script paths, works the same on Isaac Sim 4.5 and 5.x)
|   * uses SI units (water density 1000 kg/m^3) instead of the toy density of 1
|   * buoyancy and drag are applied at a grid of points on the hull bottom, so the box gets
|     restoring roll/pitch torques and rocks on the waves
|   * the "current" is a force on the box only, instead of tilting global gravity (which would
|     also push the drone)
"""

import numpy as np
import carb
from pxr import Gf, UsdGeom, UsdLux, UsdPhysics, UsdShade, Sdf
from omni.isaac.dynamic_control import _dynamic_control
from scipy.spatial.transform import Rotation


class FloatingPlatform:

    def __init__(
        self,
        stage,
        path="/World/usv",
        position=(2.0, 0.0),
        size=(1.0, 1.0, 0.3),        # hull length x width x height (m)
        mass=120.0,                  # kg -> draft = mass / (rho * L * W) = 0.12 m
        water_level=0.0,             # mean water height (m)
        wave_amplitude=0.05,         # m
        wave_length=6.0,             # m
        wave_period=3.0,             # s
        wave_direction_deg=0.0,      # direction the waves travel to, in the XY plane
        current=(0.0, 0.0),          # constant horizontal force on the hull (N), simple drift
        drift_enabled=True,          # apply the current; switch at runtime with .drift_enabled
        drag_coeff=(60.0, 60.0, 160.0),  # linear drag per sample point (N per m/s), x/y/z
        grid=3,                      # grid x grid buoyancy sample points on the hull bottom
        water_density=1000.0,
    ):
        self.path = path
        self.L, self.W, self.H = size
        self.mass = mass
        self.water_level = water_level
        self.amp = wave_amplitude
        self.k = 2.0 * np.pi / wave_length
        self.omega = 2.0 * np.pi / wave_period
        d = np.radians(wave_direction_deg)
        self.wave_dir = np.array([np.cos(d), np.sin(d)])
        self.current = np.array([current[0], current[1], 0.0])
        self.drift_enabled = bool(drift_enabled)
        self._reset_requested = False
        self.drag = np.array(drag_coeff)
        self.rho = water_density
        self.g = 9.81
        self.time = 0.0

        # Sample points on the hull bottom (body frame) and the area each represents
        xs = (np.arange(grid) + 0.5) / grid * self.L - self.L / 2
        ys = (np.arange(grid) + 0.5) / grid * self.W - self.W / 2
        self.points_body = np.array([[x, y, -self.H / 2] for x in xs for y in ys])
        self.area_per_point = self.L * self.W / (grid * grid)

        # Start floating at equilibrium draft so it does not drop in
        draft = min(self.mass / (self.rho * self.L * self.W), self.H)
        z0 = water_level - self.H / 2 + draft
        self._start_pos = (float(position[0]), float(position[1]), float(z0))
        self._build(stage, self._start_pos)

        self._dc = None
        self._rb = _dynamic_control.INVALID_HANDLE

    # ------------------------------------------------------------------ scene
    def _build(self, stage, pos):
        # Rigid body root (unscaled Xform, so children such as the AprilTag keep their real size)
        root = UsdGeom.Xform.Define(stage, self.path)
        root.AddTranslateOp().Set(Gf.Vec3d(*pos))
        root.AddOrientOp().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
        UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(self.mass)

        # Hull: visual + collision
        hull = UsdGeom.Cube.Define(stage, self.path + "/hull")
        hull.CreateSizeAttr(1.0)
        hull.AddScaleOp().Set(Gf.Vec3f(self.L, self.W, self.H))
        hull.CreateDisplayColorAttr([(0.9, 0.45, 0.1)])
        UsdPhysics.CollisionAPI.Apply(hull.GetPrim())

    @property
    def deck_height(self):
        """z of the top face, in the platform's own frame (use it to mount things on the deck)."""
        return self.H / 2

    # --------------------------------------------------------------- physics
    def water_height(self, x, y, t):
        phase = self.k * (self.wave_dir[0] * x + self.wave_dir[1] * y) - self.omega * t
        return self.water_level + self.amp * np.sin(phase)

    def request_reset(self):
        """Move the box back to its start pose with zero velocity on the next physics step."""
        self._reset_requested = True

    def _reset_pose(self):
        tf = _dynamic_control.Transform(self._start_pos, (0.0, 0.0, 0.0, 1.0))
        self._dc.set_rigid_body_pose(self._rb, tf)
        self._dc.set_rigid_body_linear_velocity(self._rb, carb._carb.Float3(0.0, 0.0, 0.0))
        self._dc.set_rigid_body_angular_velocity(self._rb, carb._carb.Float3(0.0, 0.0, 0.0))
        carb.log_warn(f"Floating platform reset to {self._start_pos}")

    def physics_step(self, dt):
        self.time += dt

        if self._dc is None:
            self._dc = _dynamic_control.acquire_dynamic_control_interface()
        if self._rb == _dynamic_control.INVALID_HANDLE:
            self._rb = self._dc.get_rigid_body(self.path)
            if self._rb == _dynamic_control.INVALID_HANDLE:
                return  # physics not ready yet

        if self._reset_requested:
            self._reset_requested = False
            try:
                self._reset_pose()
            except Exception as e:  # keep the sim running if the API differs on this Isaac version
                carb.log_error(f"Floating platform reset failed: {e}")
            return

        pose = self._dc.get_rigid_body_pose(self._rb)
        p = np.array([pose.p.x, pose.p.y, pose.p.z])
        R = Rotation.from_quat([pose.r.x, pose.r.y, pose.r.z, pose.r.w])
        v = self._dc.get_rigid_body_linear_velocity(self._rb)
        w = self._dc.get_rigid_body_angular_velocity(self._rb)
        v = np.array([v.x, v.y, v.z])
        w = np.array([w.x, w.y, w.z])

        up = R.apply([0.0, 0.0, 1.0])
        submerged_total = 0.0
        for pb in self.points_body:
            r = R.apply(pb)
            pw = p + r
            # depth of this hull column below the surface, measured along the hull's up axis
            depth = (self.water_height(pw[0], pw[1], self.time) - pw[2]) / max(up[2], 1e-3)
            depth = np.clip(depth, 0.0, self.H)
            if depth <= 0.0:
                continue
            frac = depth / self.H
            submerged_total += frac

            buoy = np.array([0.0, 0.0, self.rho * self.g * self.area_per_point * depth])
            v_point = v + np.cross(w, r)
            drag = -self.drag * v_point * frac
            force = buoy + drag
            # apply at the centre of the submerged part of the column
            at = pw + up * depth / 2
            self._dc.apply_body_force(self._rb, carb._carb.Float3(*force), carb._carb.Float3(*at), True)

        if self.drift_enabled and submerged_total > 0.0:
            f = self.current * submerged_total / len(self.points_body)
            self._dc.apply_body_force(self._rb, carb._carb.Float3(*f), carb._carb.Float3(*p), True)


def add_water_surface(stage, path="/World/water", level=0.0, size=200.0):
    """Visual-only water plane (no collision), plus lights, since no NVIDIA environment is loaded."""
    h = size / 2
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([(-h, -h, level), (h, -h, level), (h, h, level), (-h, h, level)])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateNormalsAttr([(0, 0, 1)] * 4)
    mesh.SetNormalsInterpolation("vertex")

    mat = UsdShade.Material.Define(stage, path + "_mat")
    pbr = UsdShade.Shader.Define(stage, path + "_mat/pbr")
    pbr.CreateIdAttr("UsdPreviewSurface")
    pbr.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.05, 0.2, 0.35))
    pbr.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.3)
    mat.CreateSurfaceOutput().ConnectToSource(pbr.CreateOutput("surface", Sdf.ValueTypeNames.Token))
    UsdShade.MaterialBindingAPI(mesh).Bind(mat)

    dome = UsdLux.DomeLight.Define(stage, "/World/sky_light")
    dome.CreateIntensityAttr(800.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/sun")
    sun.CreateIntensityAttr(3000.0)
    sun.CreateAngleAttr(0.5)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-30.0, 20.0, 0.0))
