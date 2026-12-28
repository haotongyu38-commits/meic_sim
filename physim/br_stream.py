"""Sample the BR physics loop. Only sensor payloads cross the sink boundary."""
import math
import mujoco as mj
import numpy as np

from .d455 import camera_config_for
from .sensor_extrinsics import load_sensor_extrinsics


class BRStream:
    def __init__(self, sink, rays=256):
        self.sink = sink
        self.ext = load_sensor_extrinsics()
        self.cam = camera_config_for(848, 480, self.ext)[1]
        self.rates = dict(camera=self.cam["hz"], imu=self.ext["imu"]["hz"], lidar=self.ext["lidar"]["hz"])
        self.renderer = None
        self.rays = rays
        self.packet = []
        self.index = 0
        self.start = None
        self.ns = 0

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def image(self, model, data):
        if self.renderer is None:
            self.renderer = mj.Renderer(model, height=480, width=848, max_geom=10000)
            self.opt = mj.MjvOption()
            self.opt.geomgroup[3] = 0
        r = self.renderer
        r.disable_depth_rendering()
        r.update_scene(data, camera=self.cam["mujoco_camera"], scene_option=self.opt)
        rgb = r.render().copy()
        r.enable_depth_rendering()
        r.update_scene(data, camera=self.cam["mujoco_camera"], scene_option=self.opt)
        depth = r.render()
        valid = (depth >= self.cam["near_m"]) & (depth <= self.cam["far_m"])
        mm = np.where(valid, np.rint(depth*1000), 0).astype("<u2")
        return dict(rgb=rgb, depth_mm=mm,
                    K=np.array([self.cam[k] for k in ("fx", "fy", "cx", "cy")]))

    def sweep(self, m, d):
        # One instantaneous subscan per physics step. Approximate angular pattern.
        i = np.arange(self.index, self.index+self.rays)
        self.index += self.rays
        az = i * (math.pi * (3-math.sqrt(5)))
        el = np.deg2rad(-7 + 59*((i*math.sqrt(2)) % 1))
        v = np.column_stack((np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), np.sin(el)))
        site = d.site("lidar_link")
        world = v @ site.xmat.reshape(3, 3).T
        dist = np.empty(self.rays)
        ids = np.empty(self.rays, np.int32)
        near, far = self.ext["lidar"]["range_m"]
        mj.mj_multiRay(m, d, site.xpos, world.ravel(), np.array([1,1,0,1,0,0], np.uint8),
                       1, m.body("base").id, ids, dist, None, self.rays, far)
        keep = (dist >= near) & (dist <= far)
        self.packet.append((self.ns, (v[keep]*dist[keep,None]).astype(np.float32)))

    def __call__(self, frame):
        if frame["final"]:
            return
        m, d = frame["model"], frame["data"]
        if self.start is None:
            self.start = d.time - m.opt.timestep
        elapsed = d.time-self.start
        ns = round(elapsed*1e9)
        if ns-self.ns != round(m.opt.timestep*1e9):
            raise ValueError("BRStream requires every physics step and one episode")
        previous, self.ns = self.ns, ns
        self.sink("clock", ns, {})
        self.sweep(m, d)
        for sensor, hz in self.rates.items():
            if (previous*hz)//10**9 == (ns*hz)//10**9:
                continue
            if sensor == "camera":
                payload = self.image(m, d)
            elif sensor == "imu":
                payload = {key: d.sensor("imu_"+key).data.copy() for key in ("gyro","accel")}
            else:
                first = self.packet[0][0]
                payload = dict(xyz=np.vstack([v for _,v in self.packet]),
                               offset_ns=np.concatenate([np.full(len(v), t-first, np.uint32)
                                                         for t,v in self.packet]))
                self.packet.clear()
                self.sink("lidar", first, payload)
                continue
            self.sink(sensor, ns, payload)
