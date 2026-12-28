"""Read-only MuJoCo dashboard. No display is needed for PNG regression tests."""
from functools import lru_cache
from pathlib import Path
import math
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from .competition import scene_option

BG, PANEL, TEXT, MUTED = "#09121e", "#122234", "#edf5ff", "#abc2d6"
GREEN, ORANGE, BLUE = "#55e6bd", "#ffb459", "#79bfff"


@lru_cache(None)
def font(size):
    for file in ("NotoSansCJK-Regular.ttc","NotoSerifCJK-Regular.ttc"):
        path = Path("/usr/share/fonts/opentype/noto")/file
        if path.exists():
            return ImageFont.truetype(str(path),size,index=2)
    return ImageFont.truetype("DejaVuSans.ttf",size)


REASONS = {
    "side_clearance":"侧向余量低于 100 mm，禁止进入",
    "unknown_support":"前方地面证据不足",
    "step_drop_obstacle":"检测到落差或障碍",
    "cloud_timeout":"地形扫描超时",
    "off_centre":"偏离坡道中线",
    "alignment_failed":"坡前对正失败",
    "grade_mismatch":"姿态与坡度不符",
    "slip_or_overspeed":"疑似打滑或超速",
    "cross_slope":"横向高差过大",
    "abrupt_grade":"纵向坡度突变",
    "not_ready":"等待下位机就绪",
    "outside_staging_pose":"未到达坡前准备区",
    "pose_timeout":"位姿超时",
    "pose_jump":"位姿跳变",
}


class Panel:
    def __init__(self, route):
        self.route = route
        self.renderer = None
        self.mode = 0
        self.distance = 2.5
        self.orbit = 48.
        self.tilt = -27.
        self.sensors = {}
        self.counts = dict(camera=0,lidar=0,imu=0)
        self.history = []

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def receive(self, kind, stamp, payload):
        if kind in self.counts:
            self.sensors[kind] = payload
            self.counts[kind] += 1

    def scene(self, f):
        if self.renderer is None:
            self.renderer = mj.Renderer(f["model"], height=480,width=848,max_geom=10000)
        cam = mj.MjvCamera()
        mj.mjv_defaultCamera(cam)
        cam.lookat[:] = [f["x"],f["y"],f["z"]+.29]
        cam.azimuth = math.degrees(self.route.heading)+self.orbit
        cam.elevation, cam.distance = self.tilt,self.distance
        if self.mode == 1:
            cam.elevation,cam.distance = -89.,4.6
        if self.mode == 2:
            cam.lookat[:] = [0.,0.,.35]
            cam.azimuth,cam.elevation,cam.distance = 90.,-89.,15.
        self.renderer.update_scene(f["data"],camera=cam,scene_option=scene_option())
        return Image.fromarray(self.renderer.render())

    def draw(self, f, ns):
        img = Image.new("RGB",(1280,800),BG)
        d = ImageDraw.Draw(img)
        def text(x,y,s,color=TEXT,size=17):
            d.text((x,y),s,font=font(size),fill=color)
        for x,y,w,h in [(12,58,848,480),(872,58,396,234),(872,304,396,234),
                        (12,550,420,238),(444,550,416,238),(872,550,396,238)]:
            d.rounded_rectangle((x,y,x+w,y+h),9,fill=PANEL)
        text(16,10,"MEIC   /   BR    •    " + ("下坡" if self.route.down else "上坡"),GREEN,23)
        text(307,13,f'{ns*1e-9:07.3f} s     {f["phase"]}    {f["ctrl_reason"]}',ORANGE,18)
        text(875,15,"   ".join(f"{k.upper()}  {v}" for k,v in self.counts.items()),MUTED,15)
        img.paste(self.scene(f),(12,58))
        cam = self.sensors.get("camera")
        if cam is not None:
            img.paste(Image.fromarray(cam["rgb"]).resize((396,224)),(872,63))
            z = cam["depth_mm"][::2,::2].astype(float)/8000.
            c = np.stack([1-z,1-abs(2*z-1),z],axis=2)
            c[z==0]=0
            img.paste(Image.fromarray((255*c).astype(np.uint8)).resize((396,224)),(872,309))
        for x,y,s in [(24,70,["跟车视角","车顶视角","全场俯视"][self.mode]),
                      (880,70,"D455  RGB"),(880,316,"深度   红近 / 蓝远")]:
            d.rounded_rectangle((x,y,x+167,y+32),6,fill=BG)
            text(x+8,y+3,s)
        support = f.get("support_window")
        if support:
            cells=support["cells"]
            d.rounded_rectangle((623,74,844,164+10*len(cells)),8,fill=BG)
            text(635,80,"通行检查   车头 ↑",TEXT,16)
            colors=("#e2a63d","#43ccb1","#fd525e")
            for i,row in enumerate(reversed(cells)):
                for j,status in enumerate(reversed(row)):
                    x,y=637+j*24,115+i*10
                    d.rectangle((x,y,x+20,y+7),fill=colors[status])
            y=122+10*len(cells)
            if support["entry_blocked"] or support["stale"]:
                text(637,y,"入口异常" if support["entry_blocked"] else "扫描过期",colors[2],16)
            else:
                for j,name in enumerate(("未知","支撑","危险")):
                    text(640+68*j,y,name,colors[j],15)
        if f["ctrl_reason"]:
            d.rounded_rectangle((25,475,565,523),7,fill=BG)
            text(38,483,REASONS.get(f["ctrl_reason"],f["ctrl_reason"]),ORANGE,19)
        text(28,561,"底盘与机构   /   MEIC",GREEN,19)
        vx,vy,wz = f["mcu_output"]
        margin = f["clearance_m"]
        s,lateral = self.route.axes @ (np.array(f["est"][:2])-self.route.origin[:2])
        joint = lambda key: float(f["data"].joint(key+"_joint").qpos[0])
        rows = [f"指令   X {vx:+.3f}    Y {vy:+.3f}  m/s",
                f'车速   {f["speed"]:.3f} m/s     ACK  {f["mcu_ack"]}',
                f"里程   {s:+.3f} m      偏移  {lateral*1000:+.1f} mm",
                "侧向安全余量   "+("--" if margin is None else f"{margin*1000:.1f} mm"),
                f'升降  {joint("lift"):.3f} m    腕部  {math.degrees(joint("wrist")):.1f}°',
                f'丝杆  L {joint("climb_left"):.3f}   R {joint("climb_right"):.3f} m']
        for i,row in enumerate(rows):
            text(28,600+i*29,row,ORANGE if i==3 else TEXT)
        text(461,561,"中线偏差   /   最近 5 秒",GREEN,19)
        if not self.history or ns!=self.history[-1][0]:
            self.history.append((ns,lateral))
        self.history = [(t,y) for t,y in self.history if ns-t<=5e9]
        for v in (60,30,0,-30,-60):
            y = 687-v
            text(460,y-12,f"{v:+}",MUTED,14)
            d.line((502,y,839,y),fill=MUTED if v==0 else "#294055")
        line = [(839-(ns-t)/5e9*337,687-np.clip(y*1000,-70,70)) for t,y in self.history]
        if len(line)>1:
            d.line(line,fill=BLUE,width=3)
        text(510,754,"轮速 + IMU 估计     单位 mm",MUTED,15)
        cloud = self.sensors.get("lidar")
        text(889,561,"激光雷达   /   车头向上",GREEN,19)
        for i in range(-2,3):
            d.ellipse((1070-abs(i)*40,688-abs(i)*40,1070+abs(i)*40,688+abs(i)*40),outline="#304a60")
        if cloud is not None:
            xy = np.rint([1070,688]-20*cloud["xyz"][:,[1,0]]).astype(int)
            valid = (np.abs(xy-[1070,688])<[185,84]).all(axis=1)
            d.point(xy[valid].flatten().tolist(),fill=GREEN)
            text(892,752,f'{len(xy)} pts',MUTED,14)
        d.polygon([(1070,680),(1065,693),(1075,693)],fill=ORANGE)
        return img
