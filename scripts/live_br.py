"""Live competition ramp dashboard. ROS mode starts RViz on a separate simulation domain."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from physim.integrated_loop import load_route, run_integrated
from physim.br_display import Panel
from physim.br_stream import BRStream

RAMP = ROOT/"meic_livo/ros/meic_livo/config/ramp.nuwa_v4_field_red.yaml"


class ExitWindow(Exception):
    pass


class Window:
    def __init__(self, panel):
        import tkinter as tk
        from PIL import ImageTk
        self.tk, self.ImageTk = tk, ImageTk
        self.panel = panel
        self.root = r = tk.Tk()
        r.title("MEIC   |   BR 仿真调试")
        r.configure(bg="#09121e")
        r.geometry(f"{min(1280,r.winfo_screenwidth()-40)}x{min(860,r.winfo_screenheight()-90)}")
        self.paused,self.step,self.closed = True,False,False
        self.image = None
        bar = tk.Frame(r,bg="#122234")
        bar.pack(side="bottom",fill="x")
        self.label = tk.Label(r,bg="#09121e",fg="white",text="正在加载场地和车辆…")
        self.label.pack(fill="both",expand=True)
        self.play = tk.StringVar(value="运行  Space")
        for name,fn in [(None,self.toggle),("单步  N",self.once),("视角  V",self.view),
                        ("左转",lambda:self.rotate(-15)),("右转",lambda:self.rotate(15)),
                        ("拉近",lambda:self.zoom(.8)),("拉远",lambda:self.zoom(1.25)),
                        ("截图  S",self.save),("退出",self.quit)]:
            tk.Button(bar,text=name or "",textvariable=self.play if not name else "",
                      command=fn,bg="#1b3449",fg="white",relief="flat",padx=9,pady=6,
                      takefocus=False).pack(side="left",padx=2,pady=4)
        self.status = tk.StringVar(value="暂停")
        tk.Label(bar,textvariable=self.status,fg="#55e6bd",bg="#122234").pack(side="right")
        for key,fn in [("<space>",self.toggle),("n",self.once),("v",self.view),
                       ("s",self.save),("<Escape>",self.quit)]:
            r.bind(key,lambda event,fn=fn: fn())
        r.protocol("WM_DELETE_WINDOW",self.quit)
        r.update()

    def quit(self):
        self.closed=True

    def toggle(self):
        self.paused = not self.paused
        self.step=False
        self.play.set("运行  Space" if self.paused else "暂停  Space")

    def once(self):
        if not self.paused:
            self.toggle()
        self.step=True

    def view(self):
        self.panel.mode = (self.panel.mode+1)%3
        self.refresh()

    def rotate(self,amount):
        self.panel.mode=0
        self.panel.orbit+=amount
        self.refresh()

    def zoom(self,factor):
        self.panel.mode=0
        self.panel.distance=max(.8,min(10.,factor*self.panel.distance))
        self.refresh()

    def save(self):
        if self.image is not None:
            path = Path(f"br_{time.time_ns()}.png")
            self.image.save(path)
            print(path.resolve(),flush=True)

    def refresh(self):
        if self.image is not None:
            self.show(self.frame,self.ns)

    def show(self,f,ns):
        self.frame,self.ns=f,ns
        self.image = self.panel.draw(f,ns)
        self.resize()

    def resize(self):
        self.size = self.label.winfo_width(),self.label.winfo_height()
        copy=self.image.copy()
        copy.thumbnail(self.size)
        self.photo=self.ImageTk.PhotoImage(copy)
        self.label.configure(image=self.photo,text="")

    def pump(self,ros,gui,terminal=""):
        while True:
            self.status.set(terminal or ("暂停" if self.paused else "运行中"))
            self.root.update()
            if self.closed:
                raise ExitWindow
            if self.size != (self.label.winfo_width(),self.label.winfo_height()):
                self.resize()
            if gui and gui.poll() is not None:
                raise RuntimeError("RViz exited. Use --sim-only to run without it.")
            if not terminal and (not self.paused or self.step):
                self.step=False
                return
            if ros:
                ros.idle()
            time.sleep(.025)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--direction",choices=("up","down"),default="up")
    p.add_argument("--seed",type=int,default=7)
    p.add_argument("--seconds",type=float,default=35.)
    p.add_argument("--sim-only",action="store_true")
    p.add_argument("--block",action="store_true",help="Add a fixed 350 mm obstacle on the ramp")
    p.add_argument("--judge",action="store_true",help="Publish actual base trajectory for isolated judging only")
    p.add_argument("--snapshot",type=Path)
    p.add_argument("--offset",type=float,default=0.)
    p.add_argument("--yaw",type=float,default=0.)
    args=p.parse_args()
    if not .05 <= args.seconds <= 60 or not abs(args.offset)<=.065 or not abs(args.yaw)<=.11:
        p.error("invalid time, lateral offset or yaw in radians")
    route=load_route(RAMP,args.direction,training=True)
    panel=Panel(route)
    ros=gui=window=result=None

    def receive(kind,ns,data):
        panel.receive(kind,ns,data)
        if ros:
            ros.source(kind,ns,data)

    stream=BRStream(receive)
    def tick(f):
        stream(f)
        if f["final"] or stream.ns%50000000:
            return
        if ros:
            ros.update(f,stream.ns)
        if args.snapshot:
            lateral = (route.axes @ (f["est"][:2]-route.origin[:2]))[1]
            panel.history.append((stream.ns,lateral))
        if window:
            window.show(f,stream.ns)
            window.pump(ros,gui)

    try:
        if not args.snapshot:
            window=Window(panel)
            if not args.sim_only:
                os.environ["ROS_DOMAIN_ID"]=os.getenv("BR_SIM_DOMAIN","99")
                from physim.live_paths import LivePaths
                ros=LivePaths(route,args.judge)
                gui=subprocess.Popen(["rviz2","-d",str(ROOT/"config/br_live.rviz"),
                                      "--ros-args","-p","use_sim_time:=true"])
        def capture(f):
            tick(f)
            if window and f["final"]:
                window.show(f,stream.ns)
                if ros and stream.ns%50000000:
                    ros.update(f,stream.ns)
            if args.snapshot and f["final"]:
                panel.draw(f,stream.ns).save(args.snapshot)
        result=run_integrated(world="competition",direction=args.direction,route_config=RAMP,
            max_time_s=args.seconds,seed=args.seed,spawn_lateral_m=args.offset,
            spawn_yaw_error_rad=args.yaw,record_every=1,record_callback=capture,debug_cells=True,ramp_block=args.block)
        print(result["outcome"],result["reason"],panel.counts,flush=True)
        if window:
            window.pump(ros,gui,result["outcome"]+" "+result["reason"])
        return 0 if result["outcome"]=="DONE" else 2
    except ExitWindow:
        if result is None:
            return 130
        return 0 if result["outcome"]=="DONE" else 2
    finally:
        if gui and gui.poll() is None:
            gui.terminate()
            try:
                gui.wait(timeout=4)
            except subprocess.TimeoutExpired:
                gui.kill()
                gui.wait()
        if ros:
            ros.source.close()
        panel.close()
        stream.close()
        if window:
            window.root.destroy()


if __name__=="__main__":
    sys.exit(main())
