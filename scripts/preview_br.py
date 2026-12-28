"""Render the recorded sensor stream without simulator access."""
import json
from pathlib import Path
import subprocess
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from replay_br import replay


def preview(folder, output):
    replay(folder)
    font = ImageFont.truetype("DejaVuSans.ttf",18)
    proc = subprocess.Popen(["ffmpeg","-v","error","-n","-f","rawvideo","-pix_fmt","rgb24",
        "-s","1280x720","-r","30","-i","-","-c:v","libx264","-threads","3","-crf","18",
        "-pix_fmt","yuv420p","-movflags","+faststart",str(output)],stdin=subprocess.PIPE)
    cloud = None
    try:
        for line in (folder/"frames.jsonl").read_text().splitlines():
            item = json.loads(line)
            with np.load(folder/item["file"],allow_pickle=False) as p:
                if item["sensor"] == "imu":
                    gyro, accel = p["gyro"],p["accel"]
                    continue
                if item["sensor"] == "lidar":
                    cloud = p["xyz"]
                    t = item["received_ns"]
                    continue
                img = Image.new("RGB",(1280,720),"#101a26")
                img.paste(Image.fromarray(p["rgb"]),(14,52))
                depth = p["depth_mm"][::2,::2].astype(float)/8000
                rgb = np.stack([1-depth,1-abs(2*depth-1),depth],axis=2)
                rgb[depth==0] = 0
                img.paste(Image.fromarray((255*rgb).astype(np.uint8)).resize((384,218)),(880,52))
            draw = ImageDraw.Draw(img)
            def label(x,y,s,color="#edf4fa"):
                draw.text((x,y),s,font=font,fill=color)
            label(14,14,"BR   /   V4   +   MuJoCo       FRONT RGB     848 x 480")
            label(705,14,"T  %7.3f s"%(item["stamp_ns"]/1e9),"#64dfc6")
            label(880,14,"DEPTH    near red  /  far blue  /  0 black")
            label(880,282,"LIDAR    forward up    grid 2 m")
            for i in range(-3,4):
                draw.line((1072+i*60,318,1072+i*60,690),fill="#233445")
                draw.line((880,504+i*60,1264,504+i*60),fill="#233445")
            if cloud is not None:
                xy = np.rint([1072,504]-30*cloud[:,[1,0]]).astype(int)
                inside = (np.abs(xy-[1072,504])<185).all(axis=1)
                draw.point(xy[inside].flatten().tolist(),fill="#65efc7")
                label(880,690,"%d pts    received %.3f s"%(len(cloud),t/1e9))
            draw.ellipse((1068,500,1076,508),fill="#ffb951")
            label(15,559,"IMU   /   latest received sample", "#64dfc6")
            label(15,596,"gyro   rad/s      %+.4f      %+.4f      %+.4f"%tuple(gyro))
            label(15,632,"accel  m/s²       %+.4f      %+.4f      %+.4f"%tuple(accel))
            label(15,685,"Sensor playback only   /   no localization or detections overlaid","#9db6ce")
            proc.stdin.write(img.tobytes())
    finally:
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError("ffmpeg failed")


if __name__ == "__main__":
    preview(Path(sys.argv[1]),sys.argv[2])
