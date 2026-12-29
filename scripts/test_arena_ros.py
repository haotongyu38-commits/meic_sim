"""Short in-process ROS 2 test of real ramp debug messages without an X server."""
import os
import time
from collections import Counter
from live_br import RAMP, BRStream, load_route, run_integrated
from physim.live_paths import LivePaths


def main():
    os.environ['ROS_DOMAIN_ID']=os.getenv('BR_SIM_DOMAIN','99')
    os.environ['ROS_LOCALHOST_ONLY']='1'
    lp=LivePaths(load_route(RAMP,'up',training=True),judge=True)
    stream=BRStream(lp.source)
    counts=Counter()
    def record(key,msg):
        if hasattr(msg,'poses'):
            assert msg.poses
        if hasattr(msg,'data'):
            assert len(msg.data)
        counts[key]+=1
    pubs={**lp.pub,'rgb':lp.source.rgb,'depth':lp.source.depth,'imu':lp.source.imu}
    subs=[lp.source.node.create_subscription(p.msg_type,p.topic_name,
          lambda msg,k=k:record(k,msg),p.qos_profile) for k,p in pubs.items()]
    def observe(f):
        stream(f)
        if stream.ns%50000000==0:
            lp.update(f,stream.ns)
        for _ in range(3):
            lp.idle()
    try:
        run_integrated(world='competition',direction='up',route_config=RAMP,max_time_s=.5,
                       seed=7,record_every=1,record_callback=observe,debug_cells=True)
        until=time.monotonic()+2
        while set(pubs)-counts.keys() and time.monotonic()<until:
            lp.rclpy.spin_once(lp.source.node,timeout_sec=.02)
        print(dict(counts),flush=True)
        missing=set(pubs)-counts.keys()
        if missing:
            raise RuntimeError(f'No messages on {sorted(missing)}')
    finally:
        stream.close()
        lp.source.close()


if __name__=='__main__':
    main()
