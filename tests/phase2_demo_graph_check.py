#!/usr/bin/env python3
"""Read-only actual SLAM graph observation. No map edits or flight commands."""
import argparse
import json
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from visualization_msgs.msg import Marker, MarkerArray

class GraphObserver(Node):
    def __init__(self,output):
        super().__init__('drona_demo_graph_observer',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.output=output;self.count=0
        self.subscription=self.create_subscription(MarkerArray,'/slam_toolbox/graph_visualization',self.receive,10)
    def receive(self,message):
        nodes=edges=0;frames=set()
        for marker in message.markers:
            if marker.action not in (Marker.ADD,Marker.MODIFY):continue
            frames.add(marker.header.frame_id)
            if marker.type==Marker.SPHERE:nodes+=1
            if marker.type==Marker.LINE_LIST:edges+=len(marker.points)//2
        self.count+=1
        report={'scope':'Actual SLAM Toolbox scan pose graph, not an A* route or V7 graph',
          'topic':'/slam_toolbox/graph_visualization','messages':self.count,
          'nodes':nodes,'edges':edges,'frames':sorted(frames),
          'clock_sim_s':self.get_clock().now().nanoseconds*1e-9,'wall_monotonic_s':time.monotonic(),
          'graph_observed':nodes>=2 and edges>=1 and frames=={'map'}}
        tmp=self.output.with_suffix('.tmp');tmp.write_text(json.dumps(report,indent=2)+'\n');tmp.replace(self.output)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    a.output.parent.mkdir(parents=True,exist_ok=True);rclpy.init();node=GraphObserver(a.output)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
