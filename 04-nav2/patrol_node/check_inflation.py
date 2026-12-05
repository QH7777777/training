"""Supplementary B experiment: only global inflation radius changes; fixed planner start/goal."""
import argparse
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('radius',type=float,choices=[.35,.85])
p.add_argument('--output',required=True)
a=p.parse_args()
rclpy.init()
n=rclpy.create_node('controlled_inflation_check')
def spin(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
def wait(future,seconds=15):
 rclpy.spin_until_future_complete(n,future,timeout_sec=seconds)
 if not future.done():raise TimeoutError('ROS response timeout')
 return future.result()
def service(typ,name,request):
 c=n.create_client(typ,name)
 if not c.wait_for_service(timeout_sec=10):raise TimeoutError(name)
 spin(.6)
 result=wait(c.call_async(request));n.destroy_client(c);return result
try:
 req=SetParameters.Request()
 req.parameters=[Parameter(name='inflation_layer.inflation_radius',value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,double_value=a.radius))]
 result=service(SetParameters,'/global_costmap/global_costmap/set_parameters',req)
 assert result.results[0].successful,result.results[0].reason
 spin(3)
 params={}
 for scope in ('global','local'):
  req=GetParameters.Request();req.names=['inflation_layer.inflation_radius','inflation_layer.cost_scaling_factor','robot_radius']
  values=service(GetParameters,f'/{scope}_costmap/{scope}_costmap/get_parameters',req).values
  params[scope]=dict(zip(req.names,[v.double_value for v in values]))
 print('RUNTIME_PARAMETERS',json.dumps(params),flush=True)
 assert abs(params['global']['inflation_layer.inflation_radius']-a.radius)<1e-9
 assert params['local']['inflation_layer.inflation_radius']==.55
 def pose(x,y):
  m=PoseStamped();m.header.frame_id='map';m.header.stamp=n.get_clock().now().to_msg()
  m.pose.position.x=x;m.pose.position.y=y;m.pose.orientation.w=1.;return m
 client=ActionClient(n,ComputePathToPose,'/compute_path_to_pose')
 assert client.wait_for_server(timeout_sec=10)
 goal=ComputePathToPose.Goal();goal.start=pose(-2.,-.5);goal.goal=pose(2.,.5);goal.use_start=True;goal.planner_id='GridBased'
 handle=wait(client.send_goal_async(goal));assert handle.accepted
 result=wait(handle.get_result_async());assert result.status==4
 xy=[[p.pose.position.x,p.pose.position.y] for p in result.result.path.poses]
 length=sum(math.hypot(b[0]-a[0],b[1]-a[1]) for a,b in zip(xy,xy[1:]))
 data={'params':params,'start':[-2.,-.5,0.],'goal':[2.,.5,0.],'use_start':True,'action_status':result.status,'path_length_m':length,'path_xy':xy}
 Path(a.output).write_text(json.dumps(data,indent=2))
 print(f'PLANNER SUCCEEDED (status=4), start=(-2,-0.5,0), goal=(2,0.5,0), length={length:.3f}m',flush=True)
 print('Only planning; no motion command. RViz /plan shows the returned path.',flush=True)
 spin(6)
finally:
 n.destroy_node();rclpy.shutdown()
