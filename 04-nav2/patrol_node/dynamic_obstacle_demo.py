"""Simulation-only A2 evidence: insert a box ahead on the current path during navigation."""
import argparse
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from nav2_msgs.action import NavigateToPose
from gazebo_msgs.srv import SpawnEntity, DeleteEntity
from tf2_ros import Buffer, TransformListener

p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',required=True);a=p.parse_args()
rclpy.init();n=rclpy.create_node('dynamic_obstacle_evidence')
buf=Buffer();listener=TransformListener(buf,n)
plans=[];maps={};feedback=[];samples=[];box=None;spawned=False
subscriptions=[n.create_subscription(NavPath,'/plan',lambda m:plans.append(m),10)]
for scope in ('global','local'):
 subscriptions.append(n.create_subscription(OccupancyGrid,f'/{scope}_costmap/costmap',lambda m,s=scope:maps.update({s:m}),1))
def spin(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
def wait(f,seconds=15):
 rclpy.spin_until_future_complete(n,f,timeout_sec=seconds)
 if not f.done():raise TimeoutError('ROS request timeout')
 return f.result()
def service(typ,name,req):
 c=n.create_client(typ,name)
 if not c.wait_for_service(timeout_sec=15):raise TimeoutError(name)
 spin(.6);result=wait(c.call_async(req));n.destroy_client(c);return result

def xy():
 p=buf.lookup_transform('map','base_link',rclpy.time.Time()).transform.translation
 return [p.x,p.y]
def cell(scope,x,y):
 if scope not in maps:return None
 m=maps[scope];i=int((x-m.info.origin.position.x)/m.info.resolution);j=int((y-m.info.origin.position.y)/m.info.resolution)
 if 0<=i<m.info.width and 0<=j<m.info.height:return int(m.data[j*m.info.width+i])
 return None
handle=None;future=None
try:
 # Restore the default global inflation radius after the B comparison.
 req=SetParameters.Request();req.parameters=[Parameter(name='inflation_layer.inflation_radius',value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,double_value=.55))]
 assert service(SetParameters,'/global_costmap/global_costmap/set_parameters',req).results[0].successful
 spin(3)
 client=ActionClient(n,NavigateToPose,'/navigate_to_pose');assert client.wait_for_server(timeout_sec=10)
 goal=NavigateToPose.Goal();goal.pose=PoseStamped();goal.pose.header.frame_id='map';goal.pose.pose.position.x=2.;goal.pose.pose.position.y=.5;goal.pose.pose.orientation.w=1.
 started=time.monotonic()
 handle=wait(client.send_goal_async(goal,feedback_callback=lambda m:feedback.append([time.monotonic()-started,m.feedback.distance_remaining,m.feedback.number_of_recoveries])))
 assert handle.accepted;future=handle.get_result_async()
 deadline=time.monotonic()+10
 while not plans and time.monotonic()<deadline:spin(.1)
 assert plans,'no global plan'
 spin(.7)
 current=xy();path=[[p.pose.position.x,p.pose.position.y] for p in plans[-1].poses]
 index=min(range(len(path)),key=lambda i:math.hypot(path[i][0]-current[0],path[i][1]-current[1]))
 distance=0.;target=path[index]
 for p0,p1 in zip(path[index:],path[index+1:]):
  distance+=math.hypot(p1[0]-p0[0],p1[1]-p0[1]);target=p1
  if distance>=1.2:break
 x,y=target;before={s:cell(s,x,y) for s in ('global','local')}
 name=f'assignment_box_{int(time.time())}'
 req=SpawnEntity.Request();req.name=name;req.xml='''<sdf version="1.6"><model name="assignment_box"><static>true</static><link name="box"><collision name="collision"><geometry><box><size>0.35 0.35 0.6</size></box></geometry></collision><visual name="visual"><geometry><box><size>0.35 0.35 0.6</size></box></geometry><material><ambient>0.8 0.3 0.1 1</ambient><diffuse>0.8 0.3 0.1 1</diffuse></material></visual></link></model></sdf>'''
 req.initial_pose.position.x=x;req.initial_pose.position.y=y;req.initial_pose.position.z=.3;req.initial_pose.orientation.w=1.
 response=service(SpawnEntity,'/spawn_entity',req);assert response.success,response.status_message
 spawned=True;box=[x,y];print('BOX_INSERTED_DURING_NAVIGATION',json.dumps({'xy':box,'size_m':[.35,.35,.6],'costmap_before':before}),flush=True)
 observed={s:[] for s in ('global','local')};deadline=started+120
 while not future.done() and time.monotonic()<deadline:
  spin(.1);samples.append([time.monotonic()-started,*xy()])
  for scope in observed:
   value=cell(scope,x,y)
   if value is not None:observed[scope].append(value)
  if len(samples)==30:print('COSTMAP_AFTER_INSERTION',json.dumps({s:max(v,default=None) for s,v in observed.items()}),flush=True)
 timeout=not future.done()
 if timeout:wait(handle.cancel_goal_async());wait(future,20)
 result=future.result();final=xy()
 data={'goal':[2.,.5,0.],'obstacle_xy':box,'box_size_m':[.35,.35,.6],'costmap_before':before,'costmap_max_after':{s:max(v,default=None) for s,v in observed.items()},'navigation_status':result.status,'timed_out':timeout,'elapsed_sec':time.monotonic()-started,'max_recoveries':max([f[2] for f in feedback],default=0),'final_xy':final,'plan_messages':len(plans),'trajectory':samples,'feedback':feedback}
 Path(a.output).write_text(json.dumps(data,indent=2))
 print('DYNAMIC_NAVIGATION_RESULT',json.dumps({k:v for k,v in data.items() if k not in ('trajectory','feedback')}),flush=True)
 spin(3)
finally:
 if future and not future.done():
  try:wait(handle.cancel_goal_async());wait(future,15)
  except Exception:pass
 if spawned:
  try:
   req=DeleteEntity.Request();req.name=name;response=service(DeleteEntity,'/delete_entity',req);print('BOX_REMOVED',response.success,flush=True)
  except Exception as exc:print('BOX_CLEANUP_FAILED',str(exc),flush=True)
 n.destroy_node();rclpy.shutdown()
