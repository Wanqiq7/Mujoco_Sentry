"""Full simulated executor and installed RViz: success, cancel, replace, reset."""
from pathlib import Path
import json
import os
import signal
import subprocess
import sys
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformListener

from isolation import require_local_domain
require_local_domain()
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'ros'))
from sentry_sim_runtime.interfaces import EXECUTOR_NAVIGATION_ACTION
out=root/'output'/f'navigation-ui-session-{time.time_ns()}'
out.mkdir()
command=['./run.bash','--scene','rmuc-2026','--phase','full','--headless','--no-gamepad','--rviz',
         '--lidar-backend','warp','--duration','24','--output',str(out)]
print('OUTPUT',out,flush=True)
rclpy.init()
from rclpy.parameter import Parameter
node=rclpy.create_node('navigation_ui_session_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
publisher=node.create_publisher(PoseStamped,'/sentry/rviz/goal_pose',10)
cancel=node.create_publisher(Empty,'/sentry/rviz/cancel',10)
reset=node.create_publisher(Empty,'/sim/reset',10)
status={}
node.create_subscription(String,'/sentry/navigation/status',lambda msg:status.update(json.loads(msg.data)),
                         QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
buffer=Buffer(node=node)
listener=TransformListener(buffer,node)
process=None
checks=[]
runtime_audits=[]
try:
 deadline=time.monotonic()+.5
 while time.monotonic()<deadline:
  rclpy.spin_once(node,timeout_sec=.05)
 if (node.count_publishers('/clock') or publisher.get_subscription_count()
     or node.count_services('/navigate_to_pose/_action/send_goal')):
  raise RuntimeError('DDS domain already in use')
 with (out/'console.log').open('w') as log:
  process=subprocess.Popen(command,cwd=root,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  def until(condition,seconds=15):
   deadline=time.monotonic()+seconds
   while not condition():
    if process.poll() is not None: raise RuntimeError(f'Launcher exited {process.returncode}; {status}')
    if time.monotonic()>deadline: raise RuntimeError(f'Timed out: {status}')
    rclpy.spin_once(node,timeout_sec=.02)
  def rviz(epoch):
   config=epoch/'navigation.rviz'
   assert 'nav2_rviz_plugins/' not in config.read_text()
   matches=[]
   for p in Path('/proc').iterdir():
    if not p.name.isdigit():continue
    try: args=(p/'cmdline').read_bytes().split(b'\0')
    except (FileNotFoundError,PermissionError,ProcessLookupError):continue
    if os.fsencode(config) in args and args[0].endswith(b'/rviz2'):
     maps=(p/'maps').read_text()
     assert 'libsentry_rviz_plugins' in maps
     assert 'libnav2_rviz_plugins' not in maps
     matches.append(int(p.name))
   assert len(matches)==1,matches
   return matches[0]
  def runtime(epoch):
   retired={'bt_navigator','planner_server','controller_server','behavior_server',
            'waypoint_follower','velocity_smoother','map_server','lifecycle_manager_map',
            'lifecycle_manager_navigation'}
   assert not retired.intersection(node.get_node_names())
   assert node.count_services(EXECUTOR_NAVIGATION_ACTION+'/_action/send_goal')==1
   assert node.count_services('/sentry/simulation/nav2_navigate_to_pose/_action/send_goal')==0
   executors=[]
   for p in Path('/proc').iterdir():
    if not p.name.isdigit():continue
    try:args=(p/'cmdline').read_bytes().split(b'\0')
    except (FileNotFoundError,PermissionError,ProcessLookupError):continue
    if os.fsencode(epoch/'navigation.yaml') in args and args[0].endswith(b'/nav_executor'):
     libraries={Path(line.rsplit(None,1)[-1]).name for line in (p/'maps').read_text().splitlines()}
     assert not [name for name in libraries if name.startswith('libnav2_')]
     executors.append(int(p.name))
   assert len(executors)==1,executors
   runtime_audits.append({'epoch':epoch.name,'executor_pid':executors[0],
                          'retired_servers':[],'retired_implementation_libraries':[],
                          'executor_action':EXECUTOR_NAVIGATION_ACTION})
  def current_pose():
   t=buffer.lookup_transform('map','base_link',rclpy.time.Time()).transform
   p=PoseStamped()
   p.header.frame_id='map'
   p.pose.position.x=t.translation.x
   p.pose.position.y=t.translation.y
   p.pose.orientation=t.rotation
   return p
  until(lambda:status.get('executor')=='active' and status.get('connected'),60)
  until(lambda:buffer.can_transform('map','base_link',rclpy.time.Time()))
  original=rviz(out)
  runtime(out)
  publisher.publish(current_pose())
  until(lambda:status.get('state')=='succeeded')
  checks.append('executor success')
  print('PASS: actual executor goal success',flush=True)
  p=current_pose()
  p.pose.position.x+=.7
  publisher.publish(p)
  until(lambda:status.get('state')=='executing')
  cancel.publish(Empty())
  until(lambda:status.get('state')=='canceled')
  checks.append('executor cancel')
  print('PASS: actual executor cancellation',flush=True)
  p=current_pose()
  p.pose.position.x+=.7
  publisher.publish(p)
  until(lambda:status.get('state')=='executing')
  near=current_pose()
  publisher.publish(near)
  until(lambda:status.get('state')=='succeeded' and
        abs(status.get('goal',{}).get('x',-999)-near.pose.position.x)<1e-6)
  checks.append('executor replacement')
  assert rviz(out)==original
  buffer.clear()
  reset.publish(Empty())
  until(lambda:(out/'epoch-001/navigation.rviz').is_file(),30)
  status.clear()
  until(lambda:status.get('executor')=='active' and status.get('state')=='idle',60)
  buffer.clear()
  until(lambda:buffer.can_transform('map','base_link',rclpy.time.Time()))
  replacement=rviz(out/'epoch-001')
  runtime(out/'epoch-001')
  assert replacement!=original
  publisher.publish(current_pose())
  until(lambda:status.get('state')=='succeeded')
  checks.append('reset fresh controls and success')
  print('PASS: full reset rebuilt RViz and controls; goal succeeded',flush=True)
  deadline=time.monotonic()+60
  while process.poll() is None:
   if time.monotonic()>deadline:raise RuntimeError('Bounded session did not exit')
   rclpy.spin_once(node,timeout_sec=.1)
  assert process.returncode==0
  report=(out/'console.log').read_text()
  for forbidden in ['Traceback','Segmentation fault','unexpected goal response','unexpected result response']:
   assert forbidden not in report,forbidden
  result={'exit_code':process.returncode,'checks':checks,'rviz_pids':[original,replacement],
          'custom_plugin_loaded':True,'legacy_nav2_rviz_loaded':False,'last_status':status,
          'runtime_audits':runtime_audits}
  (out/'verification.json').write_text(json.dumps(result,indent=2)+'\n')
  print('PASS: bounded session exited 0',flush=True)
finally:
 if process is not None and process.poll() is None:
  os.killpg(process.pid,signal.SIGINT)
  try:process.wait(timeout=15)
  except subprocess.TimeoutExpired:
   os.killpg(process.pid,signal.SIGKILL)
   process.wait()
 node.destroy_node()
 rclpy.shutdown()
