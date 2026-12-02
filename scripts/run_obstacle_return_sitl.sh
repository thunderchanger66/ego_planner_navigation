#!/usr/bin/env bash
set -eo pipefail
ROOT=/home/thunder/ego_planner_navigation
GRA=/home/thunder/GRA_1
OUT=/tmp/ego_return_obstacle_auto_yaw_sitl_2026-12-01
mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash
source "$GRA/ws_livox/install/local_setup.bash"
source "$GRA/mid360_ws/install/local_setup.bash"
source "$GRA/fastlio2_pgo_ws/install/local_setup.bash"
source "$ROOT/install/local_setup.bash"
export ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=ego_return_obstacle_auto_yaw_20261201 PX4_UXRCE_DDS_PORT=18981
pids=()
stop() {
  for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  for _ in {1..10}; do
    alive=0; for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null && alive=1 || true; done
    ((alive == 0)) && break; sleep 1
  done
  for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  for _ in {1..5}; do
    alive=0; for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null && alive=1 || true; done
    ((alive == 0)) && break; sleep 1
  done
  for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; done
}
trap stop EXIT INT TERM
setsid ros2 launch "$GRA/mid360_ws/src/mid360_gazebo_harmonic/launch/mid360_posix_sitl.launch.py" gui:=false use_nvidia_gpu:=false >"$OUT/sitl.log" 2>&1 & pids+=("$!")
setsid ros2 launch fastlio2 lio_launch.py rviz:=false >"$OUT/lio.log" 2>&1 & pids+=("$!")
setsid ros2 launch controller bringup.launch.py start_rviz:=false agent_port:=18981 >"$OUT/bringup.log" 2>&1 & pids+=("$!")
for i in {1..100}; do
  if rg -q 'EGO may now plan and execute' "$OUT/bringup.log"; then break; fi
  if rg -q 'process has died|FATAL|invalid EGO' "$OUT/bringup.log"; then break; fi
  sleep 1
done
if ! rg -q 'EGO may now plan and execute' "$OUT/bringup.log"; then echo BRINGUP_FAILED; exit 10; fi
publish_goal() {
  local x=$1 y=$2 z=$3
  timeout 10 ros2 run controller manual_goal "$x" "$y" "$z" --auto-yaw --wait-timeout 30
}
wait_for_goal() {
  local x=$1 y=$2 z=$3 label=$4
  python3 - "$x" "$y" "$z" "$label" <<'PY'
import math,sys,time
import rclpy
from nav_msgs.msg import Odometry
x,y,z=map(float,sys.argv[1:4]); label=sys.argv[4]
rclpy.init(); n=rclpy.create_node('sitl_goal_wait_'+label)
last=[None]
def cb(m):
 p=m.pose.pose.position; v=m.twist.twist.linear
 last[0]=(p.x,p.y,p.z,math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z))
s=n.create_subscription(Odometry,'/fastlio2/lio_odom',cb,10)
start=time.monotonic(); stable=None
while time.monotonic()-start<100:
 rclpy.spin_once(n,timeout_sec=.1)
 if last[0]:
  ex,ey,ez,sp=last[0]; e=math.dist((ex,ey,ez),(x,y,z))
  if e<0.25 and sp<0.18:
   stable=stable or time.monotonic()
   if time.monotonic()-stable>=1.5:
    print(f'{label}_REACHED position=({ex:.3f},{ey:.3f},{ez:.3f}) error={e:.3f} speed={sp:.3f} elapsed={time.monotonic()-start:.1f}s'); break
  else: stable=None
else:
 print(f'{label}_TIMEOUT last={last[0]} elapsed={time.monotonic()-start:.1f}s'); n.destroy_node(); rclpy.shutdown(); sys.exit(2)
n.destroy_node(); rclpy.shutdown()
PY
}
sleep 2
publish_goal 10.0 0.0 0.5 >"$OUT/goal_outbound.log" 2>&1
sleep 4
rg -n 'EGO_PLAN_EVENT .*result=accepted|EGO_GOAL_FAILED|EGO_SAFE_HOLD|No collision-free global-reference|Local target stops' "$OUT/bringup.log" | tail -20 >"$OUT/outbound_planning.txt" || true
wait_for_goal 10.0 0.0 0.5 outbound
python3 - <<'PYCODE'
import rclpy, struct, time, numpy as np
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
rclpy.init(); n=rclpy.create_node('sitl_static_barrier_injector', parameter_overrides=[Parameter('use_sim_time', value=True)])
q=QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
pub=n.create_publisher(PointCloud2,'/inspection/ego_static_cloud',q)
deadline=time.monotonic()+10
while pub.get_subscription_count()==0 and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.1)
if pub.get_subscription_count()==0: raise SystemExit('static cloud subscriber unavailable')
pts=[]
for x in (2.16,2.26,2.36):
 for j in range(9):
  y=0.1+0.1*j
  for k in range(5):
   z=0.3+0.1*k
   pts.append((x,y,z))
m=PointCloud2(); m.header.frame_id='lidar'; m.header.stamp=n.get_clock().now().to_msg()
m.height=1; m.width=len(pts); m.fields=[PointField(name=a,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,a in enumerate(('x','y','z'))]
m.is_bigendian=False; m.point_step=12; m.row_step=12*len(pts); m.is_dense=True
m.data=b''.join(struct.pack('<fff',*p) for p in pts)
pub.publish(m)
latest=[None]; map_count=[0]
def map_cb(msg):
 arr=point_cloud2.read_points(msg,field_names=('x','y','z'),skip_nans=True)
 xyz=np.column_stack([arr[k] for k in ('x','y','z')])
 if len(xyz): latest[0]=xyz; map_count[0]+=1
sub=n.create_subscription(PointCloud2,'/drone_0_grid/grid_map/occupancy_inflate',map_cb,qos_profile_sensor_data)
end=time.monotonic()+8
while map_count[0]<10 and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
if latest[0] is None or map_count[0]<10: raise SystemExit(f'not enough post-injection map frames: {map_count[0]}')
d=np.linalg.norm(latest[0]-np.array([2.53,0.0,0.5]),axis=1)
near=int(np.count_nonzero(d<0.10))
if near==0: raise SystemExit(f'injected obstacle is not visible in inflated map near the previous failed target; nearest={float(d.min()):.3f}m')
print(f'INJECTED_STATIC_BARRIER points={len(pts)} post_injection_map_frames={map_count[0]} map_points={len(latest[0])} occupied_near_old_target={near} nearest={float(d.min()):.3f}m sim_stamp={m.header.stamp.sec}.{m.header.stamp.nanosec:09d}')
n.destroy_node(); rclpy.shutdown()
PYCODE
sleep 1
publish_goal 0.0 0.0 0.5 >"$OUT/goal_return.log" 2>&1
sleep 4
rg -n 'EGO_PLAN_EVENT .*result=accepted|EGO_GOAL_FAILED|EGO_SAFE_HOLD|No collision-free global-reference|Local target stops' "$OUT/bringup.log" | tail -30 >"$OUT/return_planning.txt" || true
wait_for_goal 0.0 0.0 0.5 return
cat "$OUT/outbound_planning.txt" "$OUT/return_planning.txt"
