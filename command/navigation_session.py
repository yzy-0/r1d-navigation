import collections
import copy
import math
import os
import signal
import subprocess
import sys
import time

import actionlib
import rosgraph, rospy
from geometry_msgs.msg import PoseStamped,Twist,TwistStamped
from move_base_msgs.msg import MoveBaseAction,MoveBaseGoal
from nav_msgs.msg import OccupancyGrid,Odometry,Path
from nav_msgs.srv import GetPlan
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point

run_dir, rviz_template, bridge_path, mode, route, seed_x, seed_y, seed_yaw = sys.argv[1:]
seed_x, seed_y, seed_yaw = float(seed_x), float(seed_y), math.radians(float(seed_yaw))
full_route = route == 'full'
point_b = (15.913, -5.213)

def path_segments(points):
    segments = []
    station = 0.0
    for (x, y), (nx, ny) in zip(points, points[1:]):
        dx, dy = nx-x, ny-y
        length = math.hypot(dx, dy)
        if length > 1e-6:
            segments.append((station, x, y, dx/length, dy/length, length))
            station += length
    return segments


def path_progress(segments, x, y, previous):
    # Limit projection to nearby segments so a parallel leg cannot advance progress.
    best = None
    lower, upper = previous-1.0, previous+1.5
    for station, sx, sy, ux, uy, length in segments:
        if station+length < lower or station > upper:
            continue
        dx, dy = x-sx, y-sy
        along = min(length, upper-station, max(0.0, lower-station, dx*ux+dy*uy))
        distance = math.hypot(dx-along*ux, dy-along*uy)
        if best is None or distance < best[0]:
            best = (distance, station+along)
    if best is None:
        raise RuntimeError('no nearby section of the approved path')
    return best[1], best[0]

rospy.init_node('r1d_nav_once', disable_signals=True)
data={}
poses=collections.deque(maxlen=50)
speeds=collections.deque(maxlen=100)
status=1
def pose_yaw(p):
    q=p.orientation
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def angle(a):
    return math.atan2(math.sin(a),math.cos(a))
odom=rospy.Publisher('/r1d_nav/odom',Odometry,queue_size=2,tcp_nodelay=True)
cmd_topic='/r1d_nav/chassis_cmd'
pub=rospy.Publisher(cmd_topic,Twist,queue_size=1,tcp_nodelay=True)
def read(m,k):
    t=time.monotonic()
    if k=='p':
        p,q=m.pose.pose.position,m.pose.pose.orientation
        if not all(map(math.isfinite,(p.x,p.y,p.z,q.x,q.y,q.z,q.w))):
            return
    data[k]=(t,m)
    if k=='p':
        p=m.pose.pose.position
        poses.append((t,p.x,p.y,pose_yaw(m.pose.pose)))
        v=data.get('v')
        if v and t-v[0]<.15 and all(map(math.isfinite,(p.x,p.y,p.z))):
            m.twist.twist.linear.x=v[1].twist.linear.x
            m.twist.twist.angular.z=-v[1].twist.angular.z
            odom.publish(m)
    elif k=='v':
        speeds.append((t,m.twist.linear.x,m.twist.angular.z))
topics=[('p','/r1d_calibrated/odom',Odometry),('l','/move_base/local_costmap/costmap',OccupancyGrid),('g','/map',OccupancyGrid),('v','/r1d_feedback/twist',TwistStamped),('q','/r1d_costmap_cloud_trial/cloud',PointCloud2),('c','/r1d_nav/planner_cmd',Twist),('goal','/r1d_nav/rviz_goal',PoseStamped)]
if full_route:
    topics.append(('plan','/move_base/NavfnROS/plan',Path))
subs=[rospy.Subscriber(t,c,read,k,queue_size=2,tcp_nodelay=True) for k,t,c in topics]
def current(now,key,age):
    t,m=data.get(key,(-math.inf,None))
    if now-t>age: raise RuntimeError(f'stale {key} {now-t:.2f}s')
    return m
def cell(m,x,y):
    i=m.info
    a=math.floor((x-i.origin.position.x)/i.resolution)
    b=math.floor((y-i.origin.position.y)/i.resolution)
    return m.data[a+b*i.width] if 0<=a<i.width and 0<=b<i.height else -1


footprint_ring = [(0.34*math.cos(k*math.pi/8),0.34*math.sin(k*math.pi/8)) for k in range(16)]


def static_clear(grid, x, y):
    return cell(grid,x,y)==0 and all(cell(grid,x+u,y+w)==0 for u,w in footprint_ring)


def approve_execution_path(message, goal_xy, robot_xy, static, local):
    if message.header.frame_id!='map':
        return None
    points = [(p.pose.position.x,p.pose.position.y) for p in message.poses]
    # Navfn publishes both a raw grid path and the path ending at the exact goal.
    if len(points)<2 or not all(math.isfinite(v) for p in points for v in p):
        return None
    if math.dist(points[-1],goal_xy)>.02:
        return None
    if math.dist(points[0],robot_xy)>.25:
        raise RuntimeError('execution path start differs from live localization')
    if not all(static_clear(static,x,y) for x,y in points):
        raise RuntimeError('execution path lost static map clearance')
    if not all(0<=cell(local,x,y)<80 for x,y in points if math.dist((x,y),robot_xy)<1.8):
        raise RuntimeError('execution path lost local map clearance')
    segments = path_segments(points)
    if not segments:
        raise RuntimeError('execution path has no usable segments')
    return segments


def obstacle_within_margin(grid, x, y, yaw):
    # This distance is measured from the base center to the marked grid cell.
    resolution=grid.info.resolution
    forward_cells=math.ceil(.84/resolution)
    side_cells=math.ceil(.32/resolution)
    c,s=math.cos(yaw),math.sin(yaw)
    for i in range(math.ceil(.30/resolution),forward_cells+1):
        for j in range(-side_cells,side_cells+1):
            px=x+resolution*(i*c-j*s)
            py=y+resolution*(i*s+j*c)
            cost=cell(grid,px,py)
            if cost in (-1,100):
                return True
    return False

def interrupt(signum,frame):
    raise KeyboardInterrupt
for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
    signal.signal(sig,interrupt)
bridge=None
gui=None
client=actionlib.SimpleActionClient('/move_base',MoveBaseAction)
issued=sent=reached=False
try:
    deadline=time.monotonic()+23
    while time.monotonic()<deadline:
        now=time.monotonic()
        q=[p for p in poses.copy() if now-p[0]<1.4]
        vs=[v for v in speeds.copy() if now-v[0]<.65]
        if (len(q)>=13 and len(vs)>=25 and all(abs(v)+abs(w)<.035 for _,v,w in vs)
            and max(math.hypot(p[1]-q[-1][1],p[2]-q[-1][2]) for p in q)<.06
            and math.hypot(q[-1][1]-seed_x,q[-1][2]-seed_y)<1.9
            and abs(angle(q[-1][3]-seed_yaw))<.75
            and all(k in data and now-data[k][0]<.75 for k in ('l','v','q')) and 'g' in data):
            break
        time.sleep(.04)
    else:
        raise RuntimeError('stationary map localization or perception unready')
    now=time.monotonic()
    pose=current(now,'p',.25).pose.pose.position
    heading=poses[-1][3]
    rospy.wait_for_service('/move_base/make_plan', timeout=3)
    print(f'LOCALIZATION_READY x={pose.x:.3f} y={pose.y:.3f} yaw_deg={math.degrees(heading):.1f}')
    if mode=='check':
        sys.exit(0)
    cfg=os.path.join(run_dir,'navigation.rviz')
    import yaml
    with open(rviz_template) as f:
        layout=yaml.safe_load(f)
    manager=layout['Visualization Manager']
    for display in manager['Displays']:
        if display.get('Topic')=='/map_pointcloud_dense':
            display['Enabled']=False
        if display.get('Topic')=='/move_base/TrajectoryPlannerROS/local_plan':
            display['Topic']='/move_base/DWAPlannerROS/local_plan'
    manager['Displays'].insert(0,{'Class':'rviz/Map','Name':'Static Map','Enabled':True,'Topic':'/map','Alpha':1.,'Color Scheme':'map'})
    manager['Displays'].append({'Class':'rviz/Odometry','Name':'R1-D Heading','Enabled':True,'Topic':'/r1d_calibrated/odom','Keep':1,'Shape':{'Value':'Arrow','Color':'255; 160; 0','Shaft Length':.52,'Head Length':.18}})
    manager['Displays'].append({'Class':'rviz/MarkerArray','Name':'Goal guide','Enabled':True,'Marker Topic':'/r1d_nav/goal_guide','Queue Size':10})
    for tool in manager['Tools']:
        if tool['Class']=='rviz/SetGoal': tool['Topic']='/r1d_nav/rviz_goal'
    center_x, center_y = ((pose.x+point_b[0])/2, (pose.y+point_b[1])/2) if full_route else (pose.x,pose.y)
    manager['Views']['Current']={'Class':'rviz/TopDownOrtho','Name':'TopDownOrtho','Scale':50. if full_route else 65.,'Angle':0.,'X':center_x,'Y':center_y}
    with open(cfg,'w') as f: yaml.safe_dump(layout,f,allow_unicode=True,sort_keys=False)
    desktop=os.environ.copy()
    desktop['QT_X11_NO_MITSHM']='1'
    with open(os.path.join(run_dir,'rviz.log'),'w') as log:
        gui=subprocess.Popen(['/opt/ros/noetic/bin/rviz','-d',cfg,'__name:=r1d_test_rviz'],
            stdout=log,stderr=subprocess.STDOUT,env=desktop)
    guide_pub=rospy.Publisher('/r1d_nav/goal_guide',MarkerArray,queue_size=1,latch=True)
    guide_yaw=heading
    tx,ty = point_b if full_route else (pose.x+math.cos(guide_yaw),pose.y+math.sin(guide_yaw))
    def marker(index,kind):
        m=Marker()
        m.header.frame_id='map'
        m.ns='r1d_goal_guide'
        m.id=index
        m.type=kind
        m.action=Marker.ADD
        m.pose.orientation.w=1.
        m.color.r,m.color.g,m.color.b,m.color.a=.18,.88,.36,1.
        return m
    target=marker(1,Marker.SPHERE)
    target.pose.position=Point(tx,ty,.10)
    target.scale.x=target.scale.y=.18
    target.scale.z=.06
    arrow=marker(2,Marker.ARROW)
    arrow.points=[Point(tx,ty,.12),Point(tx+.45*math.cos(guide_yaw),ty+.45*math.sin(guide_yaw),.12)]
    arrow.scale.x,arrow.scale.y,arrow.scale.z=.035,.13,.16
    label=marker(3,Marker.TEXT_VIEW_FACING)
    label.pose.position=Point(tx-.26*math.sin(guide_yaw),ty+.26*math.cos(guide_yaw),.18)
    label.scale.z=.14
    label.text='B' if full_route else '1 m'
    guide=MarkerArray(markers=[target,arrow,label])
    guide_pub.publish(guide)
    ready_by=time.monotonic()+8
    while True:
        pn,_,_=rosgraph.Master(rospy.get_name()).getSystemState()
        if '/r1d_test_rviz' in dict(pn).get('/r1d_nav/rviz_goal',[]): break
        if gui.poll() is not None or time.monotonic()>ready_by: raise RuntimeError('RViz display unavailable')
        time.sleep(.10)
    data.pop('goal',None)
    print(f'RVIZ_READY robot_xy=({pose.x:.3f},{pose.y:.3f}) heading_rad={poses[-1][3]:.3f}')
    rospy.wait_for_service('/move_base/make_plan',timeout=3)
    make_plan=rospy.ServiceProxy('/move_base/make_plan',GetPlan)
    def check_goal(goal,base):
        yaw=pose_yaw(base.pose)
        ox,oy=base.pose.position.x,base.pose.position.y
        q=goal.pose.orientation
        if goal.header.frame_id!='map': raise ValueError(f'goal frame {goal.header.frame_id!r}, expected map')
        gx,gy=goal.pose.position.x,goal.pose.position.y
        gyaw=pose_yaw(goal.pose)
        co,si=math.cos(yaw),math.sin(yaw)
        dx,dy=gx-ox,gy-oy
        forward,lateral=co*dx+si*dy,-si*dx+co*dy
        yaw_delta=angle(gyaw-yaw)
        distance=math.hypot(dx,dy)
        turn=angle(math.atan2(dy,dx)-yaw)
        if not all(map(math.isfinite,(gx,gy,q.x,q.y,q.z,q.w))):
            raise ValueError('goal contains nonfinite coordinates')
        if full_route:
            if not 5.0 <= distance <= 21.0:
                raise ValueError(f'B is outside the full test range: {distance:.2f} m')
        elif not .55<=distance<=4.05 or abs(turn)>math.radians(32):
            raise ValueError(f'forward={forward:.2f} lateral={lateral:.2f} yaw_delta={yaw_delta:.2f}')
        return ox,oy,yaw,gx,gy,gyaw,co,si

    by=time.monotonic()+240
    seen=-math.inf
    while time.monotonic()<by:
        if gui.poll() is not None: raise RuntimeError('RViz closed')
        t,msg=data.get('goal',(-math.inf,None))
        if t<=seen:
            time.sleep(.06)
            continue
        seen=t
        now=time.monotonic()
        try:
            base=PoseStamped()
            base.header.frame_id='map'
            base.header.stamp=rospy.Time.now()
            base.pose=copy.deepcopy(current(now,'p',.25).pose.pose)
            current(now,'l',.8)
            current(now,'q',.40)
            v=current(now,'v',.15).twist
            if abs(v.linear.x)+abs(v.angular.z)>.035: raise ValueError('robot not stationary')
            origin=base.pose.position
            if math.hypot(origin.x-pose.x,origin.y-pose.y)>.15:
                raise RuntimeError('robot moved since drawing the target guide')
            goal=copy.deepcopy(msg)
            if full_route:
                clicked = (goal.pose.position.x, goal.pose.position.y)
                if goal.header.frame_id != 'map' or not math.dist(clicked, point_b) <= .55:
                    raise ValueError('click the green B marker')
                goal.pose.position.x, goal.pose.position.y = point_b
            terminal_yaw=math.atan2(goal.pose.position.y-origin.y,goal.pose.position.x-origin.x)
            goal.pose.position.z=0.
            goal.pose.orientation.x=goal.pose.orientation.y=0.
            goal.pose.orientation.z,goal.pose.orientation.w=math.sin(terminal_yaw/2),math.cos(terminal_yaw/2)
            ox,oy,yaw,gx,gy,gyaw,co,si=check_goal(goal,base)
            plan=make_plan(base,goal,0).plan.poses
            xy=[(p.pose.position.x,p.pose.position.y) for p in plan]
            if len(xy)<2 or math.dist(xy[-1],(gx,gy))>.09: raise ValueError('invalid global path')
            length=sum(math.dist(a,b) for a,b in zip(xy,xy[1:]))
            detour_limit = 3.0 if full_route else .55
            if length>math.hypot(gx-ox,gy-oy)+detour_limit: raise ValueError('unexpected path detour')
            static=data['g'][1]
            local=data['l'][1]
            if not all(static_clear(static,x,y) for x,y in xy):
                raise ValueError('static map clearance failed')
            if not all(0<=cell(local,x,y)<80 for x,y in xy if math.hypot(x-ox,y-oy)<1.8):
                raise ValueError('local map clearance failed')
            if full_route:
                segments = path_segments(xy)
                entry = next((p for p in xy if math.dist(p, (ox,oy))>.45), xy[-1])
                entry_heading = math.atan2(entry[1]-oy, entry[0]-ox)
                if abs(angle(entry_heading-yaw)) > math.radians(55):
                    raise ValueError('the route entrance is outside the allowed turn from the current heading')
                approach = next((p for p in reversed(xy) if math.dist(p, (gx,gy))>.65), xy[0])
                gyaw = math.atan2(gy-approach[1], gx-approach[0])
                goal.pose.orientation.z,goal.pose.orientation.w=math.sin(gyaw/2),math.cos(gyaw/2)
        except (ValueError,rospy.ServiceException) as exc:
            print(f'RVIZ_GOAL_REJECTED {exc}; waiting for next click')
            guide_pub.publish(guide)
            continue
        print(f'RVIZ_GOAL_ACCEPTED x={gx:.3f} y={gy:.3f} yaw={gyaw:.3f}')
        break
    else:
        raise RuntimeError('no valid RViz goal received within 240 seconds')
    if mode=='preview':
        print(f'PREVIEW_PLAN_OK length_m={length:.3f}')
        time.sleep(2.)
        sys.exit(0)
    legacy=rosgraph.Master('/r1d_nav_preflight',master_uri='http://127.0.0.1:11311')
    lp,ls,_=legacy.getSystemState()
    if any(n=='/cmd_vel' and nodes for n,nodes in lp+ls): raise RuntimeError('another ROS velocity channel is in use')
    if not client.wait_for_server(rospy.Duration(2)): raise RuntimeError('navigation action unavailable')
    with open(os.path.join(run_dir,'bridge.log'),'w') as log:
        bridge=subprocess.Popen([bridge_path,'__name:=r1d_nav_bridge','_iface:=eth10','_gear_vmax:=1.0',
            '_max_vx:=0.14','_max_wz:=0.18','_cmd_timeout:=0.16',
            '/cmd_vel:='+cmd_topic,'/odom:=/r1d_nav/wheel_odom','/velocity:=/r1d_nav/wheel_velocity'],
            stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    master=rosgraph.Master(rospy.get_name())
    by=time.monotonic()+2.5
    while True:
        pn,sn,_=master.getSystemState()
        if (set(dict(pn).get(cmd_topic,[]))=={rospy.get_name()} and
            set(dict(sn).get(cmd_topic,[]))=={'/r1d_nav_bridge','/r1d_nav_bag'} and pub.get_num_connections()==2 and bridge.poll() is None):
            break
        if bridge.poll() is not None or time.monotonic()>by:
            raise RuntimeError(f'velocity link unavailable {dict(sn).get(cmd_topic,[])}')
        time.sleep(.04)
    now=time.monotonic()
    fresh=current(now,'p',.25).pose.pose.position
    if math.hypot(fresh.x-ox,fresh.y-oy)>.075: raise RuntimeError('pose shifted before the start')
    if obstacle_within_margin(current(now,'l',.8),fresh.x,fresh.y,pose_yaw(data['p'][1].pose.pose)):
        raise RuntimeError('obstacle distance guard: corridor occupied at start')
    print(f'NAV_START base=({ox:.3f},{oy:.3f}) goal=({gx:.3f},{gy:.3f}) path_m={length:.3f}')
    goal.header.stamp=rospy.Time.now()
    started=last_progress=time.monotonic()
    client.send_goal(MoveBaseGoal(target_pose=goal))
    sent=True
    best_x=0.
    route_heading=math.atan2(gy-oy,gx-ox)
    rc,rs=math.cos(route_heading),math.sin(route_heading)
    route_forward=math.hypot(gx-ox,gy-oy)
    start_heading = entry_heading if full_route else route_heading
    best_start_heading_error=abs(angle(yaw-start_heading))
    best_yaw_error=math.inf
    prev=poses[-1]
    station = 0.0
    active_station = 0.0
    last_plan = started
    last_approved_plan = started
    active_segments = None
    deadline = started + (length/.07+35.0 if full_route else 58.0)
    while time.monotonic()<deadline:
        now=time.monotonic()
        if gui.poll() is not None: raise RuntimeError('RViz closed')
        p=current(now,'p',.27).pose.pose
        vel=current(now,'v',.15).twist
        local=current(now,'l',.85)
        current(now,'q',.40)
        dx,dy=p.position.x-ox,p.position.y-oy
        forward,lateral=rc*dx+rs*dy,-rs*dx+rc*dy
        yaw_diff=angle(pose_yaw(p)-yaw)
        sample=poses[-1]
        if sample[0]!=prev[0] and math.hypot(sample[1]-prev[1],sample[2]-prev[2])>.10:
            raise RuntimeError('localization jumped')
        prev=sample
        if not all(map(math.isfinite,(forward,lateral,yaw_diff,vel.linear.x,vel.angular.z))):
            raise RuntimeError('invalid motion feedback')
        if full_route:
            robot_xy = (p.position.x,p.position.y)
            if not static_clear(static,*robot_xy):
                raise RuntimeError('robot footprint lost static map clearance')
            plan_time, candidate = data.get('plan',(0.0,None))
            if plan_time>last_plan:
                updated = approve_execution_path(candidate,(gx,gy),robot_xy,static,local)
                if updated:
                    active_segments, active_station = updated, 0.0
                    last_approved_plan = plan_time
                last_plan=plan_time
            station, _ = path_progress(segments,*robot_xy,station)
            if active_segments is None:
                pub.publish(Twist())
                if now-started>3.0:
                    raise RuntimeError('no approved execution path from Navfn')
                time.sleep(.035)
                continue
            if now-last_approved_plan>3.0:
                raise RuntimeError('approved Navfn execution path went stale')
            active_station, path_error = path_progress(active_segments,*robot_xy,active_station)
            if path_error>.55:
                raise RuntimeError(f'left approved path: station={station:.2f} cross_track={path_error:.2f}')
        elif forward<-.08 or forward>route_forward+.18 or abs(lateral)>.55 or abs(yaw_diff)>.78:
            raise RuntimeError('motion outside test bounds')
        if abs(vel.linear.x)>.24 or abs(vel.angular.z)>.30:
            raise RuntimeError('motion outside test bounds')
        yaw_now=pose_yaw(p)
        if obstacle_within_margin(local,p.position.x,p.position.y,yaw_now):
            raise RuntimeError('obstacle distance guard: object in forward corridor')
        lookahead=min(.45,math.hypot(p.position.x-gx,p.position.y-gy))
        if any(not 0<=cell(local,p.position.x+math.cos(yaw_now)*s,p.position.y+math.sin(yaw_now)*s)<80 for s in (0.,lookahead/2,lookahead)):
            raise RuntimeError('obstacle in forward corridor')
        if bridge.poll() is not None or pub.get_num_connections()!=2: raise RuntimeError('velocity link lost')
        state=client.get_state()
        if state==3:
            reached=True
            print(f'NAV_SUCCEEDED forward_m={forward:.3f} lateral_m={lateral:.3f} elapsed={now-started:.2f}')
            break
        if state not in (0,1): raise RuntimeError(f'navigation action state {state}')
        progress = station if full_route else forward
        if progress>best_x+.025:
            best_x,last_progress=progress,now
        goal_dist=math.hypot(p.position.x-gx,p.position.y-gy)
        goal_heading_error=abs(angle(pose_yaw(p)-gyaw))
        start_heading_error=abs(angle(pose_yaw(p)-start_heading))
        if progress<.35 and start_heading_error<best_start_heading_error-.025:
            best_start_heading_error,last_progress=start_heading_error,now
        if goal_dist<.16 and goal_heading_error<best_yaw_error-.018:
            best_yaw_error,last_progress=goal_heading_error,now
        if now-last_progress>5.5:
            raise RuntimeError(f'no navigation progress along_m={progress:.3f} goal_dist={goal_dist:.3f} heading_error={goal_heading_error:.3f}')
        if now-started>.65 or 'c' in data:
            t,m=data.get('c',(-math.inf,None))
            if t>=started and now-t<.32:
                if not all(map(math.isfinite,(m.linear.x,m.angular.z))): raise RuntimeError('invalid planner output')
                cmd=Twist()
                cmd.linear.x=min(.14,max(0.,m.linear.x))
                cmd.angular.z=min(.18,max(-.18,m.angular.z))
                issued |= abs(cmd.linear.x)+abs(cmd.angular.z)>1e-4
                pub.publish(cmd)
            elif now-started>1.25:
                raise RuntimeError('planner velocity stale')
        time.sleep(.035)
    else:
        raise RuntimeError('navigation time limit')
except (Exception,KeyboardInterrupt) as exc:
    print(f'NAV_ABORT {type(exc).__name__}: {exc}')
finally:
    if bridge is not None:
        for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
            signal.signal(sig,signal.SIG_IGN)
        pub.publish(Twist())
        if sent and not reached: client.cancel_goal()
        until=time.monotonic()+1.35
        while time.monotonic()<until and bridge.poll() is None:
            pub.publish(Twist())
            time.sleep(.035)
        tail=[v for v in speeds.copy() if time.monotonic()-v[0]<.38]
        stop=len(tail)>=10 and all(abs(v)+abs(w)<.035 for _,v,w in tail)
        print('STOP_CONFIRMED' if stop else 'STOP_UNCONFIRMED')
        if issued:
            p=data['p'][1].pose.pose.position
            print(f'FINAL xy=({p.x:.3f},{p.y:.3f}) distance_to_goal_m={math.hypot(p.x-gx,p.y-gy):.3f} heading_error_rad={abs(angle(poses[-1][3]-gyaw)):.3f} forward_m={rc*(p.x-ox)+rs*(p.y-oy):.3f} yaw_change_rad={angle(poses[-1][3]-yaw):.3f}')
            if reached and stop: status=0
        if bridge.poll() is None:
            bridge.send_signal(signal.SIGINT)
            try:
                bridge.wait(timeout=2)
            except subprocess.TimeoutExpired:
                bridge.terminate()
                bridge.wait(timeout=2)
    for sub in subs:
        sub.unregister()
    if gui is not None and gui.poll() is None:
        gui.terminate()
    if not issued and mode!='check': print('NO_NONZERO_COMMAND')
sys.exit(status)
