import math
import unittest
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET
from collections import deque

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from final_layout import *
from speed_guard_logic import limit_velocity
from final_patrol_manager import LaneController
from generate_final_world import occupancy
from final_robot_model import guarded_model
import numpy as np
import yaml

def clearance(x,y,b):
    return math.hypot(max(abs(x-b.x)-b.sx/2,0),max(abs(y-b.y)-b.sy/2,0))

class TestFinal(unittest.TestCase):
    def test_every_lane_clear(self):
        samples=[]
        for lane in LANES:
            pts=[]
            for t in np.linspace(0,1,151):
                x=lane.start[0]+t*(lane.end[0]-lane.start[0])
                y=lane.start[1]+t*(lane.end[1]-lane.start[1])
                pts.append((x,y))
                self.assertGreater(min(clearance(x,y,b) for b in BOXES),lane.radius+.10, lane.name)
                self.assertGreater(math.hypot(x-SPAWN[0],y-SPAWN[1]),1.5, lane.name)
            samples.append(np.array(pts))
        for i,a in enumerate(samples):
            for j,b in enumerate(samples[:i]):
                d=np.linalg.norm(a[:,None,:]-b[None,:,:],axis=2).min()
                self.assertGreater(d,LANES[i].radius+LANES[j].radius+.15)
    def test_goals_and_connected_map(self):
        grid,ox,oy=occupancy()
        # BFS on conservative occupancy expanded by .30 m for the Waffle.
        occupied=grid!=254
        free=~occupied.copy()
        pixels=math.ceil(.30/RESOLUTION)
        for dx in range(-pixels,pixels+1):
            for dy in range(-pixels,pixels+1):
                if dx*dx+dy*dy<=pixels*pixels:
                    free &= ~np.roll(np.roll(occupied,dx,axis=1),dy,axis=0)
        def cell(p):
            return int((p[1]-oy)/RESOLUTION),int((p[0]-ox)/RESOLUTION)
        start=cell(SPAWN)
        self.assertTrue(free[start])
        seen={start}; todo=deque([start])
        while todo:
            y,x=todo.popleft()
            for yy,xx in [(y+1,x),(y-1,x),(y,x+1),(y,x-1)]:
                if 0<=yy<free.shape[0] and 0<=xx<free.shape[1] and free[yy,xx] and (yy,xx) not in seen:
                    seen.add((yy,xx));todo.append((yy,xx))
        for name,p in GOALS.items():
            self.assertIn(cell(p),seen,name)
        pgm=ROOT/'map/office_final.pgm'
        header=f'P5\n{grid.shape[1]} {grid.shape[0]}\n255\n'.encode()
        self.assertEqual(pgm.read_bytes(),header+grid[::-1].tobytes())
    def test_worlds_match(self):
        def static(path):
            return {m.get('name'):ET.canonicalize(ET.tostring(m), strip_text=True) for m in ET.parse(path).findall('world/model') if m.findtext('static')=='true'}
        self.assertEqual(static(ROOT/'office_final.world'),static(ROOT/'office_final_dynamic.world'))
        root=ET.parse(ROOT/'office_final_dynamic.world')
        for lane in LANES:
            model=root.find(f"world/model[@name='{lane.name}']")
            self.assertIsNotNone(model)
            self.assertEqual(tuple(map(float,model.findtext('pose').split()[:2])),lane.start)
            self.assertEqual(model.findtext('plugin/ros/namespace'),lane.name)
    def test_guard(self):
        self.assertEqual(limit_velocity(.26,.6,[(2.,0)]).linear,.26)
        self.assertEqual(limit_velocity(.26,.6,[(.3,0)]).linear,0)
        s=limit_velocity(.26,.6,[(.8,.1)])
        self.assertEqual(s.state,'SLOW')
        self.assertTrue(0<s.linear<.26)
        self.assertEqual(s.angular,.6)
        self.assertEqual(limit_velocity(.03,.6,[(.8,.1)]).linear,.03)
        self.assertEqual(limit_velocity(.26,.6,[(.3,.6)]).linear,.26)
        self.assertEqual(limit_velocity(-.26,.6,[(-.3,0)]).linear,0)
        self.assertEqual(limit_velocity(0,.6,[(.6,0)]).angular,.6)
        self.assertEqual(limit_velocity(0,.6,[(.15,.12)]).angular,0)
    def test_patrol_cycles(self):
        for spec in LANES:
            lane=LaneController(spec); pos=spec.start[lane.axis]
            commands=[]; progress=[]
            for i in range(2400):
                t=.05*i
                lane.observe(pos,t)
                v,state=lane.step(t,.05,True)
                self.assertEqual(state,'READY')
                pos+=v*.05
                progress.append(lane.sign*(pos-spec.start[lane.axis]))
                commands.append(v)
            self.assertGreater(max(progress),lane.patrol.length-.06)
            self.assertLess(max(progress),lane.patrol.length+.05)
            self.assertGreater(min(progress),-.05)
            self.assertLess(min(commands),0);self.assertGreater(max(commands),0)
            self.assertEqual(lane.step(200,.05,True),(0.,'STALE_ODOM'))
    def test_robot_patch(self):
        with tempfile.TemporaryDirectory() as d:
            a=Path(d)/'a.sdf';b=Path(d)/'b.sdf'
            a.write_text('<sdf><model><plugin filename="libgazebo_ros_diff_drive.so"><ros><remapping>cmd_vel:=foo</remapping><remapping>odom:=odom</remapping></ros><command_topic>cmd_vel</command_topic></plugin><plugin filename="lidar.so"/></model></sdf>')
            guarded_model(a,b)
            root=ET.parse(b)
            self.assertEqual([x.text for x in root.findall('.//remapping')],['odom:=odom','cmd_vel:=/cmd_vel_guarded'])
            self.assertIsNotNone(root.find('.//plugin[@filename="lidar.so"]'))
    def test_nav_profile(self):
        a=yaml.safe_load((ROOT/'nav2_astar.yaml').read_text())
        b=yaml.safe_load((ROOT/'nav2_final.yaml').read_text())
        self.assertTrue(b['planner_server']['ros__parameters']['GridBased']['use_astar'])
        self.assertTrue(b['amcl']['ros__parameters']['set_initial_pose'])
        pose=b['amcl']['ros__parameters']['initial_pose']
        self.assertEqual((pose['x'],pose['y'],pose['yaw']),SPAWN)
        c=a['controller_server']['ros__parameters']['FollowPath'].copy()
        c['debug_trajectory_details']=False
        self.assertEqual(c,b['controller_server']['ros__parameters']['FollowPath'])
        for node in ('amcl','controller_server','planner_server','bt_navigator','velocity_smoother'):
            self.assertTrue(b[node]['ros__parameters']['use_sim_time'])

if __name__=='__main__': unittest.main()
