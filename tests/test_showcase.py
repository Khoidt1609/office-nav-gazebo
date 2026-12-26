import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from final_layout import BOXES,GOALS,SPAWN,LANES
from delivery_logic import PICKUPS,DROPOFFS
from showcase_scene import (CARGO_NAME,CARGO_SIZE,STATIONS,STATE_NAMESPACE,
                            add_visual_tray,make_showcase_world,parcel_ground_pose)
from cargo_visual import ParcelState,HIDDEN,ON_ROBOT


def status(state,carrying,pickup='printing',dropoff='admin'):
    return {'state':state,'carrying':carrying,'pickup':pickup,'dropoff':dropoff}


def canon(element):
    return ET.canonicalize(ET.tostring(element),strip_text=True)


class TestShowcase(unittest.TestCase):
    def test_unchanged_collision_and_dynamic_geometry(self):
        with tempfile.TemporaryDirectory() as d:
            for source in ['office_final.world','office_final_dynamic.world']:
                result=Path(d)/source
                make_showcase_world(ROOT/source,result)
                before=ET.parse(ROOT/source)
                after=ET.parse(result)
                self.assertEqual([canon(c) for c in before.findall('.//collision')],
                                 [canon(c) for c in after.findall('.//collision')])
                for lane in LANES:
                    a=before.find(f"world/model[@name='{lane.name}']")
                    if a is not None:
                        self.assertEqual(canon(a),canon(after.find(f"world/model[@name='{lane.name}']")))
                self.assertEqual(canon(before.find('world/physics')),canon(after.find('world/physics')))

    def test_visual_only_parcel_and_service(self):
        with tempfile.TemporaryDirectory() as d:
            out=Path(d)/'demo.world'
            make_showcase_world(ROOT/'office_final.world',out)
            root=ET.parse(out)
            model=root.find(f"world/model[@name='{CARGO_NAME}']")
            self.assertIsNotNone(model)
            self.assertFalse(model.findall('.//collision'))
            self.assertEqual(model.findtext('link/gravity'),'false')
            self.assertEqual(model.findtext('link/kinematic'),'true')
            self.assertLess(float(model.findtext('pose').split()[2]),-1.)
            plugin=root.find("world/plugin[@name='office_showcase_state']")
            self.assertEqual(plugin.get('filename'),'libgazebo_ros_state.so')
            self.assertEqual(plugin.findtext('ros/namespace'),STATE_NAMESPACE)

    def test_station_markers_keep_centers(self):
        with tempfile.TemporaryDirectory() as d:
            out=Path(d)/'demo.world'
            make_showcase_world(ROOT/'office_final.world',out)
            link=ET.parse(out).find("world/model[@name='office_structure']/link")
            for key in STATIONS:
                pose=GOALS[key] if key!='home' else SPAWN
                visual=link.find(f"visual[@name='station_{key}_visual']")
                self.assertEqual(tuple(map(float,visual.findtext('pose').split()[:2])),pose[:2])
                self.assertIsNotNone(link.find(f"visual[@name='demo_border_{key}_north']"))
                labels=[v for v in link.findall('visual') if v.get('name','').startswith(f'demo_label_{key}_')]
                self.assertTrue(labels,key)
            names=[v.get('name') for v in link.findall('visual')]
            self.assertEqual(len(names),len(set(names)))

    def test_cargo_disabled_fallback(self):
        with tempfile.TemporaryDirectory() as d:
            out=Path(d)/'demo.world'
            make_showcase_world(ROOT/'office_final.world',out,cargo=False)
            root=ET.parse(out)
            self.assertIsNone(root.find(f"world/model[@name='{CARGO_NAME}']"))
            self.assertIsNone(root.find("world/plugin[@name='office_showcase_state']"))
            self.assertIsNotNone(root.find(".//visual[@name='demo_border_home_north']"))

    def test_tray_is_visual_and_keeps_original_plugins(self):
        with tempfile.TemporaryDirectory() as d:
            model=Path(d)/'robot.sdf'
            model.write_text('<sdf><model><link name="base_link"><collision name="body"/>'
                             '<inertial><mass>1</mass></inertial></link>'
                             '<plugin name="drive" filename="drive.so"/></model></sdf>')
            before=ET.parse(model)
            add_visual_tray(model)
            after=ET.parse(model)
            self.assertEqual(canon(before.find('.//collision')),canon(after.find('.//collision')))
            self.assertEqual(canon(before.find('.//inertial')),canon(after.find('.//inertial')))
            self.assertEqual(canon(before.find('.//plugin')),canon(after.find('.//plugin')))
            self.assertEqual(len(after.findall(".//link[@name='base_link']/visual")),3)
            self.assertIsNotNone(after.find(".//visual[@name='demo_cargo_tray']"))

    def test_parcel_station_placement_is_clear(self):
        for station in [*PICKUPS.values(),*DROPOFFS.values()]:
            x,y,z,_=parcel_ground_pose(station.pose)
            self.assertGreater(z,0.)
            self.assertGreater(math.hypot(x-station.pose[0],y-station.pose[1]),.45)
            for b in BOXES:
                clearance=math.hypot(max(abs(x-b.x)-b.sx/2,0),max(abs(y-b.y)-b.sy/2,0))
                self.assertGreater(clearance,math.hypot(*CARGO_SIZE[:2])/2,station.key)

    def test_visual_mission_lifecycle(self):
        p=ParcelState()
        self.assertEqual(p.command,HIDDEN)
        for state in ('WAITING_NAV2','GOING_TO_PICKUP','LOADING'):
            self.assertTrue(p.update(status(state,False)))
            self.assertEqual(p.command.mode,'AT_PICKUP')
        for state in ('LOADED','GOING_TO_DROPOFF','UNLOADING'):
            self.assertTrue(p.update(status(state,True)))
            self.assertEqual(p.command,ON_ROBOT)
        for state in ('DELIVERED','RETURNING','COMPLETED'):
            self.assertTrue(p.update(status(state,False)))
            self.assertEqual(p.command.mode,'AT_DROPOFF')
        self.assertEqual(p.command.pose,parcel_ground_pose(DROPOFFS['admin'].pose))

    def test_failure_cancellation_and_restart(self):
        p=ParcelState()
        p.update(status('WAITING_NAV2',False))
        p.update(status('FAILED',False))
        self.assertEqual(p.command.mode,'AT_PICKUP')
        p.update(status('LOADED',True))
        p.update(status('CANCELED',True))
        self.assertEqual(p.command,ON_ROBOT)
        p.update(status('DELIVERED',False))
        p.update(status('FAILED',False))
        self.assertEqual(p.command.mode,'AT_DROPOFF')
        p.update(status('GOING_TO_PICKUP',False))  # new mission even if first report was missed
        self.assertEqual(p.command.mode,'AT_PICKUP')
        p.reset()
        self.assertEqual(p.command,HIDDEN)

    def test_all_routes_and_invalid_reports(self):
        for pickup in PICKUPS:
            for dropoff in DROPOFFS:
                p=ParcelState()
                p.update(status('WAITING_NAV2',False,pickup,dropoff))
                self.assertEqual(p.command.pose,parcel_ground_pose(PICKUPS[pickup].pose))
                p.update(status('LOADED',True,pickup,dropoff))
                self.assertEqual(p.command,ON_ROBOT)
                p.update(status('DELIVERED',False,pickup,dropoff))
                self.assertEqual(p.command.pose,parcel_ground_pose(DROPOFFS[dropoff].pose))
                before=p.command
                for invalid in (None,[],{},status('bad',False),status('LOADED','true'),
                                status('LOADED',True,pickup='unknown')):
                    self.assertFalse(p.update(invalid))
                    self.assertEqual(p.command,before)


if __name__=='__main__':
    unittest.main()
