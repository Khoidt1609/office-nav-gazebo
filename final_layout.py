"""Imported showcase geometry (metres, Gazebo/map coordinates).

The static SDF is the authoritative source for furniture, wall colors, camera
and delivery markers. Only the independent patrol lanes are configured here.
"""
from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET

WIDTH, HEIGHT = 22.0, 14.0
WALL = 0.16
DOOR = 2.8
CORRIDOR = 4.24
SPAWN = (-9.5, 0.0, 0.0)
RESOLUTION = 0.05
MAP_MARGIN = 1.0
HERE = Path(__file__).resolve().parent

@dataclass(frozen=True)
class Box:
    name: str
    x: float
    y: float
    sx: float
    sy: float
    h: float
    color: tuple

@dataclass(frozen=True)
class Lane:
    name: str
    start: tuple
    end: tuple
    speed: float
    pause: float
    color: str
    radius: float = 0.25

# Preserve the user's preferred world visually and geometrically.
structure = ET.parse(HERE/'office_final.world').find("world/model[@name='office_structure']/link")
BOXES = []
for collision in structure.findall('collision'):
    name = collision.get('name').removesuffix('_collision')
    x,y,z,roll,pitch,yaw = map(float,collision.findtext('pose').split())
    assert (roll,pitch,yaw)==(0.,0.,0.), name
    sx,sy,h = map(float,collision.findtext('geometry/box/size').split())
    visual = structure.find(f"visual[@name='{name}_visual']")
    color = tuple(map(float,visual.findtext('material/diffuse').split()[:3]))
    BOXES.append(Box(name,x,y,sx,sy,h,color))

ROOMS = [('Hành chính',-7.5,1),('Phòng in',0,1),('Phòng họp',7.5,1),
         ('Lễ tân',-7.5,-1),('Lưu trữ',0,-1),('Nhân viên',7.5,-1)]
GOALS = {}
for visual in structure.findall('visual'):
    name=visual.get('name')
    if name.startswith('station_') and name!='station_home_visual':
        x,y,*_=map(float,visual.findtext('pose').split())
        GOALS[name.removeprefix('station_').removesuffix('_visual')]=(x,y,1.57079632679 if y>0 else -1.57079632679)

# The previous map's corridor routes. Move orange walker 0.7 m further from
# start to avoid its old early encounter. Retain the rebuild's lower speeds.
LANES = [
    Lane('walker_1', (-7.7,-1.4), (-7.7,1.4), 0.20, 1.5, 'Orange'),
    Lane('walker_2', (-1.8,1.4), (-1.8,-1.4), 0.22, 1.8, 'Blue'),
    Lane('walker_3', (8.8,-1.4), (8.8,1.4), 0.20, 1.2, 'Purple'),
    Lane('walker_4', (-6.5,.95), (-3.7,.95), 0.22, 1.5, 'Green'),
    Lane('cart_1', (2.2,-.95), (5.6,-.95), 0.18, 1.2, 'Yellow', 0.36),
]
