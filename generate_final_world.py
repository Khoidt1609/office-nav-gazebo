#!/usr/bin/env python3
"""Keep the imported visual world; synchronize dynamic world, map and plan."""
from pathlib import Path
import copy
import xml.etree.ElementTree as ET
from final_layout import *
import numpy as np

HERE=Path(__file__).resolve().parent

def world(dynamic):
    tree=ET.parse(HERE/'office_final.world')
    if dynamic:
        w=tree.find('world')
        props=ET.parse(HERE/'office_final_dynamic.world')
        for lane in LANES:
            obj=copy.deepcopy(props.find(f"world/model[@name='{lane.name}']"))
            obj.find('pose').text=f'{lane.start[0]} {lane.start[1]} 0 0 0 0'
            w.append(obj)
    ET.indent(tree,space='  ')
    return tree.getroot()

def occupancy():
    # Repeat the original imported geometry-to-PGM algorithm (same grid).
    ox,oy=-WIDTH/2-MAP_MARGIN,-HEIGHT/2-MAP_MARGIN
    nx,ny=round((WIDTH+2*MAP_MARGIN)/RESOLUTION),round((HEIGHT+2*MAP_MARGIN)/RESOLUTION)
    x=ox+(np.arange(nx)+.5)*RESOLUTION
    y=oy+(np.arange(ny)+.5)*RESOLUTION
    grid=np.where((abs(y[:,None])<HEIGHT/2)&(abs(x[None,:])<WIDTH/2),254,128).astype(np.uint8)
    for b in BOXES:
        mask=(abs(x[None,:]-b.x)<=b.sx/2+RESOLUTION/2)&(abs(y[:,None]-b.y)<=b.sy/2+RESOLUTION/2)
        grid[mask]=0
    return grid,ox,oy

def plot():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig,ax=plt.subplots(figsize=(13,8.5))
    fig.patch.set_facecolor('#f7f9fb')
    ax.set_facecolor('#f7f9fb')
    ax.add_patch(Rectangle((-11,-7),22,14,facecolor='#eeebe5'))
    ax.add_patch(Rectangle((-11,-CORRIDOR/2),22,CORRIDOR,facecolor='#d5dfe6'))
    for b in BOXES:
        ax.add_patch(Rectangle((b.x-b.sx/2,b.y-b.sy/2),b.sx,b.sy,facecolor=b.color,edgecolor='#43515a',lw=.45))
    for name,x,side in ROOMS:
        ax.text(x,side*6.04,name,ha='center',va='center',fontsize=11,weight='bold',color='#243444')
    for name,(x,y,_) in GOALS.items():
        ax.scatter(x,y,s=90,color='#187d62',edgecolors='white',zorder=6)
    colors={'Orange':'#d97706','Blue':'#2563eb','Green':'#16a34a','Purple':'#9333ea','Yellow':'#a16207'}
    for lane in LANES:
        c=colors[lane.color]
        ax.annotate('',xy=lane.end,xytext=lane.start,arrowprops=dict(arrowstyle='<->',color=c,lw=2,linestyle='--'))
        ax.scatter(*lane.start,s=38,color=c,zorder=5)
        ax.text(lane.start[0]+.16,lane.start[1]+.16,lane.name,fontsize=9,color=c,weight='bold')
    ax.plot(*SPAWN[:2],marker='>',markersize=11,color='#111827')
    ax.text(SPAWN[0],SPAWN[1]-.43,'START',ha='center',weight='bold')
    ax.set(xlim=(-11.7,11.7),ylim=(-7.6,7.6),aspect='equal',xlabel='Gazebo world x (m)',ylabel='Gazebo world y (m)')
    ax.set_xticks(range(-10,11,2));ax.set_yticks(range(-6,7,2));ax.grid(alpha=.16)
    fig.suptitle('VĂN PHÒNG CUỐI KỲ',fontsize=21,weight='bold',color='#243444',y=.96)
    ax.set_title('22 × 14 m  |  Cửa 2,8 m  |  Hành lang 4,24 m  |  5 vật cản động',fontsize=12,color='#526170',pad=10)
    fig.text(.5,.025,'Điểm xanh: giao nhận  ·  Mũi tên nét đứt: tuyến chuyển động độc lập',ha='center',fontsize=10,color='#405264')
    fig.subplots_adjust(left=.065,right=.965,bottom=.105,top=.87)
    fig.savefig(HERE/'floor_plan_final.png',dpi=160)
    plt.close(fig)

def main():
    # Static SDF is NOT regenerated or visually altered.
    ET.ElementTree(world(True)).write(HERE/'office_final_dynamic.world',encoding='utf-8',xml_declaration=True)
    grid,ox,oy=occupancy()
    with (HERE/'map/office_final.pgm').open('wb') as f:
        f.write(f'P5\n{grid.shape[1]} {grid.shape[0]}\n255\n'.encode()+grid[::-1].tobytes())
    (HERE/'map/office_final.yaml').write_text(
        f'image: office_final.pgm\nmode: trinary\nresolution: {RESOLUTION}\norigin: [{ox}, {oy}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    plot()

if __name__=='__main__': main()
