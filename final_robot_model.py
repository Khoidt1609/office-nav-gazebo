"""Patch only the Gazebo drive plugin's input on an installed Waffle SDF copy."""
import xml.etree.ElementTree as ET

def guarded_model(source, destination):
    tree=ET.parse(source)
    plugins=[p for p in tree.getroot().iter('plugin') if p.get('filename','').endswith('libgazebo_ros_diff_drive.so')]
    if len(plugins)!=1:
        raise RuntimeError('Expected exactly one Gazebo Classic differential-drive plugin in Waffle model.sdf')
    plugin=plugins[0]
    # ROS 2 diff drive supports remapping cmd_vel. Keep any original topic
    # setting at cmd_vel so the rule applies regardless of plugin build.
    command=plugin.find('command_topic')
    if command is not None:
        command.text='cmd_vel'
    ros=plugin.find('ros')
    if ros is None: ros=ET.SubElement(plugin,'ros')
    for remap in list(ros.findall('remapping')):
        if (remap.text or '').split(':=')[0].strip() in ('cmd_vel','/cmd_vel'):
            ros.remove(remap)
    ET.SubElement(ros,'remapping').text='cmd_vel:=/cmd_vel_guarded'
    tree.write(destination,encoding='utf-8',xml_declaration=False)
