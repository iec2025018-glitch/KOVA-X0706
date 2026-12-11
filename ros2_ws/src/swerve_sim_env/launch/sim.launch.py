"""One launch file for both world suites of swerve_sim_env.

  ros2 launch swerve_sim_env sim.launch.py world:=yosemite                 # Suite A
  ros2 launch swerve_sim_env sim.launch.py world:=yosemite spawn:=marsh
  ros2 launch swerve_sim_env sim.launch.py world:=rt_rubicon               # Suite B
  ros2 launch swerve_sim_env sim.launch.py world:=rt_maze gui:=false metrics:=true

Worlds come from config/yosemite_real/worlds.yaml and config/roboterrain/worlds.yaml.
Only the chosen suite's models/<suite> folder is put on GZ_SIM_RESOURCE_PATH, so a world
can never pick up the other suite's assets.
"""
import os
import shutil
import subprocess

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import sys
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import masq_dds    # noqa: E402  Fast DDS large-data profile (sim default)

PKG = 'swerve_sim_env'
SUITES = {'yosemite_real': 'config/yosemite_real/worlds.yaml',
          'roboterrain': 'config/roboterrain/worlds.yaml'}


def registry():
    share = get_package_share_directory(PKG)
    out = {}
    for suite, rel in SUITES.items():
        p = os.path.join(share, rel)
        if os.path.exists(p):
            with open(p) as f:
                for k, v in (yaml.safe_load(f) or {}).items():
                    v['suite'] = suite
                    out[k] = v
    return out


def nvidia_ok():
    """nvidia-smi fails after a driver package upgrade until the next reboot."""
    return shutil.which('nvidia-smi') is not None and subprocess.run(
        ['nvidia-smi'], capture_output=True).returncode == 0


def robot_description(wind_links):
    import xacro
    rig = get_package_share_directory('swerve_test_rig')
    doc = xacro.process_file(os.path.join(rig, 'urdf', 'swerve_rig.urdf.xacro'),
                             mappings={'controllers': os.path.join(rig, 'config', 'controllers.yaml')})
    urdf = doc.toxml()
    if wind_links:   # WindEffects only pushes links that opt in
        extra = ''.join(f'<gazebo reference="{n}"><enable_wind>true</enable_wind></gazebo>' for n in wind_links)
        urdf = urdf.replace('</robot>', extra + '</robot>')
    return urdf


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    share = get_package_share_directory(PKG)
    worlds = registry()
    key = arg('world')
    if key not in worlds:
        raise RuntimeError(f'world:={key} unknown; available: {", ".join(sorted(worlds))}')
    w = worlds[key]
    suite = w['suite']
    actions = [LogInfo(msg=f'[{PKG}] world {key} ({suite}): {w.get("description", "")}')]

    res_path = [os.path.join(share, 'models', suite)] + \
        [p for p in os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(os.pathsep) if p and 'swerve_sim_env' not in p]
    plug_path = [os.path.join(get_package_prefix(PKG), 'lib')] + \
        [p for p in os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '').split(os.pathsep) if p]
    actions += [SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join(res_path)),
                SetEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', os.pathsep.join(plug_path))]

    nv = arg('nvidia') == 'true' or (arg('nvidia') == 'auto' and nvidia_ok())
    if nv:
        actions += [SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
                    SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia')]
        if arg('gui') == 'false':
            actions.append(SetEnvironmentVariable('__EGL_VENDOR_LIBRARY_FILENAMES',
                                                  '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'))
    sdf = os.path.join(share, w['sdf'])
    if arg('terrain_robot') == 'masqiller':
        # point the soil/terrain physics (TerrainZones) at masqiller instead of the built-in swerve_rig:
        # a patched copy of the world with masqiller's name and wheel size (80 x 30 mm)
        import re
        txt = open(sdf).read()
        txt = re.sub(r'<model_name>swerve_rig</model_name>', '<model_name>masqiller</model_name>', txt)
        txt = re.sub(r'<wheel_radius>0\.075</wheel_radius>', '<wheel_radius>0.040</wheel_radius>', txt)
        txt = re.sub(r'<wheel_width>0\.05</wheel_width>', '<wheel_width>0.030</wheel_width>', txt)
        out = os.path.join(os.path.expanduser('~'), '.ros', 'masqiller_sim', 'world_' + os.path.basename(sdf))
        os.makedirs(os.path.dirname(out), exist_ok=True)
        open(out, 'w').write(txt)
        sdf = out
    if arg('rtf_cap') == 'false':
        if arg('gui') == 'true':
            actions.append(LogInfo(msg=f'[{PKG}] rtf_cap:=false ignored with the GUI (real-time factor stays 1.0)'))
        else:
            # headless test runs: real_time_factor 0 = step as fast as the machine allows (sim time unchanged)
            import re
            txt = open(sdf).read()
            txt, k = re.subn(r'(<physics\b[^>]*>.*?<real_time_factor>)[^<]*(</real_time_factor>)', r'\g<1>0\g<2>', txt,
                             count=1, flags=re.S)
            if k == 0:
                txt = re.sub(r'(<physics\b[^>]*>)', r'\1<real_time_factor>0</real_time_factor>', txt, count=1)
            out = os.path.join(os.path.expanduser('~'), '.ros', 'masqiller_sim',
                               'world_nocap_' + os.path.basename(sdf))
            os.makedirs(os.path.dirname(out), exist_ok=True)
            open(out, 'w').write(txt)
            sdf = out
            actions.append(LogInfo(msg=f'[{PKG}] rtf_cap:=false: real_time_factor 0 (as fast as possible), {out}'))
    split = arg('gui') == 'true' and arg('split_gui') == 'true'
    if arg('gui') == 'true' and not split:
        gz_args = f'-r {sdf}'
    else:
        gz_args = f'-r -s --headless-rendering {sdf}' if nv else f'-r -s {sdf}'
    if split:
        # server with its own headless (EGL) sensor rendering + the GUI as a separate process:
        # robots spawned later (spawn_masqiller.launch.py) start their sensors' rendering in a
        # context of their own instead of inside the GUI's process.
        egl = {'__EGL_VENDOR_LIBRARY_FILENAMES': '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'} if nv else {}
        actions.append(ExecuteProcess(cmd=['gz', 'sim'] + gz_args.split(), output='screen',
                                      additional_env=egl, on_exit=Shutdown()))
        actions.append(ExecuteProcess(cmd=['gz', 'sim', '-g'], output='screen'))
    else:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'),
                                                       'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()))
    actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                        parameters=[{'config_file': os.path.join(share, w['bridge'])}]))

    sim_time = {'use_sim_time': True}
    for n in w.get('extra_nodes') or []:
        when = n.get('when', 'always')
        if when == 'always' or arg(when) == 'true':
            actions.append(Node(package=PKG, executable=n['executable'], output='screen',
                                parameters=[sim_time, n.get('parameters', {})]))

    if arg('robot') != 'true':
        return actions

    spawn = dict(w.get('spawn', {}))
    if arg('spawn') != 'default':
        named = w.get('spawns', {})
        if arg('spawn') not in named:
            raise RuntimeError(f'spawn:={arg("spawn")} not defined for {key}; options: default, {", ".join(named)}')
        spawn = dict(named[arg('spawn')])
    for k in ('x', 'y', 'z', 'yaw'):
        if arg(k) != '':
            spawn[k] = float(arg(k))
    wind_links = w.get('wind_links', ['base_link']) if arg('wind_on_robot') == 'true' else []
    description = robot_description(wind_links)
    rig = get_package_share_directory('swerve_test_rig')
    create = Node(package='ros_gz_sim', executable='create', output='screen',
                  arguments=['-topic', 'robot_description', '-name', 'swerve_rig', '-world', w['world_name'],
                             '-x', str(spawn.get('x', 0.0)), '-y', str(spawn.get('y', 0.0)),
                             '-z', str(spawn.get('z', 0.3)), '-Y', str(spawn.get('yaw', 0.0))])
    controllers = Node(package='controller_manager', executable='spawner', output='screen',
                       arguments=['joint_state_broadcaster', 'steering_controller', 'drive_controller',
                                  'scissor_controller', '--controller-manager-timeout', '180',
                                  '--switch-timeout', '120', '--service-call-timeout', '120',
                                  '--param-file', os.path.join(rig, 'config', 'controllers.yaml')])
    actions += [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}, sim_time]),
        create,
        RegisterEventHandler(OnProcessExit(target_action=create, on_exit=[controllers])),
        Node(package='swerve_test_rig', executable='swerve_kinematics.py', output='screen', parameters=[sim_time]),
    ]
    return actions


def generate_launch_description():
    try:
        names = sorted(registry())
    except Exception:
        names = []
    return LaunchDescription(masq_dds.actions('sim') + [
        DeclareLaunchArgument('world', default_value='yosemite',
                              description='world key: ' + (', '.join(names) or 'see config/*/worlds.yaml')),
        DeclareLaunchArgument('spawn', default_value='default',
                              description='named start point (yosemite: meadow, marsh, sand, forest, trail, road, talus)'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('terrain_robot', default_value='swerve_rig', choices=['swerve_rig', 'masqiller'],
                              description='which robot the Yosemite soil physics acts on (use masqiller with robot:=false + spawn_masqiller)'),
        DeclareLaunchArgument('split_gui', default_value='false', choices=['true', 'false'],
                              description='server (headless sensor rendering) and GUI as separate processes; '
                                          'use when spawning your own robot later'),
        DeclareLaunchArgument('robot', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('nvidia', default_value='auto', choices=['auto', 'true', 'false']),
        DeclareLaunchArgument('wind_on_robot', default_value='true', choices=['true', 'false'],
                              description='let WindEffects push the chassis (adds <enable_wind> to base_link)'),
        DeclareLaunchArgument('metrics', default_value='false', choices=['true', 'false'],
                              description='start the suite metrics collector, if the world has one'),
        DeclareLaunchArgument('rtf_cap', default_value='true', choices=['true', 'false'],
                              description='false (headless only): uncap the real-time factor (real_time_factor 0), '
                                          'for test runs; the GUI always keeps 1.0'),
        DeclareLaunchArgument('x', default_value=''),
        DeclareLaunchArgument('y', default_value=''),
        DeclareLaunchArgument('z', default_value=''),
        DeclareLaunchArgument('yaw', default_value=''),
        OpaqueFunction(function=setup),
    ])
