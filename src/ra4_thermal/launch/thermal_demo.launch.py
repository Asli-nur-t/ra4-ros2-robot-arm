"""Asama 2: RA4 tutucu kol + sanal sicaklik sensoru + karar mekanizmasi + degerlendirici.

Baslatilanlar:
  1. RA4 simulasyonu (ra4_bringup/sim.launch.py; kol + tutucu kontrolculeri)
  2. Senaryodaki nesneler (hepsi ayni gri renkte: sicaklik gozle anlasilmaz) ve robotun
     arkasindaki uc birakma plakasi (SOGUK mavi, ILIK yesil, SICAK turuncu)
  3. /world/ra4_world/set_pose ve /control servis kopruleri (tutulan nesneyi tasimak,
     panelden duraklat/devam icin)
  4. virtual_thermo_sensor, thermal_reflex, object_carrier, thermal_eval node'lari
  5. Sicaklik paneli (thermal_visualizer) ve istege bagli RViz

Kullanim:
  ros2 launch ra4_thermal thermal_demo.launch.py                    # sabit senaryo
  ros2 launch ra4_thermal thermal_demo.launch.py seed:=3            # rastgele yerlesim (tekrarlanabilir)
  ros2 launch ra4_thermal thermal_demo.launch.py scene_file:=/yol/senaryo.yaml
  ros2 launch ra4_thermal thermal_demo.launch.py seed:=3 auto_exit:=true   # bitince kapanir
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, GroupAction,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WORLD = 'ra4_world'

OBJECT_SDF = (
    "<?xml version='1.0'?><sdf version='1.10'><model name='{name}'><static>{static}</static>"
    "<link name='link'>{gravity}<visual name='visual'><geometry><cylinder><radius>{r}</radius>"
    "<length>{h}</length></cylinder></geometry><material><ambient>0.42 0.42 0.45 1</ambient>"
    "<diffuse>0.52 0.52 0.55 1</diffuse></material></visual></link></model></sdf>")
# Nesnelerde carpisma geometrisi yok (bolge plakalari gibi): nesneler statik ve tasima kinematik
# (object_carrier). Carpisma kalsaydi, hiz komutuyla surulen kol statik bir nesneye degdiginde
# fizik cozucusu kararsizlasip kolu (NaN) yok edebiliyordu.

ZONE_SDF = (
    "<?xml version='1.0'?><sdf version='1.10'><model name='{name}'><static>true</static>"
    "<link name='link'><visual name='visual'><geometry><box><size>{sx} {sy} {sz}</size></box>"
    "</geometry><material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
    "</material></visual></link></model></sdf>")


def _truthy(text: str) -> bool:
    return text.strip().lower() in ('1', 'true', 'yes', 'on')


def _resolve_scene(context, share: str) -> str:
    from ra4_control.kinematics import default_geometry_path, load_geometry
    from ra4_thermal.thermal_core import (ThermalObject, generate_scene, load_gripper,
                                          plan_object_targets, save_scene)
    scene_file = LaunchConfiguration('scene_file').perform(context).strip()
    if scene_file:
        return os.path.realpath(os.path.expanduser(scene_file))
    seed = int(LaunchConfiguration('seed').perform(context))
    if seed <= 0:
        return os.path.join(share, 'config', 'scene_default.yaml')
    if seed > 1_000_000:
        raise ValueError('seed 1..1000000 olmali')
    geom = load_geometry()
    grip = load_gripper(default_geometry_path())

    def reachable(x, y):
        try:
            plan_object_targets(ThermalObject('t', x, y, 0.025, 0.07, 0.0, 'warm'), geom, grip)
            return True
        except ValueError:
            return False
    out_dir = os.path.expanduser('~/ra4_results/thermal/scenes')
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, f'scene_seed{seed}.yaml')
    save_scene(generate_scene(seed, reachable=reachable), path)
    return path


def _spawn(name, sdf, x, y, z, yaw=0.0):
    return Node(package='ros_gz_sim', executable='create', name=f'spawn_{name}',
                arguments=['-world', WORLD, '-name', name, '-string', sdf,
                           '-x', f'{x:.4f}', '-y', f'{y:.4f}', '-z', f'{z:.4f}',
                           '-Y', f'{yaw:.4f}'],
                output='screen')


def _setup(context):
    import math
    from ra4_thermal.thermal_core import ZONES, load_scene
    share = get_package_share_directory('ra4_thermal')
    params_file = LaunchConfiguration('params_file').perform(context).strip() or \
        os.path.join(share, 'config', 'thermal_params.yaml')
    seed = int(LaunchConfiguration('seed').perform(context))
    auto_exit = _truthy(LaunchConfiguration('auto_exit').perform(context))
    static = _truthy(LaunchConfiguration('object_static').perform(context))
    scene_file = _resolve_scene(context, share)
    scene = load_scene(scene_file)

    actions = [LogInfo(msg=f'[ra4_thermal] Senaryo: {scene_file} ({len(scene.objects)} nesne)')]
    for o in scene.objects:
        sdf = OBJECT_SDF.format(name=o.name, r=o.radius, h=o.height,
                                static='true' if static else 'false',
                                gravity='' if static else '<gravity>false</gravity>')
        actions.append(_spawn(o.name, sdf, o.x, o.y, o.height / 2))
    for label, z in ZONES.items():
        sdf = ZONE_SDF.format(name=f'zone_{label}', sx=z.size_radial, sy=z.size_tangential,
                              sz=z.thickness, r=z.color[0], g=z.color[1], b=z.color[2])
        cx, cy = z.center
        actions.append(_spawn(f'zone_{label}', sdf, cx, cy, z.thickness / 2,
                              math.radians(z.azimuth_deg)))

    common = [params_file, {'scene_file': scene_file}]
    actions += [
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='set_pose_bridge',
             arguments=[f'/world/{WORLD}/set_pose@ros_gz_interfaces/srv/SetEntityPose',
                        f'/world/{WORLD}/control@ros_gz_interfaces/srv/ControlWorld'],
             output='screen'),
        Node(package='ra4_thermal', executable='virtual_thermo_sensor',
             parameters=common + [{'seed': seed if seed > 0 else -1}], output='screen'),
        Node(package='ra4_thermal', executable='object_carrier',
             parameters=common + [{'world_name': WORLD}], output='screen'),
        Node(package='ra4_thermal', executable='thermal_reflex', parameters=common,
             output='screen'),
    ]
    eval_params = {'exit_on_done': auto_exit}
    output_dir = LaunchConfiguration('output_dir').perform(context).strip()
    if output_dir:
        eval_params['output_dir'] = os.path.realpath(os.path.expanduser(output_dir))
    evaluator = Node(package='ra4_thermal', executable='thermal_eval',
                     parameters=common + [eval_params], output='screen')
    actions.append(evaluator)
    if _truthy(LaunchConfiguration('visualizer').perform(context)):
        actions.append(Node(package='ra4_thermal', executable='thermal_visualizer',
                            parameters=common, output='screen'))
    if _truthy(LaunchConfiguration('rviz').perform(context)):
        actions.append(Node(package='rviz2', executable='rviz2',
                            arguments=['-d', os.path.join(share, 'rviz', 'thermal.rviz')],
                            parameters=[{'use_sim_time': True}], output='screen'))
    if auto_exit:
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=evaluator,
            on_exit=[EmitEvent(event=Shutdown(reason='deney tamamlandi'))])))
    return actions


def generate_launch_description():
    bringup_share = get_package_share_directory('ra4_bringup')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_share, 'launch', 'sim.launch.py')),
        launch_arguments={'rviz': 'false'}.items())
    return LaunchDescription([
        DeclareLaunchArgument('seed', default_value='0',
                              description='0: sabit senaryo; >0: bu seed ile rastgele yerlesim'),
        DeclareLaunchArgument('scene_file', default_value='',
                              description='Senaryo YAML yolu (verilirse seed yok sayilir)'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='Parametre YAML (varsayilan: config/thermal_params.yaml)'),
        DeclareLaunchArgument('visualizer', default_value='true',
                              description='Sicaklik panelini ac'),
        DeclareLaunchArgument('rviz', default_value='false', description='RViz ac'),
        DeclareLaunchArgument('auto_exit', default_value='false',
                              description='Degerlendirme bitince her seyi kapat'),
        DeclareLaunchArgument('output_dir', default_value='',
                              description='Sonuc klasoru (varsayilan ~/ra4_results/thermal)'),
        DeclareLaunchArgument('object_static', default_value='true',
                              description='Nesneler statik mi (false: dinamik, yercekimsiz)'),
        # scoped=True: sim.launch.py'ye verilen rviz:=false bizim 'rviz' argumanimizi ezmesin
        GroupAction([sim], scoped=True, forwarding=True),
        OpaqueFunction(function=_setup),
    ])
