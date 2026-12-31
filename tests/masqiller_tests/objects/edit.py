import os, shutil
def edit(path, pairs):
    s = open(path).read()
    for a, b in pairs:
        assert s.count(a) == 1, (path, a)
        s = s.replace(a, b)
    tmp = path + '.tmp'
    open(tmp, 'w').write(s); shutil.copymode(path, tmp); os.replace(tmp, path)
edit(os.path.realpath('swerve_sim_env/launch/spawn_masqiller.launch.py'), [
 ("""    driver = Node(package=PKG, executable='swerve_driver.py', output='screen',""",
  """    # opt-in object recognition (masqiller_perception object_safety): sits between the last velocity filter and the driver
    objects_on = arg('object_safety') == 'true'
    cmd_drv = '/cmd_vel_safe' if guard_on else '/cmd_vel'
    objects_node = [Node(package='masqiller_perception', executable='object_safety', output='screen',
                         parameters=[sim, {'cmd_in': cmd_drv, 'cmd_out': '/cmd_vel_objects'}])] if objects_on else []
    if objects_on:
        cmd_drv = '/cmd_vel_objects'
    driver = Node(package=PKG, executable='swerve_driver.py', output='screen',"""),
 ("""                  remappings=([('/cmd_vel', '/cmd_vel_safe'), ('/track_width_offset', '/track_width_offset_safe')]
                              if guard_on else []) + js_hw""",
  """                  remappings=([('/cmd_vel', cmd_drv)] if cmd_drv != '/cmd_vel' else [])
                  + ([('/track_width_offset', '/track_width_offset_safe')] if guard_on else []) + js_hw"""),
 ("""        DeclareLaunchArgument('stability_guard', default_value='false',""",
  """        DeclareLaunchArgument('object_safety', default_value=os.environ.get('MASQ_OBJECT_SAFETY') or 'false',
                              description='true: camera object recognition; stop for people / animals, slow / stop for '
                                          'vehicles (needs the model: masqiller_perception tools/fetch_object_model.sh)'),
        DeclareLaunchArgument('stability_guard', default_value='false',"""),
])
edit('masqiller_perception/setup.py', [
 ("""            'feel_logger = masqiller_perception.feel_logger:main',""",
  """            'feel_logger = masqiller_perception.feel_logger:main',
            'object_safety = masqiller_perception.object_safety:main',""")])
