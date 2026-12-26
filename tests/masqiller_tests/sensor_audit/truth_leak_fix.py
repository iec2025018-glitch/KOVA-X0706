import pathlib, shutil, os, re
B = pathlib.Path.home() / 'swerve_metrics/masqiller_tests/sensor_audit'
def edit(path, pairs):
    p = pathlib.Path(path); s = p.read_text(); bak = B / (p.name + '.pre2')
    if not bak.exists(): shutil.copy2(p, bak)
    for a, b, n in pairs:
        assert s.count(a) == n, (path, a, s.count(a)); s = s.replace(a, b)
    t = p.with_name('.' + p.name + '.tmp'); t.write_text(s); shutil.copymode(p, t); os.replace(t, p)

# LiDAR: the L2's real 5.55 Hz scan, so 32 x 360 x 5.55 = 64 000 points/s as the datasheet
L = '<topic>lidar</topic><update_rate>10</update_rate>'
X = 'masqiller_description/urdf/masqiller_gazebo.xacro'
edit(X, [(L, L.replace('>10<', '>5.55<'), 1)])
edit('masqiller_description/tools/gen.py', [(L, L.replace('>10<', '>5.55<'), 1)])
# BMI088 A/B/C: the chip has no orientation output
for path in (X, 'masqiller_description/tools/gen.py'):
    s = pathlib.Path(path).read_text()
    pat = re.compile(r"(<topic>imu/(?:\w|\{\w+\})+</topic><update_rate>[^<]*</update_rate><always_on>true</always_on>[^\n]*\n[^\n]*<imu>)")
    s2, n = pat.subn(r"\1<enable_orientation>false</enable_orientation>", s)
    print(path, 'imu a/b/c blocks', n)
    if n:
        t = pathlib.Path(path + '.tmp'); t.write_text(s2); shutil.copymode(path, t); os.replace(t, path)

F = 'swerve_sim_env/scripts/roboterrain/imu_complementary.py'
edit(F, [
    ("        self.pub = self.create_publisher(Imu, tout, 20)\n",
     "        self.pub = self.create_publisher(Imu, tout, 20)\n"
     "        also = str(self.declare_parameter('also_topic', '').value)\n"
     "        self.pub2 = self.create_publisher(Imu, also, 20) if also else None\n", 1),
    ("        self.pub.publish(o)\n", "        self.pub.publish(o)\n        if self.pub2:\n            self.pub2.publish(o)\n", 1)])

S = 'swerve_sim_env/launch/spawn_masqiller.launch.py'
edit(S, [
    ("DeclareLaunchArgument('sensor_noise', default_value='off',",
     "DeclareLaunchArgument('sensor_noise', default_value=os.environ.get('MASQ_SENSOR_NOISE', 'datasheet'),", 1),
    ("        DeclareLaunchArgument('imu_filter', default_value='auto',",
     "        DeclareLaunchArgument('imu_orientation', default_value=os.environ.get('MASQILLER_IMU_ORIENTATION', 'estimated'),\n"
     "                              description='orientation in /imu/data: estimated (default: attitude filter on the noisy gyro + accel, '\n"
     "                                          'as the real sensor board) | truth (Gazebo attitude, the behaviour before 26 Dec)'),\n"
     "        DeclareLaunchArgument('imu_filter', default_value='auto',", 1),
    ("    imu_filt = [Node(package='swerve_sim_env', executable='imu_complementary.py', output='screen',\n                     parameters=[sim, filt_p])] if filt else []\n",
     "    # 26 Dec sensor audit: gz's IMU orientation is the true attitude. By default the message goes to /imu/data_raw\n"
     "    # and the filter republishes it as /imu/data (and /imu/data_filtered) with an ESTIMATED orientation.\n"
     "    if arg('imu_orientation') not in ('estimated', 'truth'):\n"
     "        raise RuntimeError(f\"imu_orientation:={arg('imu_orientation')} unknown (estimated | truth)\")\n"
     "    est = False\n"
     "    if arg('imu_orientation') == 'estimated' and not timing_on:\n"
     "        for b in bridge_src:\n"
     "            if b.get('ros_topic_name') == '/imu/data':          # no imu_cov_fill: rename at the bridge\n"
     "                b['ros_topic_name'] = '/imu/data_raw'\n"
     "                est = True\n"
     "        if '/imu/data' in cov_topics:\n"
     "            est = True\n"
     "        if est:\n"
     "            bridge.write_text(yaml.safe_dump(bridge_src, sort_keys=False))\n"
     "            filt_p.update({'in_topic': '/imu/data_raw', 'out_topic': '/imu/data', 'also_topic': '/imu/data_filtered'})\n"
     "            filt, att_remap = True, ([] if att_src != 'fused' else att_remap)\n"
     "            msg += '; /imu/data orientation is estimated (imu_orientation:=truth for the gz attitude)'\n"
     "    imu_filt = [Node(package='swerve_sim_env', executable='imu_complementary.py', output='screen',\n"
     "                     parameters=[sim, filt_p])] if filt else []\n", 1),
    ("parameters=[sim, {'in_topic': t + '_gz', 'out_topic': t}]) for t in cov_topics]",
     "parameters=[sim, {'in_topic': t + '_gz', 'out_topic': t}]) for t in cov_topics]", 1)])
