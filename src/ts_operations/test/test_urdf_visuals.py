"""URDF 시각 요소 뽑기(urdf_visuals) 시험."""
from ts_operations import urdf_visuals as uv

SHARES = {'ur_description': '/opt/ros/jazzy/share/ur_description'}
URDF = '''<robot name="r">
  <material name="grey"><color rgba="0.5 0.5 0.5 1"/></material>
  <link name="base_footprint"/>
  <link name="arm_0_shoulder_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 3.14159"/>
      <geometry><mesh filename="package://ur_description/meshes/ur5e/visual/shoulder.dae"/></geometry>
      <material name="grey"/>
    </visual>
  </link>
  <link name="tray_link">
    <visual><origin xyz="0 0 0.15"/><geometry><box size="0.6 0.5 0.01"/></geometry>
      <material name="orange"><color rgba="1 0.6 0 1"/></material></visual>
    <visual><geometry><cylinder radius="0.02" length="0.1"/></geometry></visual>
  </link>
  <link name="camera_link">
    <visual><geometry><mesh filename="file:///opt/ros/jazzy/share/realsense2_description/meshes/d435.dae" scale="0.001 0.001 0.001"/></geometry></visual>
  </link>
  <link name="unknown_pkg_link">
    <visual><geometry><mesh filename="package://missing_pkg/m.stl"/></geometry></visual>
  </link>
</robot>'''


def parse():
    return uv.parse(URDF, SHARES.get)


def test_mesh_from_package_with_named_material():
    links, files = parse()
    [v] = links['arm_0_shoulder_link']
    assert v['kind'] == 'mesh' and v['url'] == '/mesh/ur_description/meshes/ur5e/visual/shoulder.dae'
    assert v['rpy'] == [0, 0, 3.14159] and v['rgba'] == [0.5, 0.5, 0.5, 1]
    assert files[v['url']] == '/opt/ros/jazzy/share/ur_description/meshes/ur5e/visual/shoulder.dae'


def test_primitives_and_inline_color():
    links, _ = parse()
    box, cyl = links['tray_link']
    assert box['kind'] == 'box' and box['size'] == [0.6, 0.5, 0.01] and box['xyz'] == [0, 0, 0.15] and box['rgba'] == [1, 0.6, 0, 1]
    assert cyl['kind'] == 'cylinder' and cyl['radius'] == 0.02 and cyl['rgba'] is None


def test_file_url_under_share_and_scale():
    links, files = parse()
    [v] = links['camera_link']
    assert v['url'] == '/mesh/realsense2_description/meshes/d435.dae' and v['scale'] == [0.001, 0.001, 0.001]
    assert files[v['url']].endswith('/share/realsense2_description/meshes/d435.dae')


def test_links_without_visuals_or_unresolvable_meshes_are_left_out():
    links, files = parse()
    assert 'base_footprint' not in links and 'unknown_pkg_link' not in links
    assert all(url.startswith('/mesh/') for url in files)


def test_mount_label_follows_joint_chain():
    urdf = '''<robot name="r">
      <joint name="a" type="fixed"><parent link="arm_0_tool0"/><child link="camera_2_bottom_screw_frame"/></joint>
      <joint name="b" type="fixed"><parent link="camera_2_bottom_screw_frame"/><child link="camera_2_link"/></joint>
      <joint name="c" type="fixed"><parent link="arm_0_upper_arm_link"/><child link="camera_1_link"/></joint>
      <joint name="d" type="fixed"><parent link="front_bumper_mount"/><child link="camera_0_link"/></joint>
      <joint name="e" type="fixed"><parent link="base_link"/><child link="front_bumper_mount"/></joint>
    </robot>'''
    par = uv.parents(urdf)
    assert par['camera_2_link'] == 'camera_2_bottom_screw_frame'
    assert uv.mount_label('camera_2_link', par) == '손목'
    assert uv.mount_label('camera_1_link', par) == '팔'
    assert uv.mount_label('camera_0_link', par) == '몸통'
    assert uv.mount_label('unknown_link', par) == '몸통'


def test_relative_or_odd_paths_are_refused():
    assert uv.mesh_location('meshes/a.stl', SHARES.get) == (None, None)
    assert uv.mesh_location('package://ur_description', SHARES.get) == (None, None)
