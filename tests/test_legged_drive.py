from __future__ import annotations

import xml.etree.ElementTree as ET

from isaac_utils.utils.drives import LEGGED_DRIVE_PLUGIN, legged_drive_declared

_WITH = f"""
<robot name="biped">
  <gazebo>
    <plugin filename="libgz_ros2_control-system.so" name="gz_ros2_control::GazeboSimROS2ControlPlugin"/>
  </gazebo>
  <gazebo>
    <plugin filename="ArenaLeggedDrive" name="{LEGGED_DRIVE_PLUGIN}">
      <command_topic>legged/command</command_topic>
      <joint name="knee" kp="150.0" kd="4.0" effort="139.0" initial="0.3"/>
    </plugin>
  </gazebo>
</robot>
"""

_WITHOUT = """
<robot name="rover">
  <gazebo>
    <plugin filename="libgz_ros2_control-system.so" name="gz_ros2_control::GazeboSimROS2ControlPlugin"/>
  </gazebo>
  <gazebo reference="imu_link"><sensor name="imu" type="imu"/></gazebo>
</robot>
"""


def test_urdf_declaring_the_legged_drive_gets_a_legged_command_path() -> None:
    assert legged_drive_declared(ET.fromstring(_WITH))


def test_urdf_without_the_declaration_keeps_only_its_ros2_control_path() -> None:
    assert not legged_drive_declared(ET.fromstring(_WITHOUT))
