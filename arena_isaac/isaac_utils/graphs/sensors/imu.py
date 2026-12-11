import functools
import os
import xml.etree.ElementTree as ET
from collections.abc import Sequence

import attrs
import omni.graph.core as og
from isaacsim.sensors.experimental.physics import IMU

from isaac_utils.graphs import Graph, register_rebuilder

from . import SensorBase, join_topic, resolve_link_prim


class SensorIMU(SensorBase):
    @attrs.define
    class Config:
        topic: str = attrs.field(validator=attrs.validators.instance_of(str))
        update_rate: float = attrs.field(converter=attrs.converters.optional(float), default=1.0)

        @classmethod
        def parse(cls, config: ET.Element) -> "SensorIMU.Config":
            topic = config.findtext('./topic') or config.findtext('.//topic') or (config.findtext('.//remapping', '').split(':=')[-1] or None)
            if topic is None:
                raise ValueError("imu sensor has no <topic>")
            return cls(
                topic=topic,
                update_rate=config.findtext('.//update_rate'),
            )

    def __init__(self, robot_base_frame: str, config: Config, name: str, parent_frame: str):
        """
        Initializes the IMU sensor utility.
        Args:
            robot_base_frame (str): The name of the base frame of the robot.
            config (Config): Configuration object for the IMU sensor.
            name (str): The name of the IMU sensor.
            parent_frame (str): The name of the parent frame to which the IMU sensor is attached.
        """
        self.robot_base_frame: str = robot_base_frame
        self.config: SensorIMU.Config = config
        self.name: str = name
        self.parent_frame: str = parent_frame

        self.prim_path: str | None = None

    def simulate(self, base_prim: str):
        link_prim = resolve_link_prim(base_prim, self.parent_frame, require_rigid_body=True)
        imu = IMU(
            os.path.join(link_prim, self.name),
            linear_acceleration_filter_size=10,
            angular_velocity_filter_size=10,
            orientation_filter_size=10,
        )
        self.prim_path = imu.paths[0]

    def paths(self) -> Sequence[str]:
        if not self.prim_path:
            return ()
        return (self.prim_path, os.path.join(self.prim_path, 'IMUPublisher'))

    def publish(self, base_topic: str) -> bool:
        if not self.prim_path:
            raise RuntimeError("Contact sensor not initialized. Call simulate() first.")

        graph = Graph(os.path.join(self.prim_path, 'IMUPublisher'))

        tick, tick_out = graph.exchange_tick()
        read_imu = graph.node("read_imu", "isaacsim.sensors.physics.IsaacReadIMU")
        ros2_publish_imu = graph.node("ros2_publish_imu", "isaacsim.ros2.bridge.ROS2PublishImu")
        get_imu_prim = graph.node('get_imu_prim', 'omni.replicator.core.OgnGetPrimAtPath')

        get_imu_prim.attribute('paths', [self.prim_path])
        get_imu_prim.connect('prims', read_imu, 'imuPrim')

        # Connect the nodes
        tick.connect(tick_out, read_imu, "execIn")  # Trigger IMU data reading
        read_imu.connect("execOut", ros2_publish_imu, "execIn")  # Trigger IMU data publishing
        read_imu.connect("angVel", ros2_publish_imu, "angularVelocity")  # Pass angular velocity
        read_imu.connect("linAcc", ros2_publish_imu, "linearAcceleration")  # Pass linear acceleration
        read_imu.connect("orientation", ros2_publish_imu, "orientation")  # Pass orientation

        # resetOnStop false: newton stop cycles must not rewind stamps behind /clock
        read_sim_time = graph.node("read_sim_time", "isaacsim.core.nodes.IsaacReadSimulationTime")
        read_sim_time.attribute("resetOnStop", False)
        read_sim_time.connect("simulationTime", ros2_publish_imu, "timeStamp")

        # Set the node parameters
        ros2_publish_imu.attribute("topicName", join_topic(base_topic, self.config.topic))  # ROS2 topic name
        ros2_publish_imu.attribute("frameId", f'{self.robot_base_frame}{self.parent_frame}')
        ros2_publish_imu.attribute("publishAngularVelocity", True)
        ros2_publish_imu.attribute("publishLinearAcceleration", True)
        ros2_publish_imu.attribute("publishOrientation", True)
        ros2_publish_imu.attribute("queueSize", 10)

        graph.load_extensions()
        register_rebuilder(graph.path, functools.partial(self.publish, base_topic))
        return graph.execute(og.Controller())
