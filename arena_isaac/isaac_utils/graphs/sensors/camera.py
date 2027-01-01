import math
import os
import typing
import xml.etree.ElementTree as ET
from collections.abc import Mapping, Sequence

import attrs
import numpy as np
import omni
import omni.graph.core as og
import omni.replicator.core as rep
import omni.syntheticdata._syntheticdata as sd
from arena_robots.sensors import output_topics
from isaacsim.core.api import SimulationContext
from isaacsim.ros2.core import read_camera_info
from isaacsim.sensors.camera import Camera

from isaac_utils.utils.geom import Rotation, Translation

from . import SensorBase, join_topic, monotonic_sensor_time, mount


def _render_hz() -> int:
    """Frames the world renders per second of sim time."""
    return round(1.0 / SimulationContext.instance().get_rendering_dt())


def _snap_rate(rate: float) -> float:
    """Snap to the nearest divisor of the render rate."""
    hz = _render_hz()
    return float(min((d for d in range(1, hz + 1) if hz % d == 0), key=lambda d: abs(d - rate)))


class CameraTopics(typing.NamedTuple):
    info: str
    image: str | None = None
    depth: str | None = None
    points: str | None = None


class SensorCamera(SensorBase):
    @attrs.define
    class Config:
        @attrs.define
        class Image:
            width: int = attrs.field(converter=attrs.converters.optional(int), default=640)
            height: int = attrs.field(converter=attrs.converters.optional(int), default=480)

        @attrs.define
        class Clip:
            near: float = attrs.field(converter=attrs.converters.optional(float), default=0.1)
            far: float = attrs.field(converter=attrs.converters.optional(float), default=100.0)

        image: Image
        clip: Clip
        horizontal_fov: float | None = attrs.field(converter=attrs.converters.optional(float), default=None)
        update_rate: float = attrs.field(converter=attrs.converters.optional(float), default=1.0)
        topic: str | None = attrs.field(converter=attrs.converters.optional(str), default=None)
        camera_info_topic: str | None = attrs.field(converter=attrs.converters.optional(str), default=None)

        @classmethod
        def parse(cls, config: ET.Element) -> "SensorCamera.Config":
            return cls(
                horizontal_fov=config.findtext(".//horizontal_fov"),
                update_rate=config.findtext(".//update_rate"),
                topic=config.findtext("./topic") or config.findtext(".//topic"),
                camera_info_topic=config.findtext("./camera/camera_info_topic") or config.findtext(".//camera_info_topic"),
                image=cls.Image(
                    width=config.findtext(".//image/width"),
                    height=config.findtext(".//image/height"),
                ),
                clip=cls.Clip(
                    near=config.findtext(".//clip/near"),
                    far=config.findtext(".//clip/far"),
                ),
            )

    def __init__(
        self,
        robot_base_frame: str,
        parent_frame: str,
        name: str,
        config: "SensorCamera.Config",
        translation: Translation,
        rotation: Rotation,
        is_rgbd: bool = False,
        optical_frame: str | None = None,
    ):
        """
        Initializes the camera sensor.
        Args:
            robot_base_frame(str): The base frame of the robot.
            parent_frame(str): The frame ID of the parent frame.
            name(str): The name of the lidar sensor.
            config(SensorLidar.Config): The configuration of the lidar sensor.
            translation(Translation): Translation relative to parent prim.
            rotation(Rotation): Rotation relative to parent prim.
            optical_frame(str): REP-103 optical frame for published messages, parent_frame when None.
        """
        self.robot_base_frame: str = robot_base_frame
        self.parent_frame: str = parent_frame
        self.optical_frame: str = optical_frame or parent_frame
        self.name: str = name
        self.config: SensorCamera.Config = config
        self.translation: Translation = translation
        self.rotation: Rotation = rotation
        self.is_rgbd: bool = is_rgbd

        self.prim_path: str | None = None
        self.camera: Camera | None = None

    def simulate(self, base_prim: str):
        link_prim, self.translation, self.rotation = mount(base_prim, self.parent_frame, self.translation, self.rotation)
        camera = Camera(
            prim_path=os.path.join(link_prim, self.name),
            name=self.name,
            translation=self.translation.tuple(),
            orientation=self.rotation.quat(),
            resolution=(self.config.image.width, self.config.image.height),
        )
        if camera:
            if self.config.horizontal_fov is not None:
                aperture = camera.get_horizontal_aperture()
                camera.set_focal_length(aperture / (2 * math.tan(self.config.horizontal_fov / 2)))
                camera.set_vertical_aperture(aperture * self.config.image.height / self.config.image.width)
            camera.set_clipping_range(self.config.clip.near, self.config.clip.far)
            camera.initialize()
            self.prim_path = camera.prim_path
            self.camera = camera

    def paths(self) -> Sequence[str]:
        if self.prim_path is None:
            return ()
        return (self.prim_path,)

    def _common_args(self) -> tuple[str, str, str, int, int]:
        frame = f'{self.robot_base_frame}{self.optical_frame}'
        node_namespace = ''
        queue_size = 1
        assert self.camera is not None
        render_product = self.camera._render_product_path
        step_size = int(_render_hz() / _snap_rate(self.config.update_rate))
        return render_product, frame, node_namespace, queue_size, step_size

    def _resolve_topics(self, base_topic: str) -> tuple[str, ...]:
        """Returns (image_topic, camera_info_topic)."""
        if self.config.topic:
            outputs = output_topics('camera', self.config.topic, self.config.camera_info_topic)
            assert outputs is not None
            return join_topic(base_topic, outputs['image']), join_topic(base_topic, outputs['camera_info'])

        camera_topic = join_topic(base_topic, self.name)
        return camera_topic + '/image', camera_topic + '/camera_info'

    def topics(self, base_topic: str) -> CameraTopics:
        image, info = self._resolve_topics(base_topic)
        return CameraTopics(info, image)

    def publish(self, base_topic: str) -> tuple[str, str, str, int, int]:
        if self.prim_path is None or self.camera is None:
            raise RuntimeError('Camera not simulated. Call simulate() first.')

        render_product, frame, node_namespace, queue_size, step_size = self._common_args()
        image_topic, info_topic = self._resolve_topics(base_topic)

        self._publish_camera_info(render_product, frame, node_namespace, queue_size, info_topic, step_size)
        self._publish_rgb(render_product, frame, node_namespace, queue_size, image_topic, step_size)
        monotonic_sensor_time(render_product)

        return render_product, frame, node_namespace, queue_size, step_size

    @staticmethod
    def _reshape_param(value: object, columns: int) -> object:
        if isinstance(value, np.ndarray):
            return value.reshape([1, columns])
        if isinstance(value, (list, tuple)):
            return [list(value)]
        return value

    @staticmethod
    def _first_available(source: object, *keys: str) -> object | None:
        for key in keys:
            if isinstance(source, Mapping) and key in source:
                return source[key]
            if hasattr(source, key):
                return getattr(source, key)
        return None

    @classmethod
    def _normalize_camera_info(cls, camera_info: object) -> dict[str, object]:
        if isinstance(camera_info, Mapping):
            normalized = {
                "width": cls._first_available(camera_info, "width"),
                "height": cls._first_available(camera_info, "height"),
                "projectionType": cls._first_available(camera_info, "projectionType", "projection_type"),
                "k": cls._reshape_param(cls._first_available(camera_info, "k"), 9),
                "r": cls._reshape_param(cls._first_available(camera_info, "r"), 9),
                "p": cls._reshape_param(cls._first_available(camera_info, "p"), 12),
                "physicalDistortionModel": cls._first_available(camera_info, "physicalDistortionModel", "physical_distortion_model", "distortionModel", "distortion_model"),
                "physicalDistortionCoefficients": cls._first_available(camera_info, "physicalDistortionCoefficients", "physical_distortion_coefficients", "distortionCoefficients", "distortion_coefficients", "d"),
            }
            if normalized["projectionType"] is None:
                normalized["projectionType"] = "pinhole"
            return normalized

        if isinstance(camera_info, (tuple, list)) and len(camera_info) >= 8:
            width, height, projection_type, k, r, p, distortion_model, distortion_coefficients = camera_info[:8]
            return {
                "width": width,
                "height": height,
                "projectionType": projection_type,
                "k": cls._reshape_param(k, 9),
                "r": cls._reshape_param(r, 9),
                "p": cls._reshape_param(p, 12),
                "physicalDistortionModel": distortion_model,
                "physicalDistortionCoefficients": distortion_coefficients,
            }

        if isinstance(camera_info, (tuple, list)):
            if len(camera_info) == 1:
                return cls._normalize_camera_info(camera_info[0])

            if len(camera_info) == 2 and isinstance(camera_info[1], (Mapping, tuple, list)):
                try:
                    return cls._normalize_camera_info(camera_info[1])
                except TypeError:
                    pass

            for item in camera_info:
                try:
                    return cls._normalize_camera_info(item)
                except TypeError:
                    continue

        required_attrs = (
            "width",
            "height",
            "projectionType",
            "k",
            "r",
            "p",
            "physicalDistortionModel",
            "physicalDistortionCoefficients",
        )
        if all(hasattr(camera_info, attr) for attr in required_attrs):
            return {
                "width": cls._first_available(camera_info, "width"),
                "height": cls._first_available(camera_info, "height"),
                "projectionType": cls._first_available(camera_info, "projectionType"),
                "k": cls._reshape_param(cls._first_available(camera_info, "k"), 9),
                "r": cls._reshape_param(cls._first_available(camera_info, "r"), 9),
                "p": cls._reshape_param(cls._first_available(camera_info, "p"), 12),
                "physicalDistortionModel": cls._first_available(camera_info, "physicalDistortionModel"),
                "physicalDistortionCoefficients": cls._first_available(camera_info, "physicalDistortionCoefficients"),
            }

        alt_required_attrs = (
            "width",
            "height",
            "projection_type",
            "k",
            "r",
            "p",
            "distortion_model",
            "distortion_coefficients",
        )
        if all(hasattr(camera_info, attr) for attr in alt_required_attrs):
            return {
                "width": cls._first_available(camera_info, "width"),
                "height": cls._first_available(camera_info, "height"),
                "projectionType": cls._first_available(camera_info, "projection_type"),
                "k": cls._reshape_param(cls._first_available(camera_info, "k"), 9),
                "r": cls._reshape_param(cls._first_available(camera_info, "r"), 9),
                "p": cls._reshape_param(cls._first_available(camera_info, "p"), 12),
                "physicalDistortionModel": cls._first_available(camera_info, "distortion_model"),
                "physicalDistortionCoefficients": cls._first_available(camera_info, "distortion_coefficients"),
            }

        ros_camera_info_attrs = (
            "width",
            "height",
            "k",
            "r",
            "p",
            "distortion_model",
            "d",
        )
        if all(hasattr(camera_info, attr) for attr in ros_camera_info_attrs):
            return {
                "width": cls._first_available(camera_info, "width"),
                "height": cls._first_available(camera_info, "height"),
                "projectionType": "pinhole",
                "k": cls._reshape_param(cls._first_available(camera_info, "k"), 9),
                "r": cls._reshape_param(cls._first_available(camera_info, "r"), 9),
                "p": cls._reshape_param(cls._first_available(camera_info, "p"), 12),
                "physicalDistortionModel": cls._first_available(camera_info, "distortion_model"),
                "physicalDistortionCoefficients": cls._first_available(camera_info, "d"),
            }

        tuple_len = len(camera_info) if isinstance(camera_info, (tuple, list)) else None
        raise TypeError(f"Unsupported camera info format: {type(camera_info)!r}, len={tuple_len}, value={camera_info!r}")

    @classmethod
    def _publish_camera_info(cls, render_product: str, frame: str, node_namespace: str, queue_size: int, topic_name: str, step_size: int):
        camera_info = cls._normalize_camera_info(read_camera_info(render_product_path=render_product))

        writer_camera_info = rep.writers.get("ROS2PublishCameraInfo")
        writer_camera_info.initialize(
            frameId=frame,
            nodeNamespace=node_namespace,
            queueSize=queue_size,
            topicName=topic_name,
            width=camera_info["width"],
            height=camera_info["height"],
            projectionType=camera_info["projectionType"],
            k=camera_info["k"],
            r=camera_info["r"],
            p=camera_info["p"],
            physicalDistortionModel=camera_info["physicalDistortionModel"],
            physicalDistortionCoefficients=camera_info["physicalDistortionCoefficients"],
        )
        writer_camera_info.attach([render_product])
        gate_path_camera_info = omni.syntheticdata.SyntheticData._get_node_path("PostProcessDispatch" + "IsaacSimulationGate", render_product)
        og.Controller.attribute(gate_path_camera_info + ".inputs:step").set(step_size)

    @classmethod
    def _publish_rgb(cls, render_product: str, frame: str, node_namespace: str, queue_size: int, topic_name: str, step_size: int):
        rv = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(sd.SensorType.Rgb.name)
        writer = rep.writers.get(rv + "ROS2PublishImage")
        writer.initialize(frameId=frame, nodeNamespace=node_namespace, queueSize=queue_size, topicName=topic_name)
        writer.attach([render_product])

        gate_path = omni.syntheticdata.SyntheticData._get_node_path(rv + "IsaacSimulationGate", render_product)
        og.Controller.attribute(gate_path + ".inputs:step").set(step_size)

    @classmethod
    def _publish_pointcloud(cls, render_product: str, frame: str, node_namespace: str, queue_size: int, topic_name: str, step_size: int):
        rv = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(sd.SensorType.DistanceToImagePlane.name)

        writer = rep.writers.get(rv + "ROS2PublishPointCloud")
        writer.initialize(frameId=frame, nodeNamespace=node_namespace, queueSize=queue_size, topicName=topic_name)
        writer.attach([render_product])

        gate_path = omni.syntheticdata.SyntheticData._get_node_path(rv + "IsaacSimulationGate", render_product)
        og.Controller.attribute(gate_path + ".inputs:step").set(step_size)

    @classmethod
    def _publish_depth(cls, render_product: str, frame: str, node_namespace: str, queue_size: int, topic_name: str, step_size: int):
        rv = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(sd.SensorType.DistanceToImagePlane.name)
        writer = rep.writers.get(rv + "ROS2PublishImage")
        writer.initialize(frameId=frame, nodeNamespace=node_namespace, queueSize=queue_size, topicName=topic_name)
        writer.attach([render_product])

        gate_path = omni.syntheticdata.SyntheticData._get_node_path(rv + "IsaacSimulationGate", render_product)
        og.Controller.attribute(gate_path + ".inputs:step").set(step_size)


class SensorCameraRGBD(SensorCamera):
    """<topic> is a prefix here, gz-sensors hangs image/depth_image/points/camera_info off it."""

    def _resolve_topics(self, base_topic: str) -> tuple[str, str, str, str]:
        """Returns (image_topic, camera_info_topic, depth_topic, points_topic)."""
        outputs = output_topics('rgbd_camera', self.config.topic or self.name, self.config.camera_info_topic)
        assert outputs is not None
        return (
            join_topic(base_topic, outputs['image']),
            join_topic(base_topic, outputs['camera_info']),
            join_topic(base_topic, outputs['depth']),
            join_topic(base_topic, outputs['pointcloud']),
        )

    def topics(self, base_topic: str) -> CameraTopics:
        image, info, depth, points = self._resolve_topics(base_topic)
        return CameraTopics(info, image, depth, points)

    def publish(self, base_topic: str) -> tuple[str, str, str, int, int]:
        if self.prim_path is None or self.camera is None:
            raise RuntimeError('Camera not simulated. Call simulate() first.')

        render_product, frame, node_namespace, queue_size, step_size = self._common_args()
        image_topic, info_topic, depth_topic, points_topic = self._resolve_topics(base_topic)

        self._publish_camera_info(render_product, frame, node_namespace, queue_size, info_topic, step_size)
        self._publish_rgb(render_product, frame, node_namespace, queue_size, image_topic, step_size)
        self._publish_pointcloud(render_product, frame, node_namespace, queue_size, points_topic, step_size)
        self._publish_depth(render_product, frame, node_namespace, queue_size, depth_topic, step_size)
        monotonic_sensor_time(render_product)

        return render_product, frame, node_namespace, queue_size, step_size


class SensorCameraDepth(SensorCamera):
    """gz depth_camera: <topic> is the depth image, points and camera_info hang off it."""

    def _resolve_topics(self, base_topic: str) -> tuple[str, str, str]:
        """Returns (depth_topic, camera_info_topic, points_topic)."""
        outputs = output_topics('depth', self.config.topic or f'{self.name}/depth_image', self.config.camera_info_topic)
        assert outputs is not None
        return (
            join_topic(base_topic, outputs['depth']),
            join_topic(base_topic, outputs['camera_info']),
            join_topic(base_topic, outputs['pointcloud']),
        )

    def topics(self, base_topic: str) -> CameraTopics:
        depth, info, points = self._resolve_topics(base_topic)
        return CameraTopics(info, depth=depth, points=points)

    def publish(self, base_topic: str) -> tuple[str, str, str, int, int]:
        if self.prim_path is None or self.camera is None:
            raise RuntimeError('Camera not simulated. Call simulate() first.')

        render_product, frame, node_namespace, queue_size, step_size = self._common_args()
        depth_topic, info_topic, points_topic = self._resolve_topics(base_topic)

        self._publish_camera_info(render_product, frame, node_namespace, queue_size, info_topic, step_size)
        self._publish_pointcloud(render_product, frame, node_namespace, queue_size, points_topic, step_size)
        self._publish_depth(render_product, frame, node_namespace, queue_size, depth_topic, step_size)
        monotonic_sensor_time(render_product)

        return render_product, frame, node_namespace, queue_size, step_size
