from __future__ import annotations

import typing

if typing.TYPE_CHECKING:
    from pxr import Sdf, Usd

    from isaac_utils.viewport import ViewportNode

# fmt: off


# preload attrs
import math
import os
import sys

# Use the isaacsim to import SimulationApp
from isaacsim import SimulationApp


def _arg_bool(name: str, default: bool) -> bool:
    if name in sys.argv:
        i = sys.argv.index(name)
        if i + 1 < len(sys.argv):
            return sys.argv[i + 1].lower() in ("true", "1")
    prefix = f"{name.lstrip('-')}:="
    for arg in sys.argv:
        if arg.startswith(prefix):
            return arg[len(prefix):].lower() in ("true", "1")
    return default

def _arg_str(name: str, default: str) -> str:
    if name in sys.argv:
        i = sys.argv.index(name)
        if i + 1 < len(sys.argv):
            return sys.argv[i + 1]
    prefix = f"{name.lstrip('-')}:="
    for arg in sys.argv:
        if arg.startswith(prefix):
            return arg[len(prefix):]
    return default

CONFIG = {
    "renderer": "Wireframe",
    "headless": _arg_bool("--headless", False),
    "extra_args": [f"--/exts/omni.services.transport.server.http/port={8011 + int(os.environ.get('ROS_DOMAIN_ID', '0'))}"],
}
PHYSICS_ENGINE = _arg_str("--physics", "physx")
RENDER_ONLY = _arg_bool("--render_only", False)
RENDER_DOMAINS = [int(domain) for domain in _arg_str("--render_domains", "").split(",") if domain] if RENDER_ONLY else []
if PHYSICS_ENGINE not in ("physx", "newton"):
    raise ValueError(f"unknown physics engine: {PHYSICS_ENGINE}")
VIEWPORT_ARGS = {
    "preset": _arg_str("--viewport.preset", "photoreal"),
    "resolution": _arg_str("--viewport.resolution", ""),
    "scale": _arg_str("--viewport.scale", ""),
    "dlss": _arg_str("--viewport.dlss", ""),
    "lighting": _arg_str("--viewport.lighting", ""),
    "overlays": _arg_str("--viewport.overlays", ""),
}
_CEILING_MODES = {"": None, "auto": None, "on": True, "off": False}
CEILINGS = _arg_str("--viewport.ceilings", "")
if CEILINGS not in _CEILING_MODES:
    raise ValueError(f"unknown ceilings mode: {CEILINGS}, expected auto, on or off")
from pathlib import Path

parent_dir = Path(__file__).resolve().parent.parent
sys.path.insert(0,str(parent_dir))

from arena_isaac import progress

if progress.is_first_start(progress.cache_roots(os.environ)):
    print("Isaac Sim starts for the first time and fills its caches, this can take more than ten minutes on a slow machine. Later starts take about one.", file=sys.stderr, flush=True)

simulation_app = SimulationApp(CONFIG)

# stdlib
import queue
import traceback

# Import Isaac Sim dependencies
import carb
import omni.timeline
import omni.usd
from isaacsim.core.utils.extensions import enable_extension

enable_extension("isaacsim.asset.importer.urdf")
from isaacsim.core.api import SimulationContext, World
from isaacsim.core.utils import extensions, prims

EXTENSIONS_MATERIAL = [
    'omni.kit.material.library',
]

if not CONFIG["headless"]:
    EXTENSIONS_MATERIAL += [
        'omni.kit.browser.material',
        'omni.kit.window.material',
    ]

for ext_material in EXTENSIONS_MATERIAL:
    extensions.enable_extension(ext_material)

import tomllib


def enable_extensions_from_kit(kit_path: str):
    with open(kit_path, "rb") as f:
        data = tomllib.load(f)
        dependencies = data.get("dependencies", {})

        for ext_name in dependencies.keys():
            print(f"Enabling: {ext_name}")
            enable_extension(ext_name)

KIT_FILE_PATH = (
    "/isaac-sim/apps/isaacsim.exp.base.kit"
    if CONFIG["headless"]
    else "/isaac-sim/apps/isaacsim.exp.full.kit"
)
carb.settings.get_settings().set("/exts/isaacsim.physics.newton/auto_switch_on_startup", False)
enable_extensions_from_kit(KIT_FILE_PATH)

# Update the simulation app with the new extensions
for _ in range(100):
    simulation_app.update()

# -------------------------------------------------------------------------------------------------
# These lines are needed to restart the USD stage and make sure that the people extension is loaded
# -------------------------------------------------------------------------------------------------
omni.usd.get_context().new_stage()

for _ext in (
    "isaacsim.ros2.bridge",
    "isaacsim.sensors.experimental.physics",
    "isaacsim.sensors.physics.nodes",
    "isaacsim.sensors.camera",
    "isaacsim.sensors.experimental.rtx",
    "omni.graph.nodes",
):
    if not extensions.enable_extension(_ext):
        carb.log_error(f"failed to enable extension: {_ext}")

# Let the freshly-enabled extensions finish starting (native plugins and the
# OG nodes the sensor graphs use register over the next few app updates).
for _ in range(20):
    simulation_app.update()

# RTX lidars and cameras render through the experimental.rtx multi-tick pipeline:
# supportMultiTickRate must be on or their render products never tick and they
# publish nothing. perSensorTickTlas (the per-sensor motion BVH) must stay off,
# with it on Isaac segfaults a few minutes in and basic lidar/camera do not need it.
import carb.settings

_carb_settings = carb.settings.get_settings()
_carb_settings.set("/rtx/hydra/supportMultiTickRate", True)
_carb_settings.set("/rtx/rendering/perSensorTickTlas", False)
_carb_settings.set("/rtx/rtpt/gaussian/skipTonemapping/enabled", True)

# ros2 publisher nodes skip publishing when getSubscriptionCount() sees no
# subscribers, and that count is unreliable (matched DDS subscribers read as 0,
# silently muting joint_states/odom/tf), publish unconditionally like NVIDIA's
# own test configs do.
_carb_settings.set("/exts/isaacsim.ros2.bridge/publish_without_verification", True)

#Import services
import time

import numpy as np

# rclpy
import rclpy
import rclpy.context
import rclpy.executors
import rclpy.node
import std_msgs.msg
import std_srvs.srv
from builtin_interfaces.msg import Time as TimeMsg
from isaacsim_msgs.srv import SetLoopRates, StepSimulation
from peds import runtime as pedestrian_runtime
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage

from arena_isaac import run_after_tick_queue
from arena_isaac.dynamic_prims import dynamic_prims
from arena_isaac.moving import moving_boxes
from arena_isaac.services import services, subscriptions

# graphs
from isaac_utils.graphs import rebuild_graphs, renew_physics_views, set_exchange_step
from isaac_utils.graphs.control import release
from isaac_utils.graphs.time import PublishTime
from isaac_utils.utils import hold, loop_rates, render_only, weld
from isaac_utils.utils.material import Material, PhysicsParams
from isaac_utils.utils.path import world_path

# fmt: on
# ======================================Base======================================
# Setting up world and enable ros2_bridge extentions.
# BACKGROUND_STAGE_PATH = "/background"
# BACKGROUND_USD_PATH = "/Isaac/Environments/Simple_Warehouse/warehouse_with_forklifts.usd"


class _StageEditGuard:
    """Tracks structural stage edits that stale the physics views.

    PhysX tensor views cached in bridge graph nodes go stale on prim deletions.
    Newton registers no prim-change callbacks with the stage-update interface, so a
    robot spawned during a pause hold never enters the mjwarp model, its articulation
    view then matches nothing ("Physics backend not found"). The main loop bounces
    play-time edits through a pause and rebuilds on the stop->play resume.
    """

    # resyncs on these prim types (or their descendants) never change the physics
    # model, and graph/material/render churn arrives every frame, which would keep
    # the guard dirty forever and starve the sim in a pause/rebuild cycle
    _SKIP_TYPES = frozenset(
        (
            'Shader',
            'Material',
            'OmniGraph',
            'OmniGraphNode',
            'RenderProduct',
            'RenderVar',
            'RenderSettings',
        )
    )

    def __init__(self, stage: Usd.Stage) -> None:
        from pxr import Tf, Usd

        self._stage = stage
        self._dirty = False
        self._quiet = 0
        self._key = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self._on_changed, stage)

    def _relevant(self, path: Sdf.Path) -> bool:
        prim = self._stage.GetPrimAtPath(path.GetPrimPath())
        while prim and prim.IsValid():
            if str(prim.GetTypeName()) in self._SKIP_TYPES:
                return False
            prim = prim.GetParent()
        return True

    def _on_changed(self, notice: Usd.Notice.ObjectsChanged, _sender: Usd.Stage) -> None:
        if any(self._relevant(p) for p in notice.GetResyncedPaths()):
            self._dirty = True
            self._quiet = 0

    def tick(self) -> None:
        self._quiet += 1

    def pending(self, settle_frames: int = 0) -> bool:
        return self._dirty and self._quiet >= settle_frames

    def flush(self, settle_frames: int = 0) -> bool:
        if self.pending(settle_frames):
            self._dirty = False
            return True
        return False


def _newton_sim_time() -> float:
    import isaacsim.physics.newton as newton_ext

    ns = newton_ext.acquire_stage()
    return 0.0 if ns is None else float(ns.sim_time)


def _newton_restore_sim_time(t: float) -> None:
    # newton's init() zeroes physics time on every model rebuild, which publishes a
    # backward /clock jump and wedges every use_sim_time consumer (controller_manager
    # update loop, controller switches), keep it monotonic across rebuilds
    import isaacsim.physics.newton as newton_ext

    ns = newton_ext.acquire_stage()
    if ns is not None and ns.initialized and ns.sim_time < t:
        ns.sim_time += t


_newton_mjc_scene_paths: list[str] = []


def _newton_apply_solver_cfg() -> None:
    import isaacsim.physics.newton as newton_ext
    from isaacsim.core.simulation_manager import NewtonMjcScene
    from pxr import UsdPhysics

    ns = newton_ext.acquire_stage()
    if ns is None:
        carb.log_warn("arena: newton stage not attached yet, solver cfg not applied")
        return
    stage = omni.usd.get_context().get_stage()
    if not _newton_mjc_scene_paths:
        _newton_mjc_scene_paths.extend(str(prim.GetPath()) for prim in stage.Traverse() if prim.IsA(UsdPhysics.Scene) and prim.HasAPI("MjcSceneAPI"))
    if not _newton_mjc_scene_paths:
        carb.log_warn("arena: no MuJoCo physics scene on the stage, solver cfg not applied")
        return
    for path in _newton_mjc_scene_paths:
        scene = NewtonMjcScene(path)
        # elliptic cone at impratio 1 can neither turn a skid-steer in place nor
        # grip quadruped feet, 0.05 is bench-validated for both
        scene.set_cone("pyramidal")
        scene.set_impratio(0.05)
    if not isinstance(ns.cfg.solver_cfg, newton_ext.MuJoCoSolverConfig):
        ns.cfg.solver_cfg = newton_ext.MuJoCoSolverConfig()
    # mjwarp specializes its tile kernels on these sizes
    ns.cfg.solver_cfg.nconmax = 400
    ns.cfg.solver_cfg.njmax = 2400
    ns.cfg.num_substeps = 1


if PHYSICS_ENGINE == "newton":
    # python.sh does not autoload the newton extensions (only isaac-sim.newton.sh does),
    # and the engine switch must happen before any physics scene exists.
    for _ext in ("isaacsim.physics.newton", "isaacsim.physics.newton.tensors"):
        if not extensions.enable_extension(_ext):
            carb.log_error(f"failed to enable extension: {_ext}")
    for _ in range(20):
        simulation_app.update()
    from isaacsim.core.simulation_manager import SimulationManager

    SimulationManager.switch_physics_engine("newton")
stage_guard = _StageEditGuard(omni.usd.get_context().get_stage())

world = World(physics_dt=loop_rates.physics_dt, rendering_dt=loop_rates.render_dt)
if PHYSICS_ENGINE == "newton":
    _newton_apply_solver_cfg()
else:
    world.get_physics_context().set_solver_type("PGS")
world.scene.add_ground_plane(size=100, z_position=-3.0)
Material.physics(
    parent_prim_path=world_path(),
    key='ground_default',
    params=PhysicsParams(
        static_friction=1.0,
        dynamic_friction=1.0,
        restitution=0.0,
        combine_mode='min',
    ),
).bind_to('/World/groundPlane/collisionPlane')
simulation_app.update()  # update the simulation once for update ros2_bridge.
simulation_context = SimulationContext(stage_units_in_meters=1.0)  # currently we use 1m for simulation.
light_1 = prims.create_prim("/World/Light_1", "DomeLight", position=np.array([1.0, 1.0, 1.0]), attributes={"inputs:texture:format": "latlong", "inputs:intensity": 1000.0, "inputs:color": (1.0, 1.0, 1.0)})
# =================================================================================

# ===================================controller====================================
# create controller node for isaacsim.


_CLOCK_ATTR = "/World/publish_time/read_simulation_time.outputs:simulationTime"
_CLOCK_REPEAT_S = 0.25
_IDLE_GRACE_S = 2.0


class IsaacController(rclpy.node.Node):
    def __init__(self, *args: object, **kwargs: object) -> None:
        super().__init__(*args, node_name="isaac", **kwargs)
        self._running = True
        self._pending_steps = 0
        self._clock_pub = None if RENDER_ONLY else self.create_publisher(Clock, "/clock", QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self._clock_attr = None
        self._last_clock: float | None = None
        self._clock_tick = -1
        self._clock_repeated = 0.0
        self._executor = rclpy.executors.SingleThreadedExecutor(context=self.context)
        self._executor.add_node(self)

        self.__pause_srv = self.create_service(
            std_srvs.srv.Trigger,
            os.path.join('isaac/PauseSimulation'),
            self._cb_pause,
        )
        self.__unpause_srv = self.create_service(
            std_srvs.srv.Trigger,
            os.path.join('isaac/UnpauseSimulation'),
            self._cb_unpause,
        )
        self.__ceilings_srv = self.create_service(
            std_srvs.srv.SetBool,
            'isaac/ShowCeilings',
            self._cb_show_ceilings,
        )
        self.__step_srv = self.create_service(
            std_srvs.srv.Trigger,
            os.path.join('isaac/StepSimulation'),
            self._cb_step,
        )
        self.__step_n_srv = self.create_service(
            StepSimulation,
            os.path.join('isaac/StepSimulationN'),
            self._cb_step_n,
        )
        self.__loop_rates_srv = self.create_service(
            SetLoopRates,
            'isaac/SetLoopRates',
            self._cb_set_loop_rates,
        )

    def _cb_show_ceilings(self, request: std_srvs.srv.SetBool.Request, response: std_srvs.srv.SetBool.Response) -> std_srvs.srv.SetBool.Response:
        from isaac_utils.utils import ceilings

        ceilings.force(request.data)
        response.success = True
        return response

    def _cb_pause(self, request: std_srvs.srv.Trigger.Request, response: std_srvs.srv.Trigger.Response) -> std_srvs.srv.Trigger.Response:
        self._running = False
        self.repeat_clock(force=True)
        response.success = True
        return response

    def _cb_unpause(self, request: std_srvs.srv.Trigger.Request, response: std_srvs.srv.Trigger.Response) -> std_srvs.srv.Trigger.Response:
        self._running = True
        response.success = True
        return response

    def _cb_step(self, request: std_srvs.srv.Trigger.Request, response: std_srvs.srv.Trigger.Response) -> std_srvs.srv.Trigger.Response:
        self._pending_steps += 1
        response.success = True
        return response

    def _cb_step_n(self, request: StepSimulation.Request, response: StepSimulation.Response) -> StepSimulation.Response:
        if request.steps == 0:
            response.success = False
            response.target_sim_time = 0.0
            response.error_msg = "steps must be > 0"
            return response
        self._pending_steps += request.steps
        response.success = True
        current = _newton_sim_time() if PHYSICS_ENGINE == "newton" else world.current_time
        response.target_sim_time = current + request.steps * loop_rates.render_dt
        response.error_msg = ""
        return response

    def _cb_set_loop_rates(self, request: SetLoopRates.Request, response: SetLoopRates.Response) -> SetLoopRates.Response:
        message = loop_rates.check(request.physics, request.render, request.ros, PHYSICS_ENGINE)
        if message:
            response.success = False
            response.message = message
            return response
        world.set_simulation_dt(physics_dt=request.physics, rendering_dt=request.render)
        loop_rates.configure(request.physics, request.render, request.ros)
        pedestrian_runtime.set_substeps_per_frame(loop_rates.physics_steps_per_frame())
        set_exchange_step(loop_rates.ros_step())
        carb.log_info(f"loop rates: physics={request.physics} render={request.render} ros={request.ros}")
        response.success = True
        response.message = ""
        return response

    def drain(self, limit: int) -> None:
        """Run ready callbacks until a wait finds none or limit have run."""
        for _ in range(limit):
            try:
                handler, _, _ = self._executor.wait_for_ready_callbacks(timeout_sec=0)
            except (rclpy.executors.TimeoutException, rclpy.executors.ShutdownException):
                return
            handler()
            handler.result()

    def publish_clock(self) -> None:
        """Read what the clock graph stamped this frame, publish it every ros_dt and on the last frame of a step request."""
        import omni.graph.core as og

        try:
            if self._clock_attr is None:
                self._clock_attr = og.Controller.attribute(_CLOCK_ATTR)
            self._last_clock = float(og.Controller.get(self._clock_attr))
        except Exception as e:
            if self._last_clock is not None:
                carb.log_warn(f"arena: clock graph read failed: {e}")
            self._clock_attr = None
            self._last_clock = None
            return
        tick = math.floor(self._last_clock / loop_rates.ros_dt + 1e-4)
        if tick != self._clock_tick or (not self._running and self._pending_steps <= 1):
            self.repeat_clock(force=True)

    def repeat_clock(self, force: bool = False) -> None:
        now = time.monotonic()
        if self._clock_pub is None or self._last_clock is None or (not force and now - self._clock_repeated < _CLOCK_REPEAT_S):
            return
        self._clock_repeated = now
        self._clock_tick = math.floor(self._last_clock / loop_rates.ros_dt + 1e-4)
        sec, nanosec = divmod(round(self._last_clock * 1e9), 1_000_000_000)
        self._clock_pub.publish(Clock(clock=TimeMsg(sec=sec, nanosec=nanosec)))

    def consume_step(self) -> None:
        """Decrement pending steps after a gated frame steps. No-op while free-running."""
        if not self._running and self._pending_steps > 0:
            self._pending_steps -= 1

    @property
    def sim_time(self) -> float | None:
        """The sim time of the last frame, None before the first."""
        return self._last_clock

    @sim_time.setter
    def sim_time(self, value: float | None) -> None:
        self._last_clock = value

    @property
    def running(self) -> bool:
        return self._pending_steps > 0 or self._running

    @classmethod
    def wait_for_bridge(cls):
        extensions.enable_extension("isaacsim.ros2.bridge")
        simulation_app.update()

        from isaacsim.ros2.core.bindings._ros2_core import acquire_ros2_core_interface

        ros2_bridge = acquire_ros2_core_interface()
        while not ros2_bridge.get_startup_status():
            simulation_app.update()

        carb.log_info("ROS 2 bridge started successfully!")


# ======================================main=======================================


def _physics_tick(dt: float) -> None:
    """The one physics callback: a second World physics callback silences the first."""
    pedestrian_runtime.tick(dt)
    moving_boxes.tick(dt)
    weld.tick()
    dynamic_prims.tick(dt)
    hold.tick()


def _run_deferred() -> None:
    for _ in range(run_after_tick_queue.qsize()):
        try:
            deferred_action = run_after_tick_queue.get_nowait()
        except queue.Empty:
            break
        try:
            deferred_action()
        except Exception as e:
            carb.log_error(f"Deferred action failed: {e}\n{traceback.format_exc()}")


def _domain_controller(domain: int) -> IsaacController:
    """An IsaacController on its own rclpy context in ROS domain `domain`."""
    context = rclpy.context.Context()
    rclpy.init(args=[], context=context, domain_id=domain)
    return IsaacController(context=context)


def _render_loop(owners: dict[int | None, IsaacController], viewport: ViewportNode | None) -> None:
    mirror = render_only.Mirror(owners)
    first, steered = next(iter(owners.items()))

    def drive_viewport() -> None:
        if viewport is not None:
            steered.sim_time = mirror.drawn_time(first)
            viewport.apply()

    idle_at = 0.0
    idle_period = 0.05
    while simulation_app.is_running():
        for owner, controller in owners.items():
            render_only.OWNER = owner
            controller.drain(64)
        if mirror.pending():
            drive_viewport()
            if not mirror.render(simulation_app):
                time.sleep(0.001)
            _run_deferred()
        elif time.monotonic() - idle_at > idle_period:
            drive_viewport()
            idle_period = mirror.idle(simulation_app)
            _run_deferred()
            idle_at = time.monotonic()
        else:
            time.sleep(0.001)


def main(args: list[str] | None = None):
    """
    Main function to initialize the simulation, create the ROS 2 node,
    and run the simulation loop.
    """
    render_only.ENABLED = RENDER_ONLY
    render_only.SYNC = _arg_bool("--render_sync", False)
    render_only.WRITE = _arg_str("--render_write", "fabric")

    sim = SimulationContext()

    IsaacController.wait_for_bridge()
    owners: dict[int | None, IsaacController]
    if RENDER_DOMAINS:
        owners = {domain: _domain_controller(domain) for domain in RENDER_DOMAINS}
    else:
        rclpy.init(args=[])
        owners = {None: IsaacController()}
    controller = next(iter(owners.values()))
    progress_pubs = [node.create_publisher(std_msgs.msg.Empty, progress.TOPIC, 1) for node in owners.values()]
    stop_watching = progress.start(lambda: [pub.publish(std_msgs.msg.Empty()) for pub in progress_pubs])

    for node in owners.values():
        for service in services:
            service.create(node, qos_profile=QoSProfile(depth=2000))

        # latest-wins state streams, shallow history discards stale samples
        for subscription in subscriptions:
            subscription.create(node, qos_profile=QoSProfile(depth=10))

    if not RENDER_ONLY:
        dynamic_prims.publisher = controller.create_publisher(TFMessage, "/isaac/object_poses", QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        dynamic_prims.clock = lambda: controller._last_clock
        PublishTime('/World/publish_time')
    world.reset()
    if PHYSICS_ENGINE == "newton":
        # the solver consumes the extension cfg at first play, before the resume path
        _newton_apply_solver_cfg()

    pedestrian_runtime.initialize(world, loop_rates.physics_steps_per_frame())
    world.add_physics_callback('arena/tick', _physics_tick)

    import isaac_utils.config.photoreal as photoreal

    photoreal.resolve(**VIEWPORT_ARGS).apply()

    from isaac_utils.utils import ceilings

    ceilings.force(_CEILING_MODES[CEILINGS])

    # the viewport camera only exists in the GUI, headless has nothing to drive
    viewport = None
    if not CONFIG["headless"]:
        from isaac_utils.viewport import ViewportNode

        viewport = ViewportNode(controller)

    # hard reset once
    omni.timeline.get_timeline_interface().stop()

    if RENDER_ONLY:
        pedestrian_runtime.set_substeps_per_frame(1)
        world.remove_physics_callback('arena/tick')
        world.play()
        try:
            _render_loop(owners, viewport)
        except KeyboardInterrupt:
            pass
        except Exception:
            traceback.print_exc(file=sys.stdout)
            sys.stdout.flush()
        finally:
            stop_watching()
            for node in owners.values():
                node.destroy_node()
                node.context.try_shutdown()
            simulation_app.close()
        return

    # mainloop
    was_playing: bool = False
    newton_bounce_hold: int = 0
    last_step_at: float = 0.0
    try:
        while simulation_app.is_running():
            stepped_this_iteration: bool = False
            # bounded drain, a single callback per frame backs up under call bursts
            controller.drain(16)
            release.attach(controller)
            if viewport is not None:
                # before the render, so the drawn frame uses the new pose
                viewport.apply()
            if controller.running:
                stage_guard.tick()
                if newton_bounce_hold > 0:
                    newton_bounce_hold -= 1
                    simulation_app.update()
                elif not was_playing:
                    restore_time = 0.0
                    if PHYSICS_ENGINE == "newton":
                        # newton's per-frame pump does not survive a plain pause->play
                        # resume (only warmup's two direct steps run afterwards), the
                        # timeline stop->play cycle is the transition the simulation
                        # manager rebuilds around (stop invalidates, play triggers full
                        # warmup), and authored poses are the spawn/teleport poses so
                        # the stage reset is a no-op at arena's episode boundaries
                        stage_guard.flush()
                        restore_time = _newton_sim_time()
                        timeline = omni.timeline.get_timeline_interface()
                        timeline_time = timeline.get_current_time()
                        world.stop()
                        _newton_apply_solver_cfg()
                        if timeline_time > 0.0:
                            # stop rewinds the timeline to zero, but rtx sensor
                            # writers stamp from it, keep it continuous or their
                            # messages fall behind /clock and tf lookups fail
                            timeline.set_current_time(timeline_time)
                    elif stage_guard.flush():
                        # prim deletions during the pause invalidate the tensor
                        # views cached in bridge graph nodes
                        if renew_physics_views():
                            carb.log_info("arena: physics views renewed after a deletion")
                        rebuild_graphs()
                        stage_guard.flush()
                    world.play()
                    was_playing = True
                    pedestrian_runtime.begin_frame()
                    if restore_time > 0.0:
                        _newton_restore_sim_time(restore_time)
                    world.step(render=True)
                    controller.publish_clock()
                    controller.consume_step()
                    last_step_at = time.monotonic()
                    if restore_time > 0.0:
                        _newton_restore_sim_time(restore_time)
                        carb.log_info(f"arena: newton resume, sim time restored to {restore_time:.4f}")
                    stepped_this_iteration = True
                elif PHYSICS_ENGINE == "newton" and stage_guard.pending(settle_frames=30):
                    # spawns during an open clock window never cross a pause->play
                    # boundary, hold a real pause and rebuild on the resume path
                    carb.log_info("arena: newton rebuild pending, bouncing timeline")
                    world.pause()
                    was_playing = False
                    newton_bounce_hold = 30
                elif PHYSICS_ENGINE != "newton" and stage_guard.pending() and renew_physics_views():
                    carb.log_info("arena: physics views renewed after a deletion")
                    rebuild_graphs()
                    stage_guard.flush()
                else:
                    pedestrian_runtime.begin_frame()
                    world.step(render=True)
                    controller.publish_clock()
                    controller.consume_step()
                    last_step_at = time.monotonic()
                    stepped_this_iteration = True
            elif was_playing and time.monotonic() - last_step_at < _IDLE_GRACE_S and not (viewport is not None and PHYSICS_ENGINE != "newton" and viewport.capture_due):
                controller.repeat_clock()
                time.sleep(0.002)
                continue
            else:
                if was_playing:
                    world.pause()
                    was_playing = False
                    controller.repeat_clock(force=True)
                simulation_app.update()
                controller.repeat_clock()

            if stepped_this_iteration:
                _run_deferred()

    except KeyboardInterrupt:
        controller.get_logger().info('Received KeyboardInterrupt, shutting down.')
    except Exception as e:
        controller.get_logger().error(f'Exception in main loop: {e}')
        controller.get_logger().error(traceback.format_exc())
        traceback.print_exc(file=sys.stdout)
    finally:
        controller.get_logger().info('Shutting down ROS 2 node and simulation.')
        stop_watching()
        controller.destroy_node()
        rclpy.shutdown()
        simulation_app.close()


# =================================================================================
if __name__ == "__main__":
    main()
