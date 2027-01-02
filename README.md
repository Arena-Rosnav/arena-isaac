# arena_isaac

Isaac Sim backend behind `sim:=isaac`.

![Hospital ward in Isaac Sim](https://arena-rosnav.org/static/media/docs/sims/isaac.webp)

## Launch

```sh
arena feature isaac install
arena launch sim:=isaac
```

Needs an NVIDIA GPU. MuJoCo runs the physics unless `sim.physics:=isaac`. On Isaac's
own physics jackal and husky turn on the spot but take gentle curves too wide, and
ridgeback neither turns nor keeps its speed. Leave them to MuJoCo.

## First start

Isaac Sim compiles shaders and materials once and keeps them in its caches
(`.isaac-cache/` of the workspace). The first start can take more than ten
minutes on a slow machine, and the first load of a world a few more, both say
so in the terminal. While Isaac compiles it answers no service, so it
publishes `/isaac/progress`
(`std_msgs/Empty`) whenever its caches grew in the last 5 s
([`progress.py`](arena_isaac/arena_isaac/progress.py)). Arena's calls give up
after 60 s, once Isaac reported a compile after 120 s without a further report,
and after 30 min in any case
(`arena_runtime/sim/_isaac_progress.py`).

## Robot import and joint drives

`SpawnUrdf` sanitizes the URDF, imports it with `URDFImporterConfig(joint_target_type="velocity")` and builds the joint-state and command bridge from the `<ros2_control>` block of the URDF it was given. The importer writes every collider as an instanceable reference, and instanced mesh colliders on the robot links make no contacts, so `isaac_utils/utils/colliders.py` turns every instanceable prim holding a collider into a plain prim right after the import. It also multiplies the transforms of nested COLLADA nodes child first and leaves out those of instanced nodes, which puts a mesh such as the Create 3's bumper on edge, so `isaac_utils/utils/collada_nodes.py` hands it a copy of such a file with one node per geometry. The importer creates every drive without gains (its log says "Stiffness and damping not available ... actuator will be created without gain parameters"), so `isaac_utils/graphs/control` writes the gains afterwards, per command interface:

| Command interface | Drive |
| --- | --- |
| `velocity` | stiffness 0, damping 1e4 (physx) or 0.35 with a 16 force clamp (newton) |
| `position` | gains and effort limit from the joint's `kp`, `kd` and `effort` params, see below |
| `effort` | the `position` drive holds the spawn pose until the first finite effort command (`graphs/control/release.py`), then stiffness 0, damping 0, max force from the `effort` param, the commanded effort is applied raw |

`isaac_utils/utils/drives.py` reads, without Isaac, the `kp`, `kd` and `effort` params of each `revolute`, `continuous` or `prismatic` joint that has a `position` or `effort` command interface in the served URDF's `<ros2_control>` block. arena_robots derives them (SI units: N m/rad and N m s/rad, N/m and N s/m for prismatic, effort in N m or N) and an overridable rule sizes the defaults. The drive force is clamped to `effort`.

Angular gains are converted to per degree before they reach USD, prismatic gains are written as is. Under newton, angular joints take 0.08 times kp and kd with an armature, prismatic joints take the params as is. A position joint without params gets stiffness 4e5 and damping 4e3.

Effort-commanded joints read `<ns>/isaac/joint_commands_effort` next to `joint_commands_position` and `joint_commands_velocity`.

`<dynamics damping>` of position-commanded joints is removed from the URDF before import, so the joint's passive damping cannot resist the drive. Friction and the damping of velocity-commanded joints stay.

The bridge logs one `topic_bridge: position drive <joint> kp=... kd=... max_force=...` line per joint with params.

## Render only

`render_only:=true` (from `sim:=isaac` with another `sim.physics`, see the
[sim README](../arena_runtime/arena_runtime/arena_runtime/sim/README.md#split-rendering))
runs Isaac Sim as the renderer of another simulator, `isaac_utils/utils/render_only.py`.
The timeline plays without a physics callback, `/clock` is not published, every prim a
spawn adds loses its rigid body, collision, joint and articulation APIs, and only
`camera`, `depth_camera`, `rgbd_camera` and `gpu_lidar` sensors are created. A robot's
pose moves its own prim, so every link, mesh and sensor below it follows. Each pose
packet from `/isaac/render/poses` is written to the Fabric `omni:fabric:localMatrix` of
its prims (`render_write:=usd` writes the USD xform ops instead), the pedestrians of its
env are placed and skinned at the packet's stamp (an env that sends no packets follows
the others of its runtime), and one `app.update()` renders it. Packets of several envs
with the same stamp go into one update, which waits up to 0.1 s for an env whose packet
is due, unless that env is gone. That update moves the timeline by the sim time since
the last packet, 1 s at most, in step with the packet's stamp so that a 10 Hz scan falls
into one update, and an update without a packet does not move it. Frames come out one
update later, so each update remembers the timeline interval it covered and the packet
the stage showed, and a frame's `ReferenceTime` picks that packet's stamp for the
`Image` and `CameraInfo` it publishes. `render_sync:=true` renders each packet with a
synchronous replicator step instead.

While a finished scan is missing after a packet's update, up to 4 updates without a
packet follow, and a scan that still stays out is counted as `scans_missed` in
`isaac/render/stats`. Each RTX lidar scan that is due in sim time goes out as a
`LaserScan` on the lidar's scan topic, stamped with the packet the stage showed in the
middle of the scan. Its beams show the world at that stamp, except for a strip of 15
degrees where the scan begins, behind the robot, which is one scan older. With more than
one update per scan, as on a robot with a camera, a scan covers several moments and the
stamp is that of the middle. It holds per beam the median of up to 64 returns of the
scan plane, `inf` without a return. The sensor sees nothing nearer than `range_min`, a
beam goes on through such a thing. While its points topic has
a subscriber, the hits of the same scan also go out there as a `PointCloud2`. Every
lidar in Isaac runs at 10 Hz, whatever `update_rate` its robot's file sets. Every update
publishes a JSON line on `isaac/render/stats` with the prims written, the `cameras` and
`scans` it published, the queued packets and the time of each stage.

`render_domains:=7,8,9` renders for several runtimes at once: one rclpy context
and `isaac` node per ROS domain, each with its own spawn services and
`isaac/render/poses` queue, and no node in Isaac's own domain. Every update
writes the next packets of each domain. The timeline follows the domain
whose packet moved furthest, and a scan that comes more than half its period too
early for its own domain is dropped. Each camera and lidar publishes in the
domain whose spawn created it, stamped with that domain's packet, and each
pedestrian is skinned at the stamp of its own domain. The `isaac/render/stats`
line and the viewport services go out only in the first listed domain, so only
its runtime steers the GUI camera. The `packets` field counts the packets the
update wrote. Empty serves Isaac's own domain.

## Clock

Isaac publishes `/clock` every `sim.dt.ros` of sim time, on the last frame of
every step request, and at every pause. Render-only Isaac publishes no `/clock`.

## Teleports

A robot whose `<ros2_control>` joints declare an `initial_value` registers those
joint positions in `isaac_utils/utils/standing.py` when its control graph is
built. Every teleport of its articulation zeroes its velocities and restores those
positions and their drive targets, so a legged robot lands standing. Deleting the
robot forgets them.

A spawned robot waits outside the map, where the only ground is the plane at z = -3 m.
`isaac_utils/utils/hold.py` holds its root at the spawn pose on every physics step
until its first teleport.

## Removing robots

Deleting a robot's prims, or an articulated object such as a door, invalidates the physics tensor simulation view that every articulation shares, and the first step on that view crashes PhysX. Before the first step after a stage edit, and when the sim resumes from a pause, the main loop flushes the edits to PhysX and, when the shared views went invalid, replaces them with new ones without reloading physics (`renew_physics_views` in `isaac_utils/graphs`), then rebuilds every graph with a tensor-backed node: the command bridge, and the joint state, IMU and contact readers. Those readers share one prim data reader, which replaces its own invalidated simulation view only when a view is created and frees the old views it still holds, so a reader graph left out of the rebuild crashes Isaac when it is deleted later. IMU and contact sensors come from `isaacsim.sensors.experimental.physics`. The deprecated `isaacsim.sensors.physics` is never enabled: its plugin reads every IMU through one rigid body view built at play, and deleting a robot with an IMU during play crashes the next physics step on that view.

## Carrying objects

`WeldPrim` holds an object prim at its current pose in the frame of a robot link: it finds the link by name under the robot prim, takes the link itself or its nearest ancestor that is a rigid body, and stores the object's pose relative to that body. `isaac_utils/utils/weld.py` then writes the body's pose times that offset onto the object (and onto its rigid body when it has one, with zeroed velocities) from the physics callback of every step, so the object renders without lag. Releasing returns the object's world pose. Deleting the object or the robot, and `ResetWorld`, drop the welds. The offset math is in `isaac_utils/utils/pose_math.py`.

## Dynamic objects

A `Prim` or `Wall` with `dynamic` set spawns a rigid body that gravity, contacts and welds move, and ignores `is_static` and `velocity`. `mass` is its kg and must be positive, otherwise the spawn returns false. A USD prim keeps the colliders of its asset, its root gets `RigidBodyAPI` and `MassAPI`, and every mesh under it without a collider, or whose collider is a triangle mesh, gets a convex hull. A `Wall` is a cube with its collider and the same body, and its reported pose is the cube center. A welded dynamic prim is held like any rigid body and falls when released.

`arena_isaac/dynamic_prims.py` registers each dynamic prim under the name it was sent with, keeps one rigid body physics view over them and rebuilds it after spawns and deletes. Deleting a prim forgets the dynamic prims under it, and `ResetWorld` forgets those under the environment roots it removes. Every physics step reads the view and publishes the changed world poses as a `tf2_msgs/msg/TFMessage` on `/isaac/object_poses` (reliable, depth 10): `header.frame_id` is `world`, `child_frame_id` the name as sent, `header.stamp` the sim time accumulated over the physics steps. A prim is sent when it first appears, when it moved more than 1e-4 m or turned past a quaternion dot of 1 - 1e-7 and at least 0.03 s passed since its last send, and at least every 1 s otherwise. Nothing is published while no dynamic prim exists.
