import typing

import omni.graph.core as og


def physics_engine() -> str:
    """Active physics engine name, 'physx' or 'newton'."""
    from isaacsim.core.simulation_manager import SimulationManager

    return SimulationManager.get_active_physics_engine()


def renew_physics_views() -> bool:
    """Replace the shared tensor simulation views a prim deletion invalidated, without reloading physics."""
    import omni.physics.tensors
    import omni.physx
    import omni.usd
    from isaacsim.core.simulation_manager import SimulationManager

    omni.physx.get_physx_simulation_interface().flush_changes()
    views = (SimulationManager.get_physics_sim_view(), SimulationManager.get_physics_simulation_view())
    if all(view is None or view.is_valid for view in views):
        return False
    stage_id = omni.usd.get_context().get_stage_id()
    engine = SimulationManager.get_active_physics_engine()

    def view(frontend: str) -> omni.physics.tensors.SimulationView:
        created = omni.physics.tensors.create_simulation_view(frontend, stage_id=stage_id, backend=engine)
        created.set_subspace_roots("/")
        return created

    if SimulationManager.get_physics_simulation_view() is not None:
        SimulationManager._physics_sim_view__warp = view("warp")
    if SimulationManager.get_physics_sim_view() is not None:
        SimulationManager._physics_sim_view = view(SimulationManager.get_backend())
    return True


_NODE_EXTENSIONS: typing.Final[dict[str, str]] = {"isaacsim.sensors.physics": "isaacsim.sensors.physics.nodes"}

_rebuilders: dict[str, typing.Callable[[], object]] = {}


def register_rebuilder(graph_path: str, rebuild: typing.Callable[[], object]) -> None:
    """Register a closure recreating a graph whose nodes cache physx tensor views,
    prim deletions invalidate those and only a rebuild re-acquires them."""
    _rebuilders[graph_path] = rebuild


def rebuild_graphs() -> None:
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    for graph_path, rebuild in list(_rebuilders.items()):
        parent = graph_path.rsplit('/', 1)[0]
        if not stage.GetPrimAtPath(parent).IsValid():
            del _rebuilders[graph_path]
            continue
        if stage.GetPrimAtPath(graph_path).IsValid():
            stage.RemovePrim(graph_path)
        rebuild()


_gates: dict[str, "_Node"] = {}


def set_exchange_step(step: int) -> None:
    """Set the frames per tick of every live exchange gate."""
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    for graph_path in list(_gates):
        if not stage.GetPrimAtPath(graph_path).IsValid():
            del _gates[graph_path]
            continue
        og.Controller.attribute(f"{_gates[graph_path].path}.inputs:step").set(step)


class _Node:
    def __init__(
        self,
        master: "Graph",
        name: str,
        type_: str,
        *,
        values: typing.Iterable[tuple[str, typing.Any]] | None = None,
        connections: typing.Iterable[tuple[str, "_Node", str]] | None = None,
    ) -> None:
        self._master: Graph = master
        self._name: str = name
        self._type: str = type_

        if values is not None:
            for value in values:
                self.attribute(*value)

        if connections is not None:
            for connection in connections:
                self.connect(*connection)

    @property
    def name(self) -> str:
        return self._name

    @property
    def path(self) -> str:
        return f"{self._master.path}/{self._name}"

    @property
    def type(self) -> str:
        return self._type

    def create_attribute(self, attribute: str, type_: str):
        if attribute.startswith('outputs:'):
            attr_name = attribute[len('outputs:') :]
            self._master.add_action(
                lambda: og.Controller.create_attribute(
                    self.path,
                    attr_name,
                    type_,
                    og.AttributePortType.ATTRIBUTE_PORT_TYPE_OUTPUT,
                )
            )
        else:
            self._master.add_action(lambda: og.Controller.create_attribute(self.path, attribute, type_))

    def attribute(self, input_: str, value: object):
        self._master.add_action(lambda: og.Controller.attribute(f"{self.path}.inputs:{input_}").set(value))

    def connect(self, output: str, node: "_Node", input_: str, *, outputs_prefix: str = 'outputs:'):
        self._master.add_action(lambda: og.Controller.connect(f"{self.path}.{outputs_prefix}{output}", f"{node.path}.inputs:{input_}"))


class Graph:
    def __init__(self, path: str) -> None:
        self._path: str = path
        self._nodes: list[_Node] = []
        self._actions: list[typing.Callable[[], typing.Any]] = []

    @property
    def path(self) -> str:
        return self._path

    def node(
        self,
        name: str,
        type_: str,
        *,
        values: typing.Iterable[tuple[str, typing.Any]] | None = None,
        connections: typing.Iterable[tuple[str, _Node, str]] | None = None,
    ) -> _Node:
        self._nodes.append(node := _Node(self, name, type_, values=values, connections=connections))
        return node

    def exchange_tick(self) -> tuple[_Node, str]:
        """Tick source node and output name for a ROS exchange graph, gated to every dt.ros."""
        from isaac_utils.utils import loop_rates

        on_playback_tick = self.node('on_playback_tick', 'omni.graph.action.OnPlaybackTick')
        gate = self.node('ros_gate', 'isaacsim.core.nodes.IsaacSimulationGate')
        _gates[self.path] = gate
        gate.attribute('step', loop_rates.ros_step())
        on_playback_tick.connect('tick', gate, 'execIn')
        return gate, 'execOut'

    def add_action(self, action: typing.Callable[[], typing.Any]):
        self._actions.append(action)

    def execute_unsafe(self, controller: og.Controller) -> bool:
        controller.edit(
            {"graph_path": self.path, "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [(node.name, node.type) for node in self._nodes],
            },
        )

        for action in self._actions:
            action()

        return True

    def execute(self, controller: og.Controller) -> bool:
        try:
            self.execute_unsafe(controller)
        except Exception as e:
            raise e
            return False
        return True

    def load_extensions(self):
        from isaacsim.core.utils import extensions

        extensions.enable_extension("omni.graph.nodes")

        for node in self._nodes:
            ext_name = '.'.join(node.type.split('.')[:-1])
            extensions.enable_extension(_NODE_EXTENSIONS.get(ext_name, ext_name))
