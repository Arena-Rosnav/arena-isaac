physics_dt: float = 0.004
render_dt: float = 0.02
ros_dt: float = 0.02


def _ratio(period: float, base: float) -> tuple[int, bool]:
    steps = max(1, round(period / base))
    return steps, abs(period - base * steps) <= 1e-9 * max(1.0, steps)


def check(physics: float, render: float, ros: float, engine: str) -> str:
    """Empty when the periods are applicable, else the rule they break."""
    for name, value in (("physics", physics), ("render", render), ("ros", ros)):
        if not value > 0:
            return f"{name} must be > 0, got {value}"
    per_frame, whole = _ratio(render, physics)
    if not whole:
        return f"render must be a whole multiple of physics, got render={render} physics={physics}"
    if engine == "newton" and per_frame % 2 == 0:
        return f"newton needs an odd number of physics steps per frame, got render={render} physics={physics}: an even count leaves newton's teleports on the stale state buffer"
    if not _ratio(ros, render)[1]:
        return f"ros must be a whole multiple of render, got ros={ros} render={render}"
    return ""


def configure(physics: float, render: float, ros: float) -> None:
    global physics_dt, render_dt, ros_dt
    physics_dt, render_dt, ros_dt = physics, render, ros


def physics_steps_per_frame() -> int:
    return _ratio(render_dt, physics_dt)[0]


def ros_step() -> int:
    """Rendered frames per ROS exchange tick."""
    return _ratio(ros_dt, render_dt)[0]
