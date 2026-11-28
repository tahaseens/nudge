SUPPORTED_SIM_BACKENDS = frozenset({"gazebo"})


def validate_sim_backend(value: str) -> str:
    """Return a normalized supported backend or raise a clear launch error."""
    normalized = value.strip().lower()
    if normalized not in SUPPORTED_SIM_BACKENDS:
        supported = ", ".join(sorted(SUPPORTED_SIM_BACKENDS))
        raise ValueError(
            f"Unsupported sim_backend '{value}'. Supported backends: {supported}. "
            "Isaac Sim is a future placeholder only."
        )
    return normalized
