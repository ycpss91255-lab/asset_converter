"""Validate an SDF world using the Gazebo distribution's Python bindings."""

import sys
from importlib import import_module
from importlib.util import find_spec


def validate(path: str) -> None:
    sdf = import_module("sdformat15" if find_spec("sdformat15") else "sdformat14")
    config = sdf.ParserConfig()
    config.set_unrecognized_elements_policy(sdf.EnforcementPolicy.ERR)
    config.set_deprecated_elements_policy(sdf.EnforcementPolicy.ERR)
    sdf.Root().load(path, config)


if __name__ == "__main__":
    try:
        validate(sys.argv[1])
    except ImportError as exc:
        sys.exit(f"Gazebo requires python3-sdformat14 (Harmonic) or python3-sdformat15 (Ionic): {exc}")
    except RuntimeError as exc:
        sys.exit(str(exc))
