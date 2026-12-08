"""Add the sample's publication metadata to the converter's native root layer."""

from datetime import UTC, datetime
from pathlib import Path
import sys

from pxr import Gf, Sdf


if __name__ == "__main__":
    root = Path(sys.argv[1])
    layer = Sdf.Layer.FindOrOpen(str(root))
    layer.customLayerData = {
        **layer.customLayerData,
        "asset_name": root.stem,
        "asset_type": "robot",
        "source_file": "gate_arm.urdf",
        "usd_date_generated": datetime.fromtimestamp(root.stat().st_mtime, UTC).isoformat(),
        "SimReady_Metadata": {
            "author": "ycpss91255-lab",
            "asset_license": "Apache-2.0",
            "category": "robot",
            "qcode": "Q11012",
            # gate_arm at rest: a 0.2 m base and a 0.05 m radius arm at z=0.2 m.
            "asset_extents": Gf.Vec3d(0.2, 0.2, 0.35),
            "rigid_body_count": 2,
            "mass": 2.5,
        },
    }
    layer.Save()
