"""Command line entry: ``python -m asset_converter model ...`` (#111).

Exit codes: 0 success, 1 conversion/validation failure (one-line message on
stderr, no traceback), 2 usage error.
"""

from __future__ import annotations

import argparse
import sys
from typing import Sequence

from asset_converter.convert import ConvertError, convert_model

EXIT_OK = 0
EXIT_FAILED = 1
EXIT_USAGE = 2


class _Parser(argparse.ArgumentParser):
    def error(self, message: str):
        self.print_usage(sys.stderr)
        self.exit(EXIT_USAGE, f"{self.prog}: error: {message}\n")


def _package(value: str) -> tuple[str, str]:
    name, sep, path = value.partition("=")
    if not sep or not name or not path:
        raise argparse.ArgumentTypeError(
            f"--package expects NAME=PATH, got {value!r}"
        )
    return name, path


def _build_parser() -> argparse.ArgumentParser:
    parser = _Parser(prog="python -m asset_converter")
    sub = parser.add_subparsers(dest="command", required=True)
    m = sub.add_parser("model", help="convert a URDF for the selected simulator")
    m.add_argument("urdf", help="robot .urdf file")
    m.add_argument("--target", required=True,
                   choices=["isaac", "gazebo", "mujoco"],
                   help="simulator backend")
    m.add_argument("-o", "--output", required=True, metavar="OUT",
                   help="output directory")
    m.add_argument("--package", action="append", type=_package, default=[],
                   metavar="NAME=PATH",
                   help="package:// root, repeatable")
    m.add_argument("--actuation", help="config/actuation.toml")
    m.add_argument("--sensors", help="config/sensors.toml")
    m.add_argument("--contact", help="config/contact.toml")
    m.add_argument("--variants", help="config/variants.toml (Isaac color variants)")
    m.add_argument("--strict", action="store_true",
                   help="fail before publishing output if any conversion loss is reported")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = _build_parser()
    try:
        args = parser.parse_args(argv)
    except SystemExit as e:
        return e.code if isinstance(e.code, int) else EXIT_USAGE

    try:
        if args.target == "mujoco":
            if args.variants is not None:
                raise ConvertError("--variants requires --target isaac")
            from asset_converter.backends.mujoco import convert_urdf
            product = convert_urdf(
                args.urdf, args.output, packages=dict(args.package),
                contact=args.contact, actuation=args.actuation,
                sensors=args.sensors, strict=args.strict,
            )
        else:
            product = convert_model(
                args.target, args.urdf, args.output,
                packages=dict(args.package),
                contact=args.contact, actuation=args.actuation,
                sensors=args.sensors, variants=args.variants, strict=args.strict,
            )
    except (ValueError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return EXIT_FAILED
    print(product)
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
