"""Exercise each Dockerfile apt retry loop without contacting a mirror."""

import re
import subprocess
from pathlib import Path

import pytest


APT_OPERATION = re.compile(r"\bapt-get\s+[^;&|]*?\b(update|install)\b")
FOR_LOOP = re.compile(r"\bfor\s+\w+\s+in\s+[^;]+;\s*do\b.*?;\s*done\b")


def apt_layers():
    # devel-test runs pytest in /lint, alongside the build context's Dockerfile.
    dockerfile = Path("Dockerfile").read_text(encoding="utf-8")
    instructions = "\n".join(
        line.lstrip() for line in dockerfile.splitlines() if not line.lstrip().startswith("#")
    )
    stage = None
    for line in instructions.replace("\\\n", " ").splitlines():
        if line.startswith("FROM "):
            stage = line.split()[-1]
        if line.startswith("RUN ") and APT_OPERATION.search(line):
            yield pytest.param(line, id=stage)


# Only the loop is exercised. Repository setup and image cleanup stay outside it.
MOCK_COMMANDS = """
failures=0
apt-get() {
    case " $* " in
        *" update "*) operation=update ;;
        *" install "*) operation=install ;;
        *) exit 2 ;;
    esac
    echo "$operation"
    if [[ " $* " != *" -o Acquire::Retries=3 "* ]]; then
        echo "missing Acquire::Retries=3 in apt-get $*" >&2
        exit 2
    fi
    if [[ $operation == "$FAIL_OPERATION" ]]; then
        (( failures += 1 ))
        if [[ $FAIL_MODE == persistent ]] || (( failures == 1 )); then return 100; fi
    fi
}
sleep() { :; }
"""


@pytest.mark.parametrize("layer", list(apt_layers()))
@pytest.mark.parametrize("operation", ["update", "install"])
def test_apt_layer_retries_and_propagates_failure(layer, operation):
    loops = [loop for loop in FOR_LOOP.findall(layer) if APT_OPERATION.search(loop)]
    assert loops, "apt-get update/install needs a bounded retry loop"
    outside_loops = FOR_LOOP.sub("", layer)
    if '"gz-${GZ_DISTRO}"' in loops[-1]:
        ionic_cli = '&& if [ "${GZ_DISTRO}" = ionic ]; then apt-get install -y --no-install-recommends sdformat15-cli; fi'
        assert layer.split(loops[-1], 1)[1].lstrip().startswith(ionic_cli)
        outside_loops = outside_loops.replace(ionic_cli, "", 1)
    assert not APT_OPERATION.search(outside_loops), "apt-get outside retry loop"
    failed_attempt = ["update"] if operation == "update" else ["update", "install"]

    for loop in loops:
        for mode in ("transient", "persistent"):
            result = subprocess.run(
                ["/bin/bash", "-euo", "pipefail", "-c", MOCK_COMMANDS + loop],
                env={
                    "FAIL_OPERATION": operation, "FAIL_MODE": mode,
                    "GZ_DISTRO": "harmonic", "PATH": "/dev/null",
                },
                capture_output=True, text=True, timeout=5,
            )
            calls = result.stdout.splitlines()
            if mode == "transient":
                assert result.returncode == 0, result.stderr
                assert calls == failed_attempt + ["update", "install"]
            else:
                assert result.returncode > 0, (calls, result.stderr)
                attempts = calls.count("update")
                assert attempts > 1
                assert calls == failed_attempt * attempts
