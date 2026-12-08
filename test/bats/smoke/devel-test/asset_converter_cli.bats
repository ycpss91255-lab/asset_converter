#!/usr/bin/env bats
#
# devel image carries the converter runtime deps and asset_converter is
# importable, so `just docker run -- python -m asset_converter ...` works.

setup() {
  load "${BATS_TEST_DIRNAME}/test_helper"
}

@test "python -m asset_converter --help exits 0" {
  run python -m asset_converter --help
  assert_success
}

@test "converter runtime deps import (pxr, urdf_usd_converter, yaml)" {
  run python -c "import pxr, urdf_usd_converter, yaml"
  assert_success
}
