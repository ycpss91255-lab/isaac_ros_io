#!/usr/bin/env bats
#
# devel-test only: the pytest toolchain runs under Isaac Sim's bundled
# Python, which is the interpreter the plugin runs in.

setup() {
  load "${BATS_TEST_DIRNAME}/test_helper"
}

@test "pytest and pytest-cov run under Isaac Sim python" {
  run /isaac-sim/python.sh -m pytest --version
  assert_success
  run /isaac-sim/python.sh -c "import pytest_cov"
  assert_success
}
