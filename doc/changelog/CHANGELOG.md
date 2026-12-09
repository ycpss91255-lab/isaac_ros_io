# Changelog

## [Unreleased]

### Added
- Adopted the `ycpss91255-lab/base` v0.43.0-rc9 subtree and generated project scaffolding (#22).
- Based the Dockerfile on NVIDIA's official `nvcr.io/nvidia/isaac-sim:6.2.0.1` image with `devel` and `devel-test` stages and no runtime stage (#22).
- Installed `pytest` and `pytest-cov` under `/isaac-sim/python.sh` in `devel-test` (#22). Running pytest with the `--cov-fail-under=80` gate is deferred to the package skeleton (#23).
- Added three Bats smoke tests, bringing the total to five (#22).
- Added the `isaac_ros_io` package with a minimal `attach(stage, robot_prim, config)` entry point, a root `plugin.toml`, and pytest unit tests with an 80% coverage gate in `devel-test` (#23).

### Changed
- Consolidated CI into `main.yaml` with a single required `ci-rollup` check and a `merge_group` trigger. Enabled `free_disk_space` and `disable_cache` for the Isaac Sim build (#22).

### Removed
- Removed the standalone `ci.yaml` workflow (#22).
