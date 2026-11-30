# mola_sm_loop_closure: AI agent context

## What this package is

Offline loop closure for MOLA `CSimpleMap` files (`.simplemap`). It reads a
simplemap built by any MOLA odometry front end, detects and closes loops,
re-optimizes the keyframe poses with GTSAM and writes the corrected simplemap.
Docs: https://docs.mola-slam.org/latest/

Two algorithms, both implementing `LoopClosureInterface`:

- `mola::SimplemapLoopClosure`: groups keyframes into submaps and registers
  submap pairs with ICP. For long maps with noticeable drift.
- `mola::FrameToFrameLoopClosure`: keyframe-to-keyframe ICP with a GNC graph
  optimizer, GNSS factors and optional global registration (`bev`, or
  KISS-Matcher) to seed each candidate.

## Layout

| path | what |
|---|---|
| `module/include/mola_sm_loop_closure/`, `module/src/` | the library; shared helpers in `common/`, BEV global registration in `global_registration/` |
| `apps/mola-sm-lc-cli.cpp` | the CLI: `mola-sm-lc-cli -i in.simplemap -o out.simplemap -p <pipeline.yaml>` |
| `pipelines/` | parameter files for each algorithm and sensor type |
| `test/` | GTest unit tests; most need `mola_test_datasets` |
| `third_party/` | KISS-Matcher and ROBIN git submodules (optional, enable `MOLA_HAS_KISS_MATCHER`) |

## Build and test

On the development server, in the shared colcon workspace:

```bash
cd ~/ros2_ws
colcon build --packages-select mola_sm_loop_closure
colcon test --packages-select mola_sm_loop_closure
colcon test-result --verbose
```

Elsewhere, clone into the `src/` of a ROS 2 colcon workspace (with
`--recurse-submodules` to get KISS-Matcher), then:

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to mola_sm_loop_closure
colcon test --packages-select mola_sm_loop_closure
```

CI: `.github/workflows/ros-build.yml` (colcon build and tests on ROS 2 Docker
images) and `check-clang-format.yml`.

## Code style

- clang-format-14 with the repo's `.clang-format`: `scripts/formatter.sh`
  (`--check` for a dry run).
- Braces on every `if`/`for`/`while`, never one-line statements.
- One variable per declaration.
- Anonymous namespaces instead of `static` for file-local symbols.
- American spelling. No long dashes. Comments short and generic.

## Key dependencies

GTSAM; MRPT 3 (`mrpt_maps`, `mrpt_poses`, `mrpt_viz`; released in rosdistro
as `mrpt3`, MRPT 2.x is not supported); `mp2p_icp` (ICP pipelines);
`mola_georeferencing`, `mola_gtsam_factors`, `mola_pose_list`,
`mola_relocalization`, `mola_yaml`; CLI11; TBB and OpenMP (optional, used by
the `deterministic` parameter).

## ABI and versions

- Shared libraries get the SOVERSION `MAJOR.MINOR` of `package.xml`, so a patch
  release must keep the ABI. Changing the layout of a public type (data members
  added, removed or reordered, virtual functions) or an exported signature
  needs a minor bump (`catkin_prepare_release --bump minor`).
- A `version_gte` in `package.xml` must never exceed the version in the
  dependency's own `package.xml`: the release pipeline cannot satisfy it.
- **Compatibility gates:** when code is gated by a header check, feature macro or version test (`__has_include`, `*_HAS_*`, `MRPT_VERSION >= ...`) only so it builds against dependency versions already released in the active ROS 2 distros, add it to "Compatibility gates" below (gate, dependency, first version with it, date). About once a month, check whether every active (non-EOL) ROS 2 distro ships that version (`ros/rosdistro` `<distro>/distribution.yaml`, then the binary sync); once all do, delete the fallback code and the entry.

## Compatibility gates

Last checked 2026-11-30, against the binary sync of humble, jazzy, kilted (active until its EOL is
announced) and lyrical, and rosdistro for rolling (no synced binaries for its platform yet).
MRPT is the `mrpt3` release: MRPT 3 is required, so tests against MRPT 2.x versions are dead code.

| Gate | Used in | Provided by | First version | Added | In all active distros |
|---|---|---|---|---|---|
| `MOLA_GEOREFERENCING_HAS_NEW_IMU_API` (`check_cxx_source_compiles` probe of `extract_imu_frames_from_sm()`) | `CMakeLists.txt`, `SimplemapLoopClosure.cpp`, `FrameToFrameLoopClosure.cpp` | mola_georeferencing | 3.0.0 | 2026-07-20 | yes: ready to remove |
| `MP2P_ICP_HAS_LOG_FUNCTOR` (CMake `mp2p_icp_VERSION >= 2.6.0`) | `CMakeLists.txt`, `FrameToFrameLoopClosure.cpp` | mp2p_icp | 2.6.0 | 2026-04-14 | yes: ready to remove |
| `MRPT_VERSION >= 0x030602` | `module/src/common/mrpt_gtsam_compat.h` | MRPT | 3.6.2 | 2026-11-06 | no: lyrical (3.3.1) |

Not listed, as optional dependencies: `MOLA_HAS_KISS_MATCHER`, `MOLA_SM_LC_HAS_TBB`,
`MOLA_SM_LC_HAS_OPENMP`.
