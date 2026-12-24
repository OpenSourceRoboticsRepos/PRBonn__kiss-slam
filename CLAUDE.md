# CLAUDE.md

Guidance for Claude Code when working in this repository.

## What it is

KISS-SLAM (Guadagnino et al., IROS 2025): LiDAR-only SLAM as a Python package with a small C++ core.
KISS-ICP gives the odometry, MapClosures detects loops, g2o optimises the pose graph. The paper uses
one default configuration for every dataset. Tag `IROS25` holds the code of the paper; the later
commits on `main` only change the occupancy mapper and the documentation.

## Build and run

```
sudo apt install git python3-pip libeigen3-dev libsuitesparse-dev
python3 -m pip install .            # scikit-build-core < 1, see the Dockerfile
kiss_slam_pipeline --help
kiss_slam_pipeline --dataloader nclt <data>/2012-01-08
kiss_slam_dump_config               # writes the default kiss_slam.yaml
```

Data loaders come from KISS-ICP (`kiss_icp.datasets`). Results go to `slam_output/<time>/` and
`slam_output/latest`; change the folder with the variable `kiss_slam_out_dir`. There are no tests.

## Architecture

- `kiss_slam/tools/cli.py`: command line. `kiss_slam/pipeline.py`: `SlamPipeline`, a subclass of
  the `OdometryPipeline` of KISS-ICP: runs, evaluates, writes poses, graph, local maps, closures and,
  with `--refuse-scans`, the occupancy grids.
- `kiss_slam/slam.py`: `KissSLAM.process_scan`. A new local map starts when the sensor is
  `splitting_distance` (100 m) away from the origin of the current one (straight line, not path
  length). Only then is a loop searched. `fine_grained_optimization` spreads the corrections at the end.
- `kiss_slam/loop_closer.py`: MapClosures candidate, point-to-plane ICP (Open3D), then the overlap
  test (`overlap_threshold` 0.4).
- `kiss_slam/local_map_graph.py`, `voxel_map.py`, `occupancy_mapper.py`, `pose_graph_optimizer.py`:
  Python side of `kiss_slam/kiss_slam_pybind/` (voxel map with normals, Bonxai occupancy grid, g2o).
- `kiss_slam/config/config.py`: pydantic configuration.

## Docker (added for the replication)

- `Dockerfile`: Ubuntu 22.04, versions of July 2025. CPU only.
- `docker/fetch_data.py`: NCLT 2012-01-08, only the synchronised scans, from the end of the archive.
- `docker/run_demo.sh`: KISS-SLAM and KISS-ICP on the complete sequence, then `docker/evaluate.py`,
  which compares with Table I and prints each criterion. The exit code ignores C3 (KITTI function, not
  the metric of the paper, see issue #50) unless `STRICT=1`.

The commands are in the header of the `Dockerfile`.
