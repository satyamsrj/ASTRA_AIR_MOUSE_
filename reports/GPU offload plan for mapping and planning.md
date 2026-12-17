# GPU offload plan for LiDAR mapping and planning (Jetson Orin Nano 8 GB)

3 Nov 2026. Plan only: no code has been changed. Sources are a static read of our code and a web
search, done by two agents and spot-checked. Figures marked *estimate* are reasoning with no
benchmark behind them.

## Summary

Only one piece of work is both heavy and a good GPU fit: FUEL's map update. That update is the
obstacle inflation (`clearAndInflateLocalMap`) plus the distance map (`updateESDF3d`). The map is
finer than we had assumed: 0.05 m voxels over 36 x 16 x 2 m, which is **9.2 M voxels**. Rate-limiting
that update to 4 Hz (B11) cut the planner from 75% to 56% of its core, which shows that this
update is a large share of the planner's CPU.

FAST-LIO is not worth moving, because it uses 22% of one core. The path search, trajectory
optimiser and route ordering (TSP) are small sequential problems that a GPU would make slower.

The blocker is not the algorithm. Our container has no CUDA: it is Ubuntu 20.04 for ROS Noetic,
and JetPack 6's CUDA is built for 22.04. The first step is therefore a one-hour check of whether a
CUDA kernel can run inside the container at all. The second is a profile that shows how much of
the planner's core the map update really takes. The same split by lines that a GPU needs also
runs on the idle CPU cores 4-5 with OpenMP. That CPU version comes first, because it needs no
CUDA and becomes the reference that a GPU version has to match.

## Where the work is and what fits a GPU

| Work | Where | How often | GPU fit | Decision |
|---|---|---|---|---|
| Inflation (3-pass EDT, then threshold at 0.4 m) | `sdf_map.cpp:379` | every scan, or 4 Hz with B11 | **Strong**: every line is independent | Stage 1-2 |
| Distance map (3-pass EDT) | `sdf_map.cpp:154` | after inflation | **Strong**: same structure | Stage 1-2 |
| Viewpoint visibility (about 216 candidates x yaws x short raycasts) | `frontier_finder.cpp:830, :946` | each replan | Good: independent rays | Stage 3 |
| Scan insertion (raycast from sensor to each point, log-odds update) | `sdf_map.cpp:261` | every scan, a few thousand rays of up to 130 voxels | Moderate: rays overlap, so updates must be atomic | Only if the profile demands it |
| Frontier search and clustering (BFS) | `frontier_finder.cpp:65` | 2 Hz and each replan | Weak: the mask is parallel, the clustering is not | CPU |
| Pairwise A* costs, LKH TSP, kinodynamic A*, B-spline (NLopt) | `fast_exploration_manager.cpp`, `kinodynamic_astar.cpp`, `bspline_optimizer.cpp` | each replan | Poor: small, sequential, sensitive to latency | CPU |
| Distance queries inside the optimiser (`getDistWithGrad`) | `sdf_map.cpp:598` | tens of points per iteration | Poor: launch cost is larger than the work | CPU, reads the shared buffer |
| FAST-LIO (nearest neighbour on ikd-tree, IESKF, map add) | `laserMapping.cpp` | 10 Hz | Poor without a different algorithm: the ikd-tree is a pointer tree; 22% of a core | CPU, already uses OpenMP |

## Stages and gates

**Stage 0: measure before building (about half a day, no flight-code change)**
1. Profile `exploration_node` with `perf record -g` during the existing 6-minute replay, with B11
   off and at 4 Hz. Output: the share of core 3 for scan insertion, inflation, distance map,
   frontier search, viewpoints and optimiser.
2. Check that CUDA can run in the container. Inside a throw-away copy of the onboard image, try
   a hello-world kernel two ways:
   - (a) the nvidia container runtime plus a focal/arm64 CUDA toolkit;
   - (b) an `l4t` base image with ROS Noetic built from source.

   If neither works, the only GPU route is a separate host process that shares the map through
   `/dev/shm`; the container already runs with `--ipc=host`. That route is much more work.
3. Measure the GPU baseline with `tegrastats` and the detector at the flight rate of 5 Hz:
   GR3D %, and the detector's frame time p50/p99.

**Gate A:** carry on only if inflation plus distance map account for at least 30% of core 3
with B11 at 4 Hz. Otherwise B11 alone is enough, and the rest of this plan is not worth its
risk.

**Stage 1: inflation and distance map in parallel on CPU cores 4-5 (2-3 days)**
- Split each EDT pass over lines with OpenMP, 2 threads pinned to cores 4-5.
- Convert the buffers from `double` to `float` (the distance buffer is 74 MB per `double`
  buffer).
- Replace the inflation EDT with a direct sphere dilation, which gives the same result.
- Put it behind a parameter that is off by default, like B11.
- Check: the CPU and parallel results are identical on the replay (inflated cells exactly,
  distances within 1e-4 m), then flight-check it in a simulation mission.
- Expected gain on core 3: most of the remaining map-update share, moved onto 2 cores that
  are 9-13% busy without the detector and about 50% busy with it (*estimate*).

**Gate B:** go to the GPU only if core 3 is still above about 85% p90 after Stage 1, or if cores
4-5 cannot also carry the detector.

**Stage 2: inflation and distance map on the GPU (1-2 weeks, only if Gate B and the Stage 0
CUDA check pass)**
- Same line-wise kernels as Stage 1, one launch per pass. Use the exact GPU EDT (Parallel
  Banding Algorithm, which NVIDIA has shown on Xavier) or the simple 1D lower-envelope per line.
- Keep the occupancy, inflation and distance buffers in pinned host memory that both the CPU
  and the GPU can see. The Jetson has no PCIe copy, so the CPU planner reads the result after
  one sync.
- Bandwidth bound: about 220 MB moved per full-map update, which is a few ms at the Orin
  Nano's about 100 GB/s (*estimate*). In practice only the local box is updated.
- The CPU path stays as the fallback, selected by a parameter.
- Risk: the GPU takes turns between our kernels and the TensorRT detector (Jetson time-slices
  processes; stream priorities only work inside one process). Accept only if the detector's
  p99 frame time rises by under 10% at 5 Hz.

**Stage 3: viewpoint visibility on the GPU (1 week, after Stage 2)**
- One kernel for all candidate x yaw x cell visibility tests in `sampleViewpoints`, reading the
  occupancy buffer already shared in Stage 2.
- It shortens each replan more than it lowers mean CPU (*estimate*).

**Not planned:**
- Moving FAST-LIO to a GPU port (GLIM, FAST_LIO_GPU, cuda VGICP). These are ROS 2 or have no
  Jetson figures, and they would save at most 0.2 core.
- nvblox. It is ROS 2-only, targets a newer JetPack, and would mean rewriting FUEL's map
  interface.
- A GPU path search, optimiser or TSP. No published exploration planner does this on a Jetson.

## Risks

- **CUDA in a 20.04 container on JetPack 6 is unproven.** This is the main risk to everything
  after Stage 1, which is why Stage 0 checks it first.
- **GPU contention with the detector** can make the detector's frame times uneven. It is
  measured in Stages 0 and 2.
- **Memory:** float buffers save about 100 MB. A GPU copy adds nothing if the buffers are
  shared, or about 150 MB if the CPU and GPU each hold a copy.
- **Thermal and power:** extra GPU load in a closed frame. Re-check temperatures and the
  over-current counters in the 30-minute thermal test.

## Sources

Code: `fuel/fuel_planner/plan_env/src/sdf_map.cpp`, `map_ros.cpp`,
`active_perception/src/frontier_finder.cpp`, `exploration_manager/launch/algorithm.xml` (0.05 m
resolution, line 36), `FAST_LIO/src/laserMapping.cpp`, `docker/Dockerfile.jetson` ("needs no
CUDA").

Web:
- [nvblox](https://github.com/nvidia-isaac/nvblox) and
  [Isaac ROS nvblox](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_nvblox/index.html)
- [PBA exact EDT](https://www.comp.nus.edu.sg/~tants/pba.html)
- [NVIDIA EDT on Xavier, GTC 2019](https://developer.download.nvidia.com/video/gputechconf/gtc/2019/presentation/s9165-euclidean-distance-transform-on-xavier.pdf)
- [Tegra GPU scheduling study](https://arxiv.org/html/2401.16529v1)
- [MPS on JetPack 6.1, NVIDIA forum](https://forums.developer.nvidia.com/t/jetson-orin-with-jetpack6-1-support-mps/317978)
- [CUDA for Tegra](https://docs.nvidia.com/cuda/pdf/CUDA-For-Tegra-AppNote.pdf)
- [GLIM](https://koide3.github.io/glim/docs_cpp/index.html)
