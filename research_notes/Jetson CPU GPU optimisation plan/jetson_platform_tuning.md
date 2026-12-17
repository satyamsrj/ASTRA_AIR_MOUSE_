# Jetson Orin Nano 8 GB platform tuning for a real-time robotics stack (CPU, GPU, power, thermal, memory)

Scope note: Orin Nano 8 GB, JetPack 6.x (L4T R36.x), research date 1 Nov 2026. Where a source describes Orin NX/AGX/Thor, that is stated. Lines under "Inferences" are my own reasoning, not sourced facts. Several vendor/forum sources are anecdotal and are flagged as such.

## 1. nvpmodel power modes, clocks, jetson_clocks, power/thermal, throttling

### Takeaway
On Orin Nano 8 GB the "Super" flashing config (`jetson-orin-nano-devkit-super.conf`) gives 15W / 25W / MAXN_SUPER. MAXN_SUPER is uncapped and NVIDIA calls it experimental, so it can trip hardware over-current throttling at power peaks. The 25W mode actually has a lower CPU max (1344 MHz) than the 15W mode (1497.6 MHz). A custom nvpmodel mode is NVIDIA's recommended route for sustained loads.

### Cited Findings
- Orin Nano 8GB without Super config: modes 7W and 15W, 6x Arm A78 at 1.5 GHz, GPU 625 MHz, DRAM 68 GB/s. With the Super config: 15W, 25W, MAXN SUPER, CPU 1.7 GHz, GPU 1020 MHz, DRAM 102 GB/s, 67 sparse / 33 dense INT8 TOPS, FP16 17 TFLOPs (vs 10 before). DLA listed "NA". — [NVIDIA JetPack 6.2 Super Mode blog](https://developer.nvidia.com/blog/nvidia-jetpack-6-2-brings-super-mode-to-nvidia-jetson-orin-nano-and-jetson-orin-nx-modules)
- New modes require the new flashing configuration; enabling MAXN SUPER after flash/update is `sudo nvpmodel -m 2`. MAXN SUPER is uncapped: if module power exceeds the TDP budget, the module throttles to lower frequencies. NVIDIA advises verifying the thermal design for the new modes (Thermal Design Guide) and using the Power Estimator Tool to create custom profiles and nvpmodel config files. — [NVIDIA JetPack 6.2 blog](https://developer.nvidia.com/blog/nvidia-jetpack-6-2-brings-super-mode-to-nvidia-jetson-orin-nano-and-jetson-orin-nx-modules)
- Power mode table, Orin Nano 8GB (Jetson Linux developer guide, R36.4.3):

  | Mode | ID | Online CPUs | Max CPU MHz | GPU TPC | Max GPU MHz | Max memory (EMC) MHz |
  |---|---|---|---|---|---|---|
  | 15W (default config) | 0 | 6 | 1510.4 | 4 | 624.75 | 2133 |
  | 7W | 1 | 4 | 960 | 2 | 408 | 2133 |
  | Super: 15W | 0 | 6 | 1497.6 | 4 | 612 | 2133 |
  | Super: 25W | 1 | 6 | 1344 | 4 | 918 | 3199 |
  | Super: MAXN_SUPER | 2 | 6 | 1728 | 4 | 1020 | 3199 |

  The guide states MAXN_SUPER is experimental and not meant for prolonged heavy workloads. — [Jetson Linux Developer Guide R36.4.3, Power and Performance](https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html)
- Mode set with `sudo /usr/sbin/nvpmodel -m <x>`, query `-q`; mode persists across power cycles until changed; custom modes live in `/etc/nvpmodel.conf`, capped by the MAXN limit of mode 0. — same R36.4.3 guide
- jetson_clocks sets CPU, GPU and EMC clocks to the static maximums defined by the active nvpmodel mode. Options: `--show`, `--store`/`--restore` (default file `~/.jetsonclocks_conf.txt`), `--fan` (max fan PWM; no longer the default since R32.4). The guide text also says that after running it the nvpmodel mode cannot be changed without a reboot. — same R36.4.3 guide. Contrast: forum answers say to run nvpmodel first, then jetson_clocks, and re-run jetson_clocks if a low mode request fails ([NVIDIA forum, max performance nvpmodel](https://forums.developer.nvidia.com/t/max-performance-for-nx-is-nvpmodel-m2/146847), community-level evidence).
- Default CPU governor is `schedutil`. For performance-sensitive work NVIDIA suggests `uclamp` via the cgroup interface or the `performance` governor; min/max can be pinned via `scaling_min_freq`/`scaling_max_freq` (equal values fix the frequency). Cores can be hot-plugged via `/sys/devices/system/cpu/cpuX/online`. — same R36.4.3 guide
- GPU: 3D scaling toggle `enable_3d_scaling` under `/sys/devices/platform/17000000.gpu/`; limits via `devfreq/17000000.gpu/min_freq|max_freq`; load from `.../load` (divide by 10 for percent). EMC rate readable in `/sys/kernel/debug/bpmp/debug/clk/emc/`; min/max not changeable there, but a static EMC rate can be locked (`mrq_rate_locked`, `state`=1, `bwmgr/bwmgr_halt`=1, write `rate`). Multimedia engines (NVDEC, NVJPG, VIC) use the `tegra_wmark` devfreq governor with actmon load targets. — same R36.4.3 guide
- Over-current limits for the module (VDD_IN via INA3221): Orin Nano 8GB 15W mode: average 15 W, instantaneous 20 W; 25W (Super) mode: average 25 W, instantaneous 25 W. OC throttle levels: Light 50%, Medium 75%, Heavy 87.5% clocks. Table lists OC2 throttle 50% / OC3 87.5% in 15W and 50% / 50% in 25W. Under-voltage OC1 at about 4.5 V. The host OS is not notified of these hardware events. The fetched table did not list a MAXN_SUPER row. — same R36.4.3 guide
- Thermal limits for Orin NX/Nano series: software throttle 99.0 C, hardware throttle 103.0 C, software shutdown 104.5 C, hardware shutdown 105.0 C. Kernel cooling uses `cpufreq_cooling`/`devfreq_cooling`, a PID passive governor, and the fan is the first line of defence. Fan profiles "quiet" (default) and "cool"; quiet profile only reaches full PWM at the lowest temperature-margin trips. Check with `sudo nvfancontrol -q`. — same R36.4.3 guide
- NVIDIA staff on an Orin Nano forum thread: OC3 counter (`oc3_event_cnt`, under `/sys/class/hwmon/hwmon*/oc*`) means instantaneous high power; MAXN_SUPER is "an unconstraint power mode rather than best performance mode"; recommended workaround is a custom power mode configuration for the use case. — [NVIDIA forum: Orin Nano hitting system throttled due to over current](https://forums.developer.nvidia.com/t/jetson-orin-nano-hitting-system-throttled-due-to-over-current/340708)
- Anecdotal: a user hit the over-current warning at about 2.5 A on a 19 V supply in MAXN SUPER; another forum thread reports Super-mode inputs need adequate VDD_IN (replies for Orin NX mention a minimum of 8 V; not confirmed for Nano by NVIDIA text I could read). Some replies in these threads are flagged as LLM-generated and unreliable. — [SparkFun community thread](https://community.sparkfun.com/t/jetson-orin-nano-overcurrent/64960); [NVIDIA forum thread](https://forums.developer.nvidia.com/t/jetson-orin-nano-jetpack-6-2-1-super-mode-for-manufacturing-module/343676)
- NVIDIA forum guidance: devkit carrier and thermal design support up to 25 W; moderators suggest custom power modes and running MAXN only briefly. — [NVIDIA forum: Power modes / custom mode for Orin Nano Super](https://forums.developer.nvidia.com/t/how-to-create-a-custom-power-mode-configuration-for-a-orin-nano-super/350711) (thread referenced via search summary; contents not fetched in full)
- Ultralytics on Orin Nano Super: enable `nvpmodel -m 0` and `jetson_clocks`; install jetson-stats (`jtop`) for monitoring. — [Ultralytics NVIDIA Jetson guide](https://docs.ultralytics.com/guides/nvidia-jetson/)

### Inferences
- Mode choice vs workload: FUEL (single-threaded, saturated core 3) is CPU-frequency-bound. 25W mode caps CPU at 1344 MHz, about 10% below the Super 15W mode (1497.6) and 22% below MAXN_SUPER (1728). So "25W" is not a strict superset of "15W" for CPU-bound work; it buys GPU (918 vs 612 MHz) and EMC (3199 vs 2133 MHz).
- Your bench (about 8.9 W, 51-56 C open air) is far below 15 W, so over-current throttling is probably not currently active; peak instantaneous power at TensorRT bursts plus FAST-LIO bursts is what the OC3 counter would reveal. Check `oc*_event_cnt` before and after a mission.
- A custom nvpmodel mode (CPU 1728 MHz, GPU capped around 612-765 MHz, EMC 3199) would likely hold the budget in a closed airframe better than uncapped MAXN_SUPER. The 40 ms/10 Hz detector at about 55% GPU in MAXN_SUPER likely has headroom to run at a lower GPU cap, but this must be measured.
- Closed airframe: fan quiet profile means the fan stays low until temperature margin is small; set `cool` profile or run `jetson_clocks --fan` only if airflow exists. Unsourced numbers for in-airframe temperature rise are not available; plan a soak test with `tegrastats` logging.
- The statement that nvpmodel cannot be changed after jetson_clocks conflicts with forum experience; test on the target image before relying on runtime mode switching in flight scripts.

### Gaps
- No NVIDIA-sourced measured watt figure for sustained MAXN_SUPER on Orin Nano 8 GB found; only anecdotes.
- The MAXN_SUPER row of the over-current table and exact trip currents were not seen in the portion of the guide read.
- No closed-enclosure thermal data for Orin Nano found (vendor fanless claims are marketing, not used).
- NVIDIA Thermal Design Guide and Orin Nano Product Design Guide were not retrieved.

## 2. CPU isolation: isolcpus/nohz_full, cgroups v2 cpusets, Docker cpuset, SCHED_FIFO, IRQ affinity, taskset loops

### Takeaway
Kernel-level isolation (`isolcpus`/`nohz_full`/`rcu_nocbs`) is documented working on Orin Nano for at least one real-time use (EtherCAT, one isolated core), but IRQ affinity for PCIe MSI devices (NIC, NVMe) is NOT movable on R36.x, so IRQs stay on CPU0 and the cores to keep clear of your own tasks are CPU0 (and arguably its neighbours). Docker `--cpuset-cpus` is the clean replacement for a taskset re-pin loop when you control `docker run`.

### Cited Findings
- Orin Nano example: Acontis EtherCAT guide isolates CPU 3 with `isolcpus=3 nohz_full=3 rcu_nocbs=3` (plus idle/frequency parameters) in `/boot/extlinux/extlinux.conf`; they noted one native Ethernet port. — [Acontis EC-Master on Jetson Orin Nano](https://www.acontis.com/zh/ethercat-controller-with-ec-master-on-nvidia-jetson-orin-nano.html)
- Orin NX community guide treats PREEMPT_RT, NO_HZ_FULL, CPU isolation and RCU no-callback as a set (isolating cores 1-5), warning that omitting any one brings jitter back; isolcpus removes cores from scheduler domains so threads are not load-balanced onto/off them. — [Axelera community post (Orin NX)](https://community.axelera.ai/axelera-embedded-3/jetson-metis-real-time-inference-on-stereo-camera-1381)
- NVIDIA's real-time kernel documentation exists (Developer Preview for Orin Nano in the R38/R39 docs; examples use Thor core numbers). For JetPack 6.2.x, Seeed documents building/flashing PREEMPT_RT (R36.4.4, official NVIDIA RT config via build script `-r`; verify with `uname -r` ending `-rt-tegra`, `/sys/kernel/realtime`). A forum thread on R36.4.7 suggests NVIDIA staff recommending later releases (JetPack 6.2.2 / JetPack 7.2) and mentions a critical issue; details were cut off. — [NVIDIA RT kernel docs (r38.2)](https://docs.nvidia.com/jetson/archives/r38.2/DeveloperGuide/SD/Kernel/RealTimeKernel.html); [Seeed PREEMPT_RT on JetPack 6.2.1](https://wiki.seeedstudio.com/flash_preempt_rt_kernel_on_recomputer_jetson_jetpack_6_2_1/); [NVIDIA forum thread](https://forums.developer.nvidia.com/t/preempt-rt-installation-for-jetson-agx-orin/372385)
- IRQ affinity: on R36.2 (Orin NX) writing `/proc/irq/<n>/smp_affinity` fails for PCIe MSI IRQs (NIC: EINVAL; NVMe: EIO); all sit on CPU0. Cause: R36 device tree dropped the GICv2m MSI controller. NVIDIA position: supported on R35.x, not R36.x, "no plan to add this". — [NVIDIA forum: Orin NX R36.2 cannot change IRQ smp affinity](https://forums.developer.nvidia.com/t/orin-nx-r36-2-cannot-change-irq-smp-affinity/280988)
- Separate threads report the same on AGX Orin, with a staff reply describing it as a known issue not to be fixed, and an EtherCAT user whose isolated-core Ethernet timing stayed jittery on Orin NX/Nano. — [AGX Orin RX IRQ thread](https://forums.developer.nvidia.com/t/jetson-agx-orin-intel-network-card-rx-interrupts-locked-to-cpu0-despite-affinity-settings/335623); [Ethernet latency thread](https://forums.developer.nvidia.com/t/ethernet-port-strange-unusual-latency-spikes-pattern/310218) (summarised via search snippets)
- General method: put RT application on isolated CPUs and let remaining CPUs handle IRQs and kthreads, via `/proc/irq/<N>/smp_affinity_list`; cannot clear all CPUs for an IRQ. — [Ubuntu real-time docs: tune IRQ affinity](https://ubuntu.com/real-time/docs/how-to/tune-irq-affinity/)
- Docker: `--cpuset-cpus` pins a container to cores; `--cpus` is a CFS quota; real-time inside containers needs `--cap-add=sys_nice`, `--ulimit rtprio=<n>`, and for RT-group scheduling `CONFIG_RT_GROUP_SCHED` plus daemon `--cpu-rt-runtime` (misconfiguration can destabilise the host). `--memory`/`--memory-swap`: swap equal to memory disables swap; `free` inside a container shows host swap. — [Docker resource constraints](https://docs.docker.com/engine/containers/resource_constraints/)
- cgroup v2 cpuset: hierarchical; `cpuset.cpus` is a request, `cpuset.cpus.effective` the granted set. (Partition `root`/`isolated` text was not retrievable from the page portion read.) — [Linux kernel cgroup-v2 doc](https://docs.kernel.org/admin-guide/cgroup-v2.html)
- NVIDIA suggests `uclamp` via the cgroup interface as an alternative to the performance governor. — [Jetson Linux Developer Guide R36.4.3](https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html)

### Inferences
- Because Ethernet/PCIe MSI IRQs are fixed on CPU0 on R36 (per the Orin NX thread; Orin Nano's own Ethernet is not confirmed by a Nano-specific thread), the Livox LiDAR UDP RX softirq work likely lands on CPU0, which is one of your FAST-LIO2 cores. Check `/proc/interrupts` and `/proc/softirqs` per core during a run. Option: move the LiDAR driver or FAST-LIO2 away from core 0, or put non-critical tasks on 0 and FAST-LIO2 on 1-2. If you use a USB Ethernet adapter instead, USB IRQ affinity may be writable (untested here).
- Your 3-second taskset loop leaves up to 3 s of mis-placement for new threads/processes and can fight the scheduler; Docker `--cpuset-cpus` (or one container per group) fixes placement at creation. The read-only cgroup problem in the dev container usually does not apply to `docker run` on the host. Whether cpuset partitions work on the Jetson kernel was not verified.
- `chrt -f` (SCHED_FIFO) for mavros/safety nodes needs `--cap-add=sys_nice` and `--ulimit rtprio`. Giving FIFO to a spinning thread on a shared core can starve everything else on it; use only on an isolated core or for short-duty threads, and keep the default RT throttling (`kernel.sched_rt_runtime_us`) on. PREEMPT_RT on JetPack 6 is available but officially lower-maturity; benefit is mostly latency jitter, not throughput, and FUEL saturation is a throughput/placement problem rather than a latency one.
- FUEL on core 3 at 96-100% p90 is single-thread bound. Giving it a core with no other work (and, if possible, higher CPU clock) is more valuable than any RT patch. Moving mavros/safety off core 2 to avoid sharing with the LiDAR driver and py_trees is a candidate if core 2 shows contention.

### Gaps
- No Orin Nano-specific confirmation that IRQ affinity is unwritable on R36.4 (evidence is Orin NX/AGX R36.2); needs a test (`echo 1 > /proc/irq/N/smp_affinity`).
- Docker `--cpuset-cpus` on Jetson and cgroup v2 `cpuset.cpus.partition` behaviour on L4T 36 not found in any source.
- No measured benefit data for isolcpus/nohz_full on a ROS stack on Orin Nano.

## 3. TensorRT on Orin Nano: DLA, INT8 vs FP16, CPU offload, media engines

### Takeaway
Orin Nano has no DLA (and no PVA), no NVENC, so everything runs on the GPU and any video encoding (e.g., a recorder) is software on the CPU. FP16 is the safe choice; INT8 gives roughly 1.2-1.3x further speed for YOLO-nano class models with a measurable accuracy cost.

### Cited Findings
- NVIDIA's Super-mode table lists DLA as NA for Orin Nano 8GB. — [NVIDIA JetPack 6.2 blog](https://developer.nvidia.com/blog/nvidia-jetpack-6-2-brings-super-mode-to-nvidia-jetson-orin-nano-and-jetson-orin-nx-modules). Ultralytics' DLA list names AGX Orin, Orin NX 16GB and Orin NX 8GB, not Orin Nano; DLA needs FP16/INT8. — [Ultralytics Jetson guide](https://docs.ultralytics.com/guides/nvidia-jetson/). A Taiwanese review says the entry-level platform lacks DLA and PVA. — [iThome review](https://www.ithome.com.tw/review/154773) (secondary)
- Ultralytics YOLO26n on Orin Nano Super (8GB), JetPack 6.1, ultralytics 8.4.33, inference only (excludes pre/post): PyTorch 15.60 ms; TensorRT FP32 7.53 ms; FP16 4.57 ms (mAP50-95 0.480); INT8 3.80 ms (mAP50-95 0.449). — [Ultralytics Jetson guide](https://docs.ultralytics.com/guides/nvidia-jetson/)
- Community YOLOv8n on Orin Nano 8GB: FP32 119.5 FPS, FP16 225.3 FPS (4.43 ms), INT8 286.2 FPS (3.49 ms). — [hokwangchoi jetson-orin-nano-benchmarks](https://github.com/hokwangchoi/jetson-orin-nano-benchmarks) (community, unverified)
- Older YOLOX-S (JetPack 5.1.2, TensorRT 8.5.2): FP16 97.8 FPS, INT8 126.3 FPS, INT8 mAP 31.0 vs 35.2 (calibration issue). A forum user saw YOLOv8s INT8 only about 1.5x FP16. A custom attention model was slower in INT8 due to FP32 fallback. — [Idein aicast_jetson_benchmark](https://github.com/Idein/aicast_jetson_benchmark); [NVIDIA forum: Orin Nano fp16/int8](https://forums.developer.nvidia.com/t/jetson-orin-nano-fp16-int8-performance/326723) (summarised via search; not fully read)
- Ultralytics notes INT8 does not work with TensorRT 10.x in its DeepStream guide (version caveat). — [Ultralytics DeepStream guide](https://docs.ultralytics.com/guides/deepstream-nvidia-jetson)
- Zero-copy/unified memory: on Tegra CPU and iGPU share the same DRAM. Pinned memory is uncached on the CPU for devices without I/O coherency below compute capability 7.2 (Orin is 8.7, so it has I/O coherency; `cudaHostRegister` unsupported below 7.2). Unified memory without concurrent access is cached on both sides but pays coherence overhead on launch/sync; the doc recommends pinned over unified where deterministic behaviour matters, and benchmarking rather than assuming. Device memory for GPU-only intermediates. — [CUDA for Tegra app note](https://docs.nvidia.com/cuda/cuda-for-tegra-appnote/index.html)
- Open-source TensorRT YOLO wrappers implement GPU letterbox/BGR-RGB/normalise in one CUDA kernel into the TRT input buffer, pinned host staging with async H2D copies, `cudaHostAllocMapped` option for unified-memory systems, EfficientNMS plugin export for GPU NMS; no independent Jetson benchmarks found. — [YOLOs-CPP-TensorRT](https://github.com/Geekgineer/YOLOs-CPP-TensorRT/wiki); [trtutils](https://trtutils.readthedocs.io/en/stable/source/trtutils.impls.common.html); [TensorRT-YOLO via ecosyste.ms](https://awesome.ecosyste.ms/projects/github.com%2Flaugh12321%2Ftensorrt-yolo)
- Orin Nano has no NVENC; NVIDIA's workaround is software encoding (libav/libx264, GStreamer `x264enc`) with NVIDIA-accelerated decode/capture. — [NVIDIA Software Encode in Orin Nano](https://docs.nvidia.com/jetson/archives/r36.2/DeveloperGuide/SD/Multimedia/SoftwareEncodeInOrinNano.html)
- No hardware JPEG encoder on Orin Nano (NVIDIA staff). MJPEG decode via `nvv4l2decoder mjpeg=1` is supported, but one JetPack 5.1.1 USB-camera thread reported 3-5 fps and high latency (known issue, no confirmed fix). jetson-ffmpeg `mjpeg_nvmpi` uses NVJPG, baseline JPEG only; NVJPG clock reportedly 115 MHz by default before JP 5.1.2, helped by jetson_clocks. — [NVIDIA forum: NVJPG HW coder](https://forums.developer.nvidia.com/t/nvjpg-hw-coder-for-jpg/234504); [nvjpegdec for USB camera](https://forums.developer.nvidia.com/t/nvjpegdec-does-not-work-for-usb-camera/280767); [jetson-ffmpeg FAQ](https://github.com/gjrtimmer/jetson-ffmpeg/wiki/FAQ)
- Multimedia engines (NVDEC, NVJPG, VIC) scale with the `tegra_wmark` governor; tegrastats shows NVENC/NVDEC freq only while in use. — Jetson Linux Developer Guide R36.4.3 and [Tegrastats page](https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/AT/JetsonLinuxDevelopmentTools/TegrastatsUtility.html)

### Inferences
- With no DLA, GPU headroom is the only offload target. Your 40 ms / 10 Hz detector at about 55% GPU suggests the 40 ms is dominated by pre/post-processing, queueing or the 10 Hz cadence, not by network inference: published YOLO-nano inference is 3.5-4.6 ms, though your model size is not stated. Profile (nsys or per-stage timers) before choosing INT8; if the model is nano/small-class, INT8 would save only about 1 ms and cost about 3 mAP points.
- CPU savings are most likely from: GPU preprocessing (letterbox/normalise on CUDA), EfficientNMS in the engine, pinned/mapped buffers, a persistent CUDA stream with async copies, and decoding camera frames with NVDEC/NVJPG where the format allows. If the camera is CSI/YUV or raw, there is no decode cost to save.
- The recorder on cores 4-5 cannot use hardware H.264/H.265 encode; if it currently software-encodes, that is a significant CPU consumer. Options (my suggestion, unsourced benefit): record raw/JPEG-compressed topics at lower rate, or accept x264 `ultrafast` on a dedicated core.
- Camera decode by NVJPG for MJPEG USB cameras has reported latency problems; test before committing.

### Gaps
- No Orin Nano-specific benchmark found for bigger YOLO variants (s/m) under Super mode with pre/post-processing included end to end.
- Hardware NVDEC/NVJPG throughput numbers from the Orin Nano datasheet were not retrieved (only a third-party page claimed 1080p30 decode; not relied on).
- No source quantifying CPU saved by GPU preprocessing/EfficientNMS on Jetson.
- CUDA streams/priorities guidance specific to Jetson not sourced.

## 4. Unified memory pressure on 8 GB, swap and zram

### Takeaway
CPU and GPU draw from one 8 GB pool, swap is not usable as GPU memory, and container OOMs can occur while totals look fine. At 3.6 GB used you have headroom, but the safest steps are headless operation, a modest swap on NVMe or kept zram, and container memory limits with swap disabled for the real-time container.

### Cited Findings
- CPU and iGPU share the same SoC DRAM on Tegra, so device/host/unified allocations compete for the same memory. — [CUDA for Tegra app note](https://docs.nvidia.com/cuda/cuda-for-tegra-appnote/index.html)
- Swap is not GPU allocatable memory (NVIDIA forum); contiguous-allocation failures can occur despite free RAM; container OOM reports exist where jtop showed GPU memory not exhausted (AGX Orin case). Some answers in these threads are unreliable. — [NVIDIA forum: large models on Orin Nano Super](https://forums.developer.nvidia.com/t/unable-to-load-large-models-on-jetson-orin-nano-super-despite-sufficient-ram/348975); [forum: canary OOM on AGX Orin](https://forums.developer.nvidia.com/t/oom-error-running-canary-1b-v2-on-jetson-agx-orin-memory-not-actually-full/349754)
- Jetson AI Lab RAM optimisation: disable desktop (`systemctl set-default multi-user.target`) to free about 800 MB; optionally disable `nvzramconfig` and use a swap file on NVMe; disable `nvargus-daemon` if no CSI cameras; reboot required. — [Jetson AI Lab RAM optimisation](https://www.jetson-ai-lab.com/tutorials/ram-optimization)
- Ultralytics: headless boot saves up to about 865 MB, disabling unused services about 32 MB, no image display about 200+ MB. — [Ultralytics Jetson guide](https://docs.ultralytics.com/guides/nvidia-jetson/)
- tegrastats `RAM X/Y (lfb NxZMB)`: lfb is largest free block (fragmentation indicator); SWAP shows used/total/cached. — [Tegrastats utility](https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/AT/JetsonLinuxDevelopmentTools/TegrastatsUtility.html)
- Docker `--memory` with `--memory-swap` equal to it disables container swap; unset gives swap equal to memory. — [Docker docs](https://docs.docker.com/engine/containers/resource_constraints/)
- Community Jupyter-on-Jetson guide uses `--memory=6g --memory-swap=10g` on Orin Nano JP 6.1 (community, weak). — via [NVIDIA forum search results](https://forums.developer.nvidia.com/t/unable-to-load-large-models-on-jetson-orin-nano-super-despite-sufficient-ram/348975)

### Inferences
- In flight, swapping any realtime process (FAST-LIO2, FUEL occupancy grids) causes latency spikes. Prefer `vm.swappiness` low (e.g., 10) and avoid swap thrash; zram (compressed RAM) is cheaper than disk swap but burns CPU on cores that are also doing work. Setting `--memory-swap` equal to `--memory` for the stack container gives a deterministic OOM instead of a stall, but is a policy choice for you.
- Watch `lfb` in tegrastats: shrinking lfb with large free memory means fragmentation, relevant for TensorRT engine loading at start.
- At 3.6 / 7.6 GB there is room; the risk is a growing rosbag/recorder page cache or map growth over long flights. Run a soak test.

### Gaps
- No Orin Nano 8 GB-specific recommended swap size or zram setting from NVIDIA found.
- Not verified what JetPack 6 default zram configuration is for the Orin Nano image (the `nvzramconfig` service name comes from the AI Lab guide).

## 5. tegrastats / monitoring metrics in flight

### Takeaway
Use `tegrastats --interval <ms> --logfile <file>` plus the hwmon over-current counters, since hardware throttling is not reported to the OS and tegrastats alone will not tell you why clocks dropped.

### Cited Findings
- tegrastats fields: RAM and lfb, SWAP, per-core CPU load@MHz (off if core offline; load is approximate), EMC bandwidth % @ MHz, GR3D_FREQ GPU % @ MHz, VIC_FREQ, APE, NVENC/NVDEC freq when active, NVDLA when present, temperatures per thermal zone, power rails mW (current/average). Options: `--interval` (ms, default 1000), `--logfile`, `--verbose`, `--stop`. — [Tegrastats utility, R36.4.3](https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/AT/JetsonLinuxDevelopmentTools/TegrastatsUtility.html)
- The page documents rail names for AGX Orin only and does not cover Orin Nano specifically. — same
- Hardware (OC/thermal) throttling is not reported to the host OS; the guide suggests detecting clock drops via a cycle-counter-based measurement. Overcurrent event counters and enabled throttle types are in hwmon sysfs (`oc*_event_cnt`, `oc*_throt_en`). INA3221 channels expose voltage/current/limits in `/sys/class/hwmon/hwmon<x>/`. Thermal zones: cpu-thermal, gpu-thermal, soc0-2, tj-thermal, etc. — [Jetson Linux Developer Guide R36.4.3](https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html)
- GPU load via `/sys/devices/platform/17000000.gpu/load` (divide by 10); `jetson-stats`/`jtop` for dashboards. — same guide; [Ultralytics guide](https://docs.ultralytics.com/guides/nvidia-jetson/)

### Inferences
- Suggested in-flight log set (1 s interval or finer): per-core CPU load and MHz (confirms FUEL core saturation and any frequency drop), GR3D_FREQ % and MHz, EMC %@MHz, RAM/lfb/SWAP, tj/cpu/gpu temperatures, VDD_IN power, plus periodically `oc*_event_cnt` and `nvpmodel -q`. A clock drop at constant mode with rising OC counts means electrical limit, with rising tj temperature means thermal.
- Alert thresholds worth setting: tj above about 85 C (well ahead of 99 C software throttle; the 85 C figure is my own margin), any increase in OC counters, lfb shrinking, swap used above zero, CPU MHz below mode maximum.
- Battery side (6S): input must stay within the module's VDD_IN range via your regulator; brownout during motor current spikes can trigger OC1 under-voltage throttling (about 4.5 V per the guide). Whether the carrier regulator feeds 5 V or higher is hardware-specific and not established here.

### Gaps
- Exact INA3221 channel/rail names for Orin Nano not found in the documentation read.
- No source on tegrastats overhead when logging at 100 ms intervals.
