# Experimental transport comparison — not adopted

The isolated probe sends 1280×720 RGB images at 20 Hz between two ROS processes.
In a single 10 s observation window, default transport received 177 samples with
an 817.884 ms maximum gap; the loopback UDP/8 MiB-buffer profile received 185
samples with a 150.112 ms maximum gap. These are observations, not a proof of
zero loss or of the cause of every simulator stall.

The full 60 s curve replay still failed: camera maximum gap 969.636 ms,
tracking occupancy 64.8%, average fused distance error 2.072 m. The experimental
profile is therefore retained only as reproducible evidence; `scripts/env.sh`
and runtime transport defaults were not changed. Source revision and all
assertions are in `benchmark_report.json`; `transport_manifest.json` records
the experimental environment.

A separate offline resolution probe on 104 captured frames rescued one frame at
confidence 0.25 when changing YOLO input from 640 to 960, but lost four previously
accepted frames. Higher resolution was not adopted either. Its timing is not a
controlled real-time performance benchmark.
