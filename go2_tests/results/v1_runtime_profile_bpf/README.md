# Gazebo runtime diagnostic (not a passing acceptance run)

Source: `64ddf24`. Default D3D12 renderer and DDS transport; no physical robot.
`strace --seccomp-bpf -f -ttt -T -s0 -e trace=sendmsg,sendto` traced only the
owned Gazebo process. A separate 50 ms sampler recorded UTC, monotonic time,
process CPU ticks and thread wait channels in `cpu_samples.jsonl`.

| Odometry gap (monotonic seconds) | Gap | UTC correction inside gap |
|---|---:|---:|
| 92370.453843–92371.309470 | 855.627 ms | −835.053 ms |
| 92402.895184–92403.758173 | 862.989 ms | −789.276 ms |

Gazebo CPU utilization fell from about one core before each gap to 15–16%
during the gap. The sampler's maximum interval was 70.429 ms. All 12,841
completed traced send calls were at most 6.57 ms. UTC is nonmonotonic in this
capture, so send-call attribution to individual monotonic windows is omitted.
The raw send trace is retained compressed; it does not contain message payloads.

The installed Gazebo 11.10.2 `GetWallTime()` calls
`clock_gettime(CLOCK_REALTIME)`. Its physics library calls that exported symbol
through the PLT. The matching [World::Step source](https://github.com/gazebosim/gazebo-classic/blob/gazebo11_11.10.2/gazebo/physics/World.cc#L714-L742)
computes sleep from consecutive wall-clock readings, explaining a wait for
backward realtime corrections to catch up.

`test_gazebo_clock.cpp` injects −2/+2 second realtime corrections in its own
process without changing the operating system clock. The unpatched library
failed with a −1.975 s pacing delta and then a +4.000 s jump. The process-scoped
Gazebo clock override passed the same test. Sustained tracking must still pass
separately; this diagnosis is not evidence of complete V1 acceptance.
