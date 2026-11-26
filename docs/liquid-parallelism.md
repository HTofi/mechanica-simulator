# Liquid parallelism benchmarks

Measurements were taken on an AMD Ryzen 7 5700U with 8 physical cores and 16 logical CPUs. Each scaling case ran 120 fixed steps (1 simulated second), used three static tank bodies and no dynamic obstacles, and printed its actual particle count. These are single-run physics timings, not GUI frame-rate measurements; machine load and scheduling affect the results.

Commands:

```sh
cargo build --release
./target/release/physics-sandbox --benchmark
./target/release/physics-sandbox --benchmark-liquid-scaling

cargo build --release --features parallel-liquid
./target/release/physics-sandbox --benchmark
./target/release/physics-sandbox --benchmark-liquid-scaling
RAYON_NUM_THREADS=8 ./target/release/physics-sandbox --benchmark
RAYON_NUM_THREADS=8 ./target/release/physics-sandbox --benchmark-liquid-scaling
```

The default build is serial. The `parallel-liquid` feature enables Salva's Rayon support without enabling Rapier parallelism. An unset `RAYON_NUM_THREADS` uses the default 16-thread pool.

## Scaling summary

| Particles | Serial ms/step | Rayon 8 threads ms/step | Rayon 16 threads ms/step |
| ---: | ---: | ---: | ---: |
| 45 | 0.452 | 3.164 | 3.725 |
| 90 | 0.705 | 3.483 | 4.273 |
| 180 | 1.282 | 4.096 | 4.723 |
| 360 | 2.629 | 5.094 | 6.152 |
| 540 | 4.165 | 6.314 | 7.326 |
| 720 | 5.690 | 6.929 | 11.878 |
| 900 | 7.678 | 7.623 | 11.270 |
| 1080 | 9.238 | 8.436 | 12.278 |
| 1440 | 12.537 | 9.848 | 14.249 |
| 1800 | 15.032 | 10.833 | 15.236 |
| 2160 | 17.958 | 16.112 | 16.978 |
| 2880 | 29.779 | 19.607 | 19.354 |
| 4320 | 58.289 | 24.417 | 21.573 |

The approximate crossover was 900 particles with 8 threads and 1800–2160 particles with 16 threads. Built-in liquid scenes remained faster in serial mode, so parallel execution is opt-in.

## Standard benchmarks

### Serial

```text
Stress scene settings: 501 bodies, 600 fixed steps: 64.75 ms total, 0.108 ms/step (5.0 simulated seconds)
Current app defaults: 501 bodies, 600 fixed steps: 427.55 ms total, 0.713 ms/step (5.0 simulated seconds)
Relative cost (current defaults / stress settings): 6.60×
Coupled liquid tank: 5 bodies, 260 particles, 120 fixed steps: 251.67 ms total, 2.097 ms/step (1.0 simulated seconds)
Coupled liquid ground: 1 bodies, 300 particles, 120 fixed steps: 300.93 ms total, 2.508 ms/step (1.0 simulated seconds)
Coupled liquid stress: 15 bodies, 1395 particles, 120 fixed steps: 1403.76 ms total, 11.698 ms/step (1.0 simulated seconds)
```

### Rayon, 8 threads

```text
Stress scene settings: 501 bodies, 600 fixed steps: 68.64 ms total, 0.114 ms/step (5.0 simulated seconds)
Current app defaults: 501 bodies, 600 fixed steps: 457.27 ms total, 0.762 ms/step (5.0 simulated seconds)
Relative cost (current defaults / stress settings): 6.66×
Coupled liquid tank: 5 bodies, 260 particles, 120 fixed steps: 590.81 ms total, 4.923 ms/step (1.0 simulated seconds)
Coupled liquid ground: 1 bodies, 300 particles, 120 fixed steps: 516.84 ms total, 4.307 ms/step (1.0 simulated seconds)
Coupled liquid stress: 15 bodies, 1395 particles, 120 fixed steps: 1684.00 ms total, 14.033 ms/step (1.0 simulated seconds)
```

### Rayon, 16 threads

```text
Stress scene settings: 501 bodies, 600 fixed steps: 67.42 ms total, 0.112 ms/step (5.0 simulated seconds)
Current app defaults: 501 bodies, 600 fixed steps: 448.77 ms total, 0.748 ms/step (5.0 simulated seconds)
Relative cost (current defaults / stress settings): 6.66×
Coupled liquid tank: 5 bodies, 260 particles, 120 fixed steps: 719.66 ms total, 5.997 ms/step (1.0 simulated seconds)
Coupled liquid ground: 1 bodies, 300 particles, 120 fixed steps: 864.64 ms total, 7.205 ms/step (1.0 simulated seconds)
Coupled liquid stress: 15 bodies, 1395 particles, 120 fixed steps: 2531.34 ms total, 21.094 ms/step (1.0 simulated seconds)
```

## Full scaling output

### Serial

```text
Liquid scaling: 3 bodies, 45 particles, 120 fixed steps: 54.21 ms total, 0.452 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 90 particles, 120 fixed steps: 84.56 ms total, 0.705 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 180 particles, 120 fixed steps: 153.80 ms total, 1.282 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 360 particles, 120 fixed steps: 315.47 ms total, 2.629 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 540 particles, 120 fixed steps: 499.75 ms total, 4.165 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 720 particles, 120 fixed steps: 682.84 ms total, 5.690 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 900 particles, 120 fixed steps: 921.34 ms total, 7.678 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1080 particles, 120 fixed steps: 1108.58 ms total, 9.238 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1440 particles, 120 fixed steps: 1504.48 ms total, 12.537 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1800 particles, 120 fixed steps: 1803.86 ms total, 15.032 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 2160 particles, 120 fixed steps: 2154.95 ms total, 17.958 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 2880 particles, 120 fixed steps: 3573.47 ms total, 29.779 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 4320 particles, 120 fixed steps: 6994.69 ms total, 58.289 ms/step (1.0 simulated seconds)
```

### Rayon, 8 threads

```text
Liquid scaling: 3 bodies, 45 particles, 120 fixed steps: 379.72 ms total, 3.164 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 90 particles, 120 fixed steps: 417.96 ms total, 3.483 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 180 particles, 120 fixed steps: 491.49 ms total, 4.096 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 360 particles, 120 fixed steps: 611.32 ms total, 5.094 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 540 particles, 120 fixed steps: 757.70 ms total, 6.314 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 720 particles, 120 fixed steps: 831.43 ms total, 6.929 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 900 particles, 120 fixed steps: 914.80 ms total, 7.623 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1080 particles, 120 fixed steps: 1012.31 ms total, 8.436 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1440 particles, 120 fixed steps: 1181.74 ms total, 9.848 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1800 particles, 120 fixed steps: 1299.91 ms total, 10.833 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 2160 particles, 120 fixed steps: 1933.44 ms total, 16.112 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 2880 particles, 120 fixed steps: 2352.84 ms total, 19.607 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 4320 particles, 120 fixed steps: 2930.03 ms total, 24.417 ms/step (1.0 simulated seconds)
```

### Rayon, 16 threads

```text
Liquid scaling: 3 bodies, 45 particles, 120 fixed steps: 447.02 ms total, 3.725 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 90 particles, 120 fixed steps: 512.75 ms total, 4.273 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 180 particles, 120 fixed steps: 566.79 ms total, 4.723 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 360 particles, 120 fixed steps: 738.23 ms total, 6.152 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 540 particles, 120 fixed steps: 879.09 ms total, 7.326 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 720 particles, 120 fixed steps: 1425.33 ms total, 11.878 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 900 particles, 120 fixed steps: 1352.40 ms total, 11.270 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1080 particles, 120 fixed steps: 1473.35 ms total, 12.278 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1440 particles, 120 fixed steps: 1709.88 ms total, 14.249 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1800 particles, 120 fixed steps: 1828.34 ms total, 15.236 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 2160 particles, 120 fixed steps: 2037.42 ms total, 16.978 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 2880 particles, 120 fixed steps: 2322.45 ms total, 19.354 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 4320 particles, 120 fixed steps: 2588.75 ms total, 21.573 ms/step (1.0 simulated seconds)
```
