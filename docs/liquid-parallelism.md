# Liquid parallelism benchmarks

Measurements were taken on an AMD Ryzen 7 5700U with 8 physical cores and 16 logical CPUs. Each scaling case ran 120 fixed steps (1 simulated second), used three static tank bodies and no dynamic obstacles, and printed its actual particle count. These are single-run physics timings, not GUI frame-rate measurements; machine load and scheduling affect the results.

Commands:

Current adaptive and serial comparison:

```sh
cargo build --release
./target/release/physics-sandbox --benchmark
./target/release/physics-sandbox --benchmark-liquid-scaling

cargo build --release --no-default-features
./target/release/physics-sandbox --benchmark
./target/release/physics-sandbox --benchmark-liquid-scaling
```

The default `parallel-liquid` feature enables Salva's Rayon support without enabling Rapier parallelism. Current adaptive execution uses one worker below 900 particles and the Settings-owned worker count (default 4) at or above 900. The persisted setting includes a physical-core hint. `--no-default-features` provides fully serial execution.

The fixed-pool results below were recorded before adaptive switching was introduced. `RAYON_NUM_THREADS` controlled the historical fixed pools; the current worker count is controlled through Settings.

## DFSPH batching and attraction reduction

The optimized version combines DFSPH density and alpha calculations in one particle pass and accumulates attraction reactions in Rayon task-local maps before reduction. Compare it with the baseline using:

```sh
./target/release/physics-sandbox --benchmark
./target/release/physics-sandbox --benchmark-liquid-scaling
./target/release/physics-sandbox --benchmark-attraction
```

The attraction workload uses 2025 particles and either one or four static sources. Values below are medians of three runs of the complete scaling and attraction benchmarks.

| Particles | Baseline ms/step | Optimized ms/step | Baseline / optimized |
| ---: | ---: | ---: | ---: |
| 45 | 0.563 | 0.576 | 0.977× |
| 90 | 0.825 | 0.812 | 1.016× |
| 180 | 1.504 | 1.450 | 1.037× |
| 360 | 2.967 | 2.877 | 1.031× |
| 540 | 4.734 | 4.647 | 1.019× |
| 720 | 6.631 | 6.406 | 1.035× |
| 900 | 6.049 | 5.859 | 1.032× |
| 1080 | 6.896 | 6.593 | 1.046× |
| 1440 | 8.454 | 8.359 | 1.011× |
| 1800 | 9.892 | 10.832 | 0.913× |
| 2160 | 11.675 | 12.126 | 0.963× |
| 2880 | 15.209 | 16.291 | 0.934× |
| 4320 | 23.082 | 23.456 | 0.984× |

| Attraction sources | Baseline ms/step | Optimized ms/step | Baseline / optimized |
| ---: | ---: | ---: | ---: |
| 1 | 11.774 | 11.556 | 1.019× |
| 4 | 12.353 | 11.735 | 1.053× |

Small and medium scenes gained about 1–4%, while large-scene scaling showed no clear improvement beyond timing noise. The separate liquid-stress standard benchmark changed from 9.326 to 9.192 ms/step in the single comparison run.

## Scaling summary

| Particles | Adaptive 4 workers ms/step | Serial ms/step | Rayon 2 threads ms/step | Rayon 4 threads ms/step | Rayon 6 threads ms/step | Rayon 8 threads ms/step | Rayon 16 threads ms/step |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 45 | 0.620 | 0.452 | 2.668 | 2.921 | 2.956 | 3.164 | 3.725 |
| 90 | 0.832 | 0.705 | 2.948 | 3.226 | 3.321 | 3.483 | 4.273 |
| 180 | 1.441 | 1.282 | 3.507 | 3.733 | 3.827 | 4.096 | 4.723 |
| 360 | 2.872 | 2.629 | 5.009 | 4.611 | 4.698 | 5.094 | 6.152 |
| 540 | 5.270 | 4.165 | 6.445 | 5.615 | 5.616 | 6.314 | 7.326 |
| 720 | 6.761 | 5.690 | 7.790 | 6.546 | 6.287 | 6.929 | 11.878 |
| 900 | 6.332 | 7.678 | 9.296 | 7.356 | 7.057 | 7.623 | 11.270 |
| 1080 | 8.107 | 9.238 | 11.002 | 8.406 | 7.866 | 8.436 | 12.278 |
| 1440 | 10.091 | 12.537 | 13.809 | 9.900 | 9.016 | 9.848 | 14.249 |
| 1800 | 11.738 | 15.032 | 16.275 | 11.848 | 10.525 | 10.833 | 15.236 |
| 2160 | 13.393 | 17.958 | 19.036 | 13.773 | 12.148 | 16.112 | 16.978 |
| 2880 | 17.016 | 29.779 | 25.276 | 16.913 | 14.695 | 19.607 | 19.354 |
| 4320 | 25.971 | 58.289 | 40.308 | 25.392 | 21.203 | 24.417 | 21.573 |

Historical fixed-pool crossover was between 2160 and 2880 particles with 2 threads, between 720 and 900 with 4, 6, or 8 threads, and 1800–2160 with 16 threads. Current adaptive execution switches at 900. Small adaptive scenes retain one-worker dispatch overhead, while large adaptive scenes perform similarly to the fixed four-worker pool.

## Standard benchmarks

### Adaptive, 4 workers

```text
Stress scene settings: 501 bodies, 600 fixed steps: 66.43 ms total, 0.111 ms/step (5.0 simulated seconds)
Current app defaults: 501 bodies, 600 fixed steps: 445.46 ms total, 0.742 ms/step (5.0 simulated seconds)
Relative cost (current defaults / stress settings): 6.71×
Coupled liquid tank: 5 bodies, 260 particles, 120 fixed steps: 287.20 ms total, 2.393 ms/step (1.0 simulated seconds)
Coupled liquid ground: 1 bodies, 300 particles, 120 fixed steps: 341.24 ms total, 2.844 ms/step (1.0 simulated seconds)
Coupled liquid stress: 15 bodies, 1395 particles, 120 fixed steps: 1119.18 ms total, 9.326 ms/step (1.0 simulated seconds)
```

### Serial

```text
Stress scene settings: 501 bodies, 600 fixed steps: 64.75 ms total, 0.108 ms/step (5.0 simulated seconds)
Current app defaults: 501 bodies, 600 fixed steps: 427.55 ms total, 0.713 ms/step (5.0 simulated seconds)
Relative cost (current defaults / stress settings): 6.60×
Coupled liquid tank: 5 bodies, 260 particles, 120 fixed steps: 251.67 ms total, 2.097 ms/step (1.0 simulated seconds)
Coupled liquid ground: 1 bodies, 300 particles, 120 fixed steps: 300.93 ms total, 2.508 ms/step (1.0 simulated seconds)
Coupled liquid stress: 15 bodies, 1395 particles, 120 fixed steps: 1403.76 ms total, 11.698 ms/step (1.0 simulated seconds)
```

### Rayon, 2 threads

```text
Stress scene settings: 501 bodies, 600 fixed steps: 64.85 ms total, 0.108 ms/step (5.0 simulated seconds)
Current app defaults: 501 bodies, 600 fixed steps: 436.51 ms total, 0.728 ms/step (5.0 simulated seconds)
Relative cost (current defaults / stress settings): 6.73×
Coupled liquid tank: 5 bodies, 260 particles, 120 fixed steps: 436.10 ms total, 3.634 ms/step (1.0 simulated seconds)
Coupled liquid ground: 1 bodies, 300 particles, 120 fixed steps: 407.03 ms total, 3.392 ms/step (1.0 simulated seconds)
Coupled liquid stress: 15 bodies, 1395 particles, 120 fixed steps: 1840.30 ms total, 15.336 ms/step (1.0 simulated seconds)
```

### Rayon, 4 threads

```text
Stress scene settings: 501 bodies, 600 fixed steps: 66.11 ms total, 0.110 ms/step (5.0 simulated seconds)
Current app defaults: 501 bodies, 600 fixed steps: 426.54 ms total, 0.711 ms/step (5.0 simulated seconds)
Relative cost (current defaults / stress settings): 6.45×
Coupled liquid tank: 5 bodies, 260 particles, 120 fixed steps: 529.77 ms total, 4.415 ms/step (1.0 simulated seconds)
Coupled liquid ground: 1 bodies, 300 particles, 120 fixed steps: 493.89 ms total, 4.116 ms/step (1.0 simulated seconds)
Coupled liquid stress: 15 bodies, 1395 particles, 120 fixed steps: 1466.73 ms total, 12.223 ms/step (1.0 simulated seconds)
```

### Rayon, 6 threads

```text
Stress scene settings: 501 bodies, 600 fixed steps: 71.13 ms total, 0.119 ms/step (5.0 simulated seconds)
Current app defaults: 501 bodies, 600 fixed steps: 449.17 ms total, 0.749 ms/step (5.0 simulated seconds)
Relative cost (current defaults / stress settings): 6.31×
Coupled liquid tank: 5 bodies, 260 particles, 120 fixed steps: 547.12 ms total, 4.559 ms/step (1.0 simulated seconds)
Coupled liquid ground: 1 bodies, 300 particles, 120 fixed steps: 476.46 ms total, 3.970 ms/step (1.0 simulated seconds)
Coupled liquid stress: 15 bodies, 1395 particles, 120 fixed steps: 1348.73 ms total, 11.239 ms/step (1.0 simulated seconds)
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

### Adaptive, 4 workers

```text
Liquid scaling: 3 bodies, 45 particles, 120 fixed steps: 74.43 ms total, 0.620 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 90 particles, 120 fixed steps: 99.83 ms total, 0.832 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 180 particles, 120 fixed steps: 172.98 ms total, 1.441 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 360 particles, 120 fixed steps: 344.61 ms total, 2.872 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 540 particles, 120 fixed steps: 632.37 ms total, 5.270 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 720 particles, 120 fixed steps: 811.35 ms total, 6.761 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 900 particles, 120 fixed steps: 759.83 ms total, 6.332 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1080 particles, 120 fixed steps: 972.88 ms total, 8.107 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1440 particles, 120 fixed steps: 1210.95 ms total, 10.091 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1800 particles, 120 fixed steps: 1408.61 ms total, 11.738 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 2160 particles, 120 fixed steps: 1607.16 ms total, 13.393 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 2880 particles, 120 fixed steps: 2041.92 ms total, 17.016 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 4320 particles, 120 fixed steps: 3116.50 ms total, 25.971 ms/step (1.0 simulated seconds)
```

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

### Rayon, 2 threads

```text
Liquid scaling: 3 bodies, 45 particles, 120 fixed steps: 320.15 ms total, 2.668 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 90 particles, 120 fixed steps: 353.71 ms total, 2.948 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 180 particles, 120 fixed steps: 420.79 ms total, 3.507 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 360 particles, 120 fixed steps: 601.05 ms total, 5.009 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 540 particles, 120 fixed steps: 773.35 ms total, 6.445 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 720 particles, 120 fixed steps: 934.77 ms total, 7.790 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 900 particles, 120 fixed steps: 1115.49 ms total, 9.296 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1080 particles, 120 fixed steps: 1320.21 ms total, 11.002 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1440 particles, 120 fixed steps: 1657.07 ms total, 13.809 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1800 particles, 120 fixed steps: 1953.02 ms total, 16.275 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 2160 particles, 120 fixed steps: 2284.31 ms total, 19.036 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 2880 particles, 120 fixed steps: 3033.10 ms total, 25.276 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 4320 particles, 120 fixed steps: 4836.91 ms total, 40.308 ms/step (1.0 simulated seconds)
```

### Rayon, 4 threads

```text
Liquid scaling: 3 bodies, 45 particles, 120 fixed steps: 350.52 ms total, 2.921 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 90 particles, 120 fixed steps: 387.11 ms total, 3.226 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 180 particles, 120 fixed steps: 447.99 ms total, 3.733 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 360 particles, 120 fixed steps: 553.31 ms total, 4.611 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 540 particles, 120 fixed steps: 673.85 ms total, 5.615 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 720 particles, 120 fixed steps: 785.52 ms total, 6.546 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 900 particles, 120 fixed steps: 882.69 ms total, 7.356 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1080 particles, 120 fixed steps: 1008.67 ms total, 8.406 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1440 particles, 120 fixed steps: 1187.97 ms total, 9.900 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1800 particles, 120 fixed steps: 1421.74 ms total, 11.848 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 2160 particles, 120 fixed steps: 1652.77 ms total, 13.773 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 2880 particles, 120 fixed steps: 2029.52 ms total, 16.913 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 4320 particles, 120 fixed steps: 3047.06 ms total, 25.392 ms/step (1.0 simulated seconds)
```

### Rayon, 6 threads

```text
Liquid scaling: 3 bodies, 45 particles, 120 fixed steps: 354.78 ms total, 2.956 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 90 particles, 120 fixed steps: 398.53 ms total, 3.321 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 180 particles, 120 fixed steps: 459.27 ms total, 3.827 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 360 particles, 120 fixed steps: 563.80 ms total, 4.698 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 540 particles, 120 fixed steps: 673.91 ms total, 5.616 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 720 particles, 120 fixed steps: 754.49 ms total, 6.287 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 900 particles, 120 fixed steps: 846.86 ms total, 7.057 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1080 particles, 120 fixed steps: 943.88 ms total, 7.866 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1440 particles, 120 fixed steps: 1081.87 ms total, 9.016 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 1800 particles, 120 fixed steps: 1262.99 ms total, 10.525 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 2160 particles, 120 fixed steps: 1457.73 ms total, 12.148 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 2880 particles, 120 fixed steps: 1763.43 ms total, 14.695 ms/step (1.0 simulated seconds)
Liquid scaling: 3 bodies, 4320 particles, 120 fixed steps: 2544.37 ms total, 21.203 ms/step (1.0 simulated seconds)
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
