# kalman-imu-tracker

A Kalman filter in C++ that follows a moving vehicle using only noisy sensors: accelerometer, direction angles and GPS.

![visualizer](kalman_result.png)

## The problem

We are the IMU of a vehicle that moves in 3D. A program called `imu-sensor-stream` sends us data over UDP:

- the real position and speed, but **only once**, at the start
- acceleration (X, Y, Z) every 0.01 s, noisy
- direction (roll, pitch, yaw) every 0.01 s, noisy
- GPS position every 3 s, noisy

After every step we have to send back where we think the vehicle is (`"X Y Z"`). If we are more than 5 m wrong, or we take more than 1 s to answer, the server stops. One run can be 90 minutes long, which is 540 000 steps.

So why not just use the sensors directly?

- **Acceleration only:** you integrate it twice to get position. The small noise adds up and the position drifts away after a few minutes.
- **GPS only:** it is about 1 m wrong every time, and it only comes every 3 s.

The Kalman filter mixes both. It uses the acceleration to guess the next position, and the GPS to fix the guess. Each source is trusted as much as it deserves.

## Kalman filter in one picture

![1D example](kalman_1d.gif)

Blue is what the sensor gives us. Green is the truth, which we never see. Red is the Kalman filter. It does not jump to every noisy point, and it stays close to the truth.

The key idea: the filter does not only keep a guess, it also keeps **how sure it is about that guess**. Both are stored as a Gaussian (a mean and a variance).

## The variables

We run one small filter per axis (X, Y and Z), and each one uses the same variables:

| Variable | What it is |
|---|---|
| `x` | the state: `[position, velocity]` |
| `P` | covariance, 2×2: how unsure we are about `x`. `P01` links position and velocity, which is how GPS can also fix the velocity |
| `A` | how the state moves in one step: `pos += vel·dt`, `vel` stays the same |
| `B`, `u` | how the acceleration `u` pushes the state: `[dt²/2, dt]` |
| `Q` | process noise: how much we lose trust in each step, because the accelerometer is noisy |
| `z` | a measurement (GPS position, or velocity from the direction) |
| `H` | which part of the state `z` measures: `[1, 0]` for position, `[0, 1]` for velocity |
| `R` | measurement noise: how much we trust `z` |
| `y` | innovation, the "surprise": `z − H·x` |
| `S` | how big we expect the surprise to be: `H·P·Hᵀ + R` |
| `K` | Kalman gain, between 0 and 1: how much we move toward the measurement |

## The steps

A Kalman filter is just two steps that repeat forever:

**1. Predict** (every 0.01 s)
```
x = A·x + B·u          move forward using the acceleration
P = A·P·Aᵀ + Q         we are a bit less sure now
```

**2. Update** (only when a measurement arrives)
```
y = z − H·x            how surprised are we?
S = H·P·Hᵀ + R
K = P·Hᵀ / S           who do we trust more, us or the sensor?
x = x + K·y            move toward the measurement
P = (I − K·H)·P        we are more sure now
```

If `P` is big compared to `R`, then `K` is close to 1 and we follow the sensor. If `P` is small, `K` is close to 0 and we keep our own guess.

In our program, one server step goes like this:

1. **Predict** with the acceleration from the previous step.
2. **GPS update**, every 300 steps (3 s): `H = [1, 0]`, `R = σ_gps²`.
3. **Direction update**, every step. The vehicle only moves forward, so the velocity has to point where the nose points. We turn the angles into a velocity measurement `|v| · forward(pitch, yaw)` with `H = [0, 1]`. We trust it 10 times less than the raw angle noise says; we found this value by testing.

## What we found out

The subject doesn't tell everything, so we measured the server ourselves:

- **Protocol:** send `READY`. Each step comes as `MSG_START`, then one datagram per sensor, then `MSG_END`.
- **Noise:** the accelerometer and GPS noise is about 10× bigger than the subject says. We measured σ_acc ≈ 0.01, σ_gps ≈ 1.0 and σ_gyro ≈ 0.01.
- **Error rule:** the 5 m limit is `|dx| + |dy| + |dz|`, not the normal 3D distance.
- **Direction update:** adding it brought the worst error from 4.07 m down to 2.68 m.
- **Learning the noise:** the filter measures the gyro noise by itself, using the second difference of the angles (`a[k] − 2a[k−1] + a[k−2]`), which removes the real smooth motion. If the gyro is noisier than expected, it trusts the direction less. We tried the same idea for the accelerometer and the GPS, but it doesn't work on this server: the acceleration has real fast changes that look like noise, and the GPS surprise also contains the model's own error. In both cases the filter trusted the wrong thing and failed, so these stay fixed.
- **`-n` (noise):** it makes the accelerometer and/or GPS noisier, but not the gyro.

## Results

| Test | Result |
|---|---|
| 20 runs of 90 min, random seeds | 20 / 20 passed, worst error 2.68 m (limit 5 m) |
| Time per step | ~0.03 ms |
| Memory | 0 leaks |
| More noise (`-n 3`) | passes 10 min runs, but can fail in 90 min runs |
| Server stops / bad messages / no server | exits cleanly |

## Build and run

The server `imu-sensor-stream` is not in this repo. It comes with the 42 project files; put it next to the Makefile.

```
make
./imu-sensor-stream-macos -s 42 -d 90 --delta   # terminal 1
./kalman                                        # terminal 2
```

Compiled with `-Wall -Wextra -Werror`. On Linux you can add `-static` to `FLAGS`; macOS doesn't support static builds.

## Visualizer

```
./kalman --viz
```

This opens `http://localhost:8080` while the filter runs. You don't need to install anything, because the program serves the page itself.

- **3D trajectory:** Kalman in red, GPS in blue. Drag to rotate, scroll to zoom. Press `F` to follow the vehicle and see its ±2σ uncertainty.
- **HUD:** time, position, speed, σ, time until the next GPS.
- **Position over time** for X, Y or Z.
- **σ per axis:** a sawtooth. It grows between GPS readings and drops when one arrives.
- **GPS surprise** `y` with its expected ±2√S band. About 95% of the points should be inside; we get 96%.
- **Gauss curves** at the last GPS: the belief before the update, the GPS, and the belief after.

When the run ends, the page saves everything as `kalman_result.png`. Press `S` to save at any time.

## Files

| File | What it does |
|---|---|
| `udp.*` | UDP client |
| `parser.*` | turns server messages into a `Packet` |
| `kalman.*` | the filter (predict, GPS update, direction update) |
| `viz.*`, `viz.html` | small HTTP server and the browser page |
| `main.cpp` | main loop |
