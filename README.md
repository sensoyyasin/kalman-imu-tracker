# kalman-imu-tracker

![1D example](kalman_1d.gif)

A Kalman filter in C++ that tracks a moving vehicle using only noisy sensors.

## The problem:

A server sends us data about a vehicle moving in 3D:

- its real position and speed, but only once, at the start
- acceleration every 0.01 s (noisy)
- direction angles every 0.01 s (noisy)
- GPS every 3 s (noisy)

After every step we send back where we think the vehicle is. If the estimate is more than 5 m off, it is not acceptable and the server stops. A run lasts up to 90 minutes, so that's 540 000 steps.

If you only use the acceleration, small errors pile up and you drift away. If you only use the GPS, you're about 1 m off every time and you only get a reading every 3 s. A Kalman filter mixes the two.

## How the Kalman filter works

The filter keeps two things: a **guess** `x = [position, velocity]` and **how unsure it is** about that guess, `P`. Both together describe a Gaussian: `x` is the center, `P` is the width. Then it repeats two steps: predict and update. We run one of these for each axis (X, Y, Z).

### 1. Predict: where are we now?

This comes straight from school physics. If you move for `dt` seconds with speed `v` and acceleration `a`:

```
position = position + v·dt + ½·a·dt²
velocity = velocity + a·dt
```

Written with matrices, this is:

```
x = A·x + B·u        A = [1 dt]    B = [½dt²]    u = acceleration
                         [0  1]        [ dt ]
```

`A` moves the state forward and `B` adds the push from the acceleration. That's all.

But the accelerometer is noisy, so every prediction adds a bit of error. We have to grow our uncertainty too:

```
P = A·P·Aᵀ + Q       Q = B·Bᵀ·σ_acc²
```

`A·P·Aᵀ` carries the old uncertainty forward. Position error now also grows from velocity error, which is why `P` gets a corner (`P01`) linking the two. `Q` is the accelerometer noise pushed through the same `B`. If the accelerometer is perfect, `Q = 0`.

### 2. Update: a measurement arrived, who do we trust?

Think of it in 1D first. Our guess says the position is around `x` with variance `P`. The GPS says `z` with variance `R`. Two Gaussians: the best mix of them is a weighted average.

```
K = P / (P + R)            how much we trust the sensor (0 to 1)
x = x + K·(z − x)          move toward the measurement by K
P = (1 − K)·P              the result is always narrower than both
```

- If we are very unsure (`P` big), `K → 1` and we follow the GPS.
- If the GPS is very noisy (`R` big), `K → 0` and we keep our guess.

The general version is exactly the same idea, only with matrices:

```
y = z − H·x          surprise: what we measured − what we expected
S = H·P·Hᵀ + R       how big we expect the surprise to be
K = P·Hᵀ / S
x = x + K·y
P = (I − K·H)·P
```

`H` picks which part of the state the sensor sees: `[1 0]` for GPS (position), `[0 1]` for velocity. The nice part: even when the GPS only measures position, `K` has a velocity part too, thanks to `P01`. So one GPS reading fixes both position **and** velocity.

`S` is also a free health check. If the filter is honest, about 95% of surprises fall inside `±2√S`. Ours gets 96%.

## Experiments

| Try | Result |
|---|---|
| GPS + acceleration only | passes, worst error 4.07 m (close to the 5 m limit) |
| + direction as a velocity measurement (the vehicle can only go where its nose points) | worst error 2.68 m |
| Learn the gyro noise from the data | works, helps when the gyro is noisy |
| Learn the accelerometer / GPS noise from the data | fails: real fast motion and model errors look like noise |
| More noise (`-n 3`) | short runs pass, 90 min runs can fail |

Things we found by measuring the server: the noise is about 10× bigger than the subject says, and the 5 m limit is `|dx| + |dy| + |dz|`, not the normal distance.

Final result: **20/20 runs of 90 minutes passed**, about 0.03 ms per step, 0 leaks.

## Try it yourself

```
make
./imu-sensor-stream-macos -s 42 -d 90 --delta   # terminal 1
./kalman --viz                                  # terminal 2
```

You'll need the `imu-sensor-stream` server from the original project files. Add `--viz` and a live panel opens in your browser while the filter runs, no install needed.

![visualizer](kalman_result.png)

In the panel you can see:

- the 3D path (Kalman in red, GPS in blue)
- the uncertainty going up and down
- how surprised the filter is at each GPS reading
- the Gauss curves before and after each update

Press `F` to follow the vehicle and `S` to save a screenshot.

## References

- [kalmanfilter.net](https://www.kalmanfilter.net/): step by step Kalman filter tutorial with examples
- Cyrill Stachniss, [Kalman Filter and Extended Kalman Filter](https://www.ipb.uni-bonn.de/html/teaching/photo12-2021/2021-pho2-14-ekf.pptx.pdf) (lecture slides) 
- Roger Labbe, [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python)
