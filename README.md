# kalman-imu-tracker

![1D example](kalman_1d.gif)

A Kalman filter in C++ that tracks a moving vehicle using only noisy sensors.

## The problem

A server sends me data about a vehicle moving in 3D

- its real position and speed, but only once at the start
- acceleration every 0.01 s (noisy)
- direction angles every 0.01 s (noisy)
- GPS every 3 s (noisy)

After every step I send back where I think the vehicle is. If my estimate is more than 5 m off it is not acceptable and the server stops. A run can last 90 minutes, which is 540 000 steps.

If I only use the acceleration the small errors pile up and the position drifts away. If I only use the GPS I am about 1 m off every time and I only get a reading every 3 s. So I need something that mixes both, and that is what a Kalman filter does.

## How the Kalman filter works

The filter keeps two things. A **guess** `x = [position, velocity]` and **how unsure it is** about that guess, `P`. Together they describe a Gaussian where `x` is the center and `P` is the width. Then it repeats two steps, predict and update. I run one filter like this for each axis (X, Y, Z).

### 1. Predict

This part comes straight from school physics. If you move for `dt` seconds with speed `v` and acceleration `a`

```
position = position + v·dt + ½·a·dt²
velocity = velocity + a·dt
```

Written with matrices it becomes

```
x = A·x + B·u        A = [1 dt]    B = [½dt²]    u = acceleration
                         [0  1]        [ dt ]
```

`A` moves the state forward and `B` adds the push from the acceleration. That's all.

The accelerometer is noisy though, so every prediction adds a little error and the uncertainty has to grow too

```
P = A·P·Aᵀ + Q       Q = B·Bᵀ·σ_acc²
```

`A·P·Aᵀ` carries the old uncertainty forward. A velocity error turns into a position error over time, so `P` gets a corner value `P01` that links the two. `Q` is just the accelerometer noise pushed through the same `B`. With a perfect accelerometer `Q` would be 0.

### 2. Update

It is easier to think in 1D first. My guess says the position is around `x` with variance `P`. The GPS says `z` with variance `R`. These are two Gaussians and the best way to mix them is a weighted average

```
K = P / (P + R)            how much I trust the sensor, between 0 and 1
x = x + K·(z − x)          move toward the measurement by K
P = (1 − K)·P              the new Gaussian is narrower than both
```

If I am very unsure (`P` is big) then `K` gets close to 1 and I follow the GPS. If the GPS is very noisy (`R` is big) then `K` gets close to 0 and I keep my own guess.

The full version is the same idea with matrices

```
y = z − H·x          surprise, what I measured minus what I expected
S = H·P·Hᵀ + R       how big I expect the surprise to be
K = P·Hᵀ / S
x = x + K·y
P = (I − K·H)·P
```

`H` picks which part of the state the sensor sees. It is `[1 0]` for the GPS (position) and `[0 1]` for velocity. The part I like the most is that the GPS only measures position, but `K` still has a velocity part because of `P01`. So one GPS reading fixes both the position and the velocity.

`S` is also a free health check. If the filter is honest about its uncertainty, around 95% of the surprises should land inside `±2√S`. Mine gets 96%.

## Experiments

| What I tried | Result |
|---|---|
| GPS and acceleration only | passes, worst error 4.07 m which is close to the 5 m limit |
| Adding the direction as a velocity measurement (the vehicle can only go where its nose points) | worst error drops to 2.68 m |
| Learning the gyro noise from the data | works and helps when the gyro is noisy |
| Learning the accelerometer and GPS noise from the data | fails, real fast motion and model errors look like noise |
| More noise with `-n 3` | short runs pass but 90 min runs can fail |

I also measured the server myself and found two things the subject doesn't say. The noise is about 10× bigger than written, and the 5 m limit is `|dx| + |dy| + |dz|` instead of the normal distance.

In the end **20 out of 20 runs of 90 minutes passed**, with about 0.03 ms per step and 0 leaks.

## Try it yourself

```
make
./imu-sensor-stream-macos -s 42 -d 90 --delta   # terminal 1
./kalman --viz                                  # terminal 2
```

You need the `imu-sensor-stream` server from the original project files. With `--viz` a live panel opens in your browser while the filter runs, and there is nothing to install.

![visualizer](kalman_result.png)

In the panel you can see

- the 3D path (Kalman in red, GPS in blue)
- the uncertainty going up and down
- how surprised the filter is at each GPS reading
- the Gauss curves before and after each update

Press `F` to follow the vehicle and `S` to save a screenshot.

## References

- [kalmanfilter.net](https://www.kalmanfilter.net/), a step by step Kalman filter tutorial with examples
- Cyrill Stachniss, [Kalman Filter and Extended Kalman Filter](https://www.ipb.uni-bonn.de/html/teaching/photo12-2021/2021-pho2-14-ekf.pptx.pdf) (lecture slides)
- Roger Labbe, [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python)
