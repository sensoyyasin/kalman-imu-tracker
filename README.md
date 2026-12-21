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

It keeps two things: a **guess** (`x` = position and velocity) and **how unsure it is** about that guess (`P`). Then it repeats two steps:

**Predict** (every step): move the guess forward using the acceleration. We get a bit more unsure.
```
x = A·x + B·u
P = A·P·Aᵀ + Q
```

**Update** (when a measurement comes): look at how far off we were, and move toward the measurement.
```
y = z − H·x        surprise
S = H·P·Hᵀ + R
K = P·Hᵀ / S       trust: 0 = keep our guess, 1 = follow the sensor
x = x + K·y
P = (I − K·H)·P    we're more sure now
```

`Q` is how noisy the accelerometer is, `R` is how noisy the measurement is, and `K` decides who we trust more.

## What we did

- One small filter per axis (X, Y, Z), each with the state `[position, velocity]`.
- GPS update every 3 s.
- **Direction trick:** the vehicle only moves forward, so its velocity has to point where its nose points. Using that as an extra measurement took our worst error from 4.07 m down to 2.68 m.
- We measured the server ourselves: the noise is about 10× bigger than the subject says, and the 5 m limit is `|dx| + |dy| + |dz|`.
- The filter measures the gyro noise by itself. We tried the same thing for the accelerometer and the GPS, but it made things worse, so those stay fixed.

**Results:** 20/20 runs of 90 minutes passed (worst error 2.68 m), about 0.03 ms per step, 0 leaks. With more noise (`-n 3`), short runs pass but long ones can fail.

## Run it

```
make
./imu-sensor-stream-macos -s 42 -d 90 --delta   # terminal 1
./kalman --viz                                  # terminal 2
```

You need the `imu-sensor-stream` server from the original project files. `--viz` opens a live panel in your browser. Nothing to install.

![visualizer](kalman_result.png)

In the panel you can see:

- the 3D path (Kalman in red, GPS in blue)
- the uncertainty going up and down
- how surprised the filter is at each GPS reading
- the Gauss curves before and after each update

Press `F` to follow the vehicle and `S` to save a screenshot.

## References

- [kalmanfilter.net](https://www.kalmanfilter.net/): step by step Kalman filter tutorial with examples
- Cyrill Stachniss, [Kalman Filter and Extended Kalman Filter](https://www.ipb.uni-bonn.de/html/teaching/photo12-2021/2021-pho2-14-ekf.pptx.pdf) (lecture slides) and [5 Minutes with Cyrill](https://www.ipb.uni-bonn.de/5min/) (short videos)
- Roger Labbe, [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python)
- Greg Welch and Gary Bishop, [An Introduction to the Kalman Filter](https://www.cs.unc.edu/~welch/media/pdf/kalman_intro.pdf)
