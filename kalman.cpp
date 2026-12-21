//kalman.cpp
#include "kalman.hpp"
#include <algorithm>
#include <cmath>

const double	DT = 0.01;		// time between two packets, s
const double	SIGMA_A = 0.01;		// accelerometer noise, m/s^2
const double	SIGMA_GPS = 1.0;	// GPS noise, m
const double	SIGMA_GYRO = 0.01;	// direction angle noise, rad
const double	DIR_R_SCALE = 10.0;	// trust the direction measurement 10x less (chosen by tests)

const long	LEARN_MIN = 100;

// Predict: move forward one time step with the measured acceleration a.
void	Axis::predict(double a, double var_a)
{
	// state: x = A*x + B*u
	pos = pos + vel * DT + 0.5 * a * DT * DT;
	vel = vel + a * DT;

	// covariance: P = A*P*A^T + Q
	double	p00 = P00;
	double	p01 = P01;
	double	p11 = P11;

	P00 = p00 + 2.0 * DT * p01 + DT * DT * p11 + DT * DT * DT * DT / 4.0 * var_a;
	P01 = p01 + DT * p11 + DT * DT * DT / 2.0 * var_a;
	P11 = p11 + DT * DT * var_a;
}

void	Axis::update_position(double z, double R)
{
	double	y = z - pos;
	double	S = P00 + R;	
	double	K0 = P00 / S;			// gain for position
	double	K1 = P01 / S;			// gain for velocity 

	// correct the state
	pos = pos + K0 * y;
	vel = vel + K1 * y;

	// covariance: P = (I - K*H) * P
	double	p00 = P00;
	double	p01 = P01;
	double	p11 = P11;

	P00 = p00 - K0 * p00;
	P01 = p01 - K0 * p01;
	P11 = p11 - K1 * p01;
}

void	Axis::update_velocity(double z, double R)
{
	double	y = z - vel;			// innovation: measured velocity - expected
	double	S = P11 + R;
	double	K0 = P01 / S;			// gain for position (through the covariance!)
	double	K1 = P11 / S;			// gain for velocity

	pos = pos + K0 * y;
	vel = vel + K1 * y;

	double	p00 = P00;
	double	p01 = P01;
	double	p11 = P11;

	P00 = p00 - K0 * p01;
	P01 = p01 - K0 * p11;
	P11 = p11 - K1 * p11;
}

// Forward direction from roll pitch yaw : zyx convention, z= -sin(pitch)
static Vec3 forward(const Vec3 &dir)
{
	double	pitch = dir.y;
	double	yaw = dir.z;

	return (Vec3{std::cos(pitch) * std::cos(yaw),
	             std::cos(pitch) * std::sin(yaw),
	             -std::sin(pitch)});
}

static double angle_second_diff(double a, double b, double c)
{
	return (std::remainder(a - b, 2.0 * M_PI) - std::remainder(b - c, 2.0 * M_PI));
}

void Kalman::learn_noise(const Packet &pk)
{
	if (pk.has_direction)
	{
		if (dir_hist >= 2)
		{
			double	dp = angle_second_diff(pk.direction.y, last_dir.y, last_dir2.y);
			double	dyaw = angle_second_diff(pk.direction.z, last_dir.z, last_dir2.z);
			gyro_sum += (dp * dp + dyaw * dyaw) / 12.0;
			++gyro_n;
		}
		last_dir2 = last_dir;
		last_dir = pk.direction;
		++dir_hist;
	}
	var_g = SIGMA_GYRO * SIGMA_GYRO;
	if (gyro_n >= LEARN_MIN)
		var_g = std::max(var_g, gyro_sum / gyro_n);
}

bool Kalman::step(const Packet &pk)
{
	learn_noise(pk);
	if (!ready)
	{
		if (!pk.has_true_position || !pk.has_speed || !pk.has_direction)
			return (false);
		double	speed = pk.speed_kmh / 3.6;
		Vec3	f = forward(pk.direction);
		double	var_v0 = speed * speed * var_g;

		x = Axis{pk.true_position.x, speed * f.x, 0.0, 0.0, var_v0};
		y = Axis{pk.true_position.y, speed * f.y, 0.0, 0.0, var_v0};
		z = Axis{pk.true_position.z, speed * f.z, 0.0, 0.0, var_v0};
		ready = true;
	}

	else
	{
		// 1 - predict with the previous packet's acceleration
		x.predict(prev_accel.x, SIGMA_A * SIGMA_A);
		y.predict(prev_accel.y, SIGMA_A * SIGMA_A);
		z.predict(prev_accel.z, SIGMA_A * SIGMA_A);

		// 2 -GPS update every 300th packet
		if (pk.has_gps)
		{
			double	R = SIGMA_GPS * SIGMA_GPS;
			gps_info.prior = Vec3{x.pos, y.pos, z.pos};
			gps_info.prior_var = Vec3{x.P00, y.P00, z.P00};
			x.update_position(pk.gps.x, R);
			y.update_position(pk.gps.y, R);
			z.update_position(pk.gps.z, R);
			gps_info.post = Vec3{x.pos, y.pos, z.pos};
			gps_info.post_var = Vec3{x.P00, y.P00, z.P00};
			gps_info.r = R;
		}

		// 3 - direction update : velocity must point where the nose points
		if (pk.has_direction)
		{
			double	speed = std::sqrt(x.vel * x.vel + y.vel * y.vel + z.vel * z.vel);
			Vec3	f = forward(pk.direction);
			double	R = DIR_R_SCALE * speed * speed * var_g;
			x.update_velocity(speed * f.x, R);
			y.update_velocity(speed * f.y, R);
			z.update_velocity(speed * f.z, R);
		}
	}

	// keep the previous acceleration if this packet has none (do not stop the program)
	if (pk.has_acceleration)
		prev_accel = pk.acceleration;
	return true;
}

Vec3	Kalman::position() const
{
	return (Vec3{x.pos, y.pos, z.pos});
}

Vec3	Kalman::sigma() const
{
	return (Vec3{std::sqrt(x.P00), std::sqrt(y.P00), std::sqrt(z.P00)});
}

const GpsInfo	&Kalman::last_gps() const
{
	return (gps_info);
}

double	Kalman::sigma_gyro() const
{
	return (gyro_n > 0 ? std::sqrt(gyro_sum / gyro_n) : 0.0);
}
