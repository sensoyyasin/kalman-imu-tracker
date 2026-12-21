#ifndef KALMAN_HPP
# define KALMAN_HPP

#include "parser.hpp" // Vec3, Packet...

struct Axis
{
	double pos = 0.0;
	double vel = 0.0;
	double P00 = 0.0;
	double P01 = 0.0;
	double P11 = 0.0;

	void	predict(double a, double var_a);
	void	update_position(double z, double R);
	void	update_velocity(double z, double R);

};

struct GpsInfo
{
	Vec3	prior{};
	Vec3	prior_var{};
	Vec3	post{};
	Vec3	post_var{};
	double	r = 1.0;
};

class Kalman
{
	public:
		bool step(const Packet &pk);
		Vec3 position() const;
		Vec3 sigma() const;
		const GpsInfo &last_gps() const;
		double sigma_gyro() const;

	private:
		bool ready = false;
		Axis x,y,z;
		Vec3 prev_accel{};
		GpsInfo gps_info{};
		double gyro_sum = 0.0;
		long gyro_n = 0;
		Vec3 last_dir{};
		Vec3 last_dir2{};
		int dir_hist = 0;
		double var_g = 0.0;
		void learn_noise(const Packet &pk);
};

#endif
