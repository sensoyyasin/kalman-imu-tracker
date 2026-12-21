#ifndef VIZ_HPP
# define VIZ_HPP

#include "kalman.hpp"
#include <cstddef>
#include <string>
#include <vector>

struct VizPoint
{
	double	t;
	Vec3	est;
	Vec3	sigma;
	bool	has_gps;
	Vec3	gps;
	GpsInfo	info;
};

class Viz
{
	public:
		Viz(int port, const std::string &html_path);
		~Viz();
		Viz(const Viz &) = delete;
		Viz &operator=(const Viz &) = delete;

		void	push(const VizPoint &p);
		void	poll();
		void	finish();

	private:
		int						fd;
		std::string				page;
		std::vector<VizPoint>	points;
		long					step = 0;
		bool					done = false;

		void		answer(int client, const std::string &request) const;
		std::string	state_json(size_t from) const;
};

#endif
