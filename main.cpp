//main.cpp
#include "udp.hpp"
#include "parser.hpp"
#include "kalman.hpp"
#include "viz.hpp"
#include <cmath>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <cstdlib>
#include <optional>
#include <unistd.h>

std::string to_answer(const Vec3 &p)
{
	std::ostringstream out;

	out << std::setprecision(17) << p.x << " " << p.y << " " << p.z;
	return out.str();
}

static void open_browser()
{
#ifdef __APPLE__
	if (std::system("open http://localhost:8080") != 0)
#else
	if (std::system("xdg-open http://localhost:8080 >/dev/null 2>&1 &") != 0)
#endif
		std::cout << "Open http://localhost:8080 in your browser\n";
}

int main(int argc, char **argv)
{
	if (argc > 2 || (argc == 2 && std::string(argv[1]) != "--viz"))
	{
		std::cerr << "Usage: " << argv[0] << " [--viz]\n";
		return (1);
	}
	try
	{
		std::optional<Viz> viz;
		if (argc == 2)
		{
			viz.emplace(8080, "viz.html");
			open_browser();
		}
		Udp udp("127.0.0.1", 4242, 3000);
		PacketBuilder builder;
		std::string msg;
		int answered = 0;
		Kalman kf;

		if (!udp.send("READY")) {
			std::cerr << "Error: could not send READY\n";
			return (1);
		}

		while (udp.receive(msg))
		{
			switch (builder.feed(msg))
			{
				case Event::PacketReady:
				{
					const Packet &pk = builder.packet();
					if (!kf.step(pk))
					{
						std::cerr << "Error: incomplete packet\n";
						return (1);
					}
					Vec3 p = kf.position();
					udp.send(to_answer(p));
					++answered;
					if (viz)
					{
						viz->push(VizPoint{(answered - 1) * 0.01, p, kf.sigma(), pk.has_gps, pk.gps, kf.last_gps()});
						viz->poll();
					}
					if (pk.has_gps)
						std::cout << "t = " << (answered - 1) * 0.01 << " s GPS estimate = (" << p.x << ", " << p.y << ", " << p.z << ")\n";
					break;
				}
				case Event::ServerText:
					std::cout << "[server] " << msg << "\n";
					break;
				case Event::BadMessage:
					std::cerr << "Warning: bad message: " << msg << "\n";
					break;
				case Event::None:
					break;
			}
		}
		std::cout << "No message for 3 s, exiting. Answered " << answered << " packets.\n";
		std::cout << "Measured gyro noise: sigma = " << kf.sigma_gyro() << "\n";
		if (viz)
		{
			viz->finish();
			std::cout << "Visualizer still open at http://localhost:8080 (Ctrl+C to quit)\n";
			while (true)
			{
				viz->poll();
				usleep(20000);
			}
		}
	}
	catch (const std::exception &e)
	{
		std::cerr << "Error: " << e.what() << "\n";
		return (1);
	}
	return (0);
}
