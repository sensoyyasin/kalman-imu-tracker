#ifndef PARSER_HPP
# define PARSER_HPP

#include <string>
#include <vector>

struct Vec3
{
	double	x;
	double	y;
	double	z;
};

struct Packet
{
	bool	has_true_position = false;	Vec3	true_position{};
	bool	has_speed = false;			double	speed_kmh = 0.0;
	bool	has_acceleration = false;	Vec3	acceleration{};
	bool	has_direction = false;		Vec3	direction{};
	bool	has_gps = false;			Vec3	gps{};
};

// message -> "[00:00:00.000]ACCELERATION\n0.1\n0.2\n0.3\n"
// into its name ("ACCELERATION") and its numbers ({0.1, 0.2, 0.3}).
// Returns false if the message does not look like that (MSG_START, GOODBYE., garbage...).
bool	parse_message(const std::string &text, std::string &name, std::vector<double> &values);

// Collects the messages of one packet.
enum class Event
{
	None,			// message stored but packet not finished yet
	PacketReady,		// MSG_END received: packet() is complete, answer the server now
	ServerText,		// a text outside a packet (e.g. "GOODBYE.", "Error: ...")
	BadMessage		// a message we could not understand inside a packet
};

class PacketBuilder
{
	public:
		Event			feed(const std::string &message);
		const Packet	&packet() const;

	private:
		bool	inside = false;
		Packet	current{};
};

#endif
