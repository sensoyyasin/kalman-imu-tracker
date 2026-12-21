// parser.cpp
/*
Input :  text   = "[00:00:00.000]ACCELERATION\n0.0015\n0.0011\n-0.0101\n"
Output:
→ name   = "ACCELERATION"
→ values = {0.0015, 0.0011, -0.0101}
*/

#include "parser.hpp"
#include <sstream>

bool	parse_message(const std::string &text, std::string &name, std::vector<double> &values)
{
	values.clear();
	std::size_t newline = text.find("\n");
	std::string header = text.substr(0, newline);

	if (header.empty() || header[0] != '[')
		return false;
	
	std::size_t close = header.find("]");
	if (close == std::string::npos || close + 1 >= header.size())
		return false;

	name = header.substr(close + 1);

	if (newline == std::string::npos)
		return true;

	std::istringstream	numbers(text.substr(newline + 1));
	double v;
	while (numbers >> v)
		values.push_back(v);

	return (numbers.eof());
}

Event	PacketBuilder::feed(const std::string &message)
{
	if (message == "MSG_START") {
		current = Packet{};
		inside = true;
		return (Event::None);
	}

	if (message == "MSG_END"){
		if (!inside)
			return (Event::BadMessage);
		inside = false;
		return (Event::PacketReady);
	}

	if (!inside)
		return (Event::ServerText);

	std::string	name;
	std::vector<double>	values;
	if (!parse_message(message, name, values))
		return (Event::BadMessage);

	if (name == "SPEED")
	{
		if (values.size() != 1)
			return (Event::BadMessage);
		current.speed_kmh = values[0];
		current.has_speed = true;
		return (Event::None);
	}

	Vec3	*target = nullptr;
	bool	*flag = nullptr;
	
	if (name == "TRUE POSITION")
	{
		target = &current.true_position;
		flag = &current.has_true_position;
	}
	else if (name == "ACCELERATION")
	{
		target = &current.acceleration;
		flag = &current.has_acceleration;
	}
	else if (name == "DIRECTION")
	{
		target = &current.direction;
		flag = &current.has_direction;
	}
	else if (name == "POSITION")
	{
		target = &current.gps;
		flag = &current.has_gps;
	}
	else
		return (Event::None);		// unknown message: ignore it

	if (values.size() != 3)
		return (Event::BadMessage);
	*target = Vec3{values[0], values[1], values[2]};
	*flag = true;
	return (Event::None);
}

const Packet	&PacketBuilder::packet() const
{
	return (current);
}
