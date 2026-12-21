// udp.cpp
#include "udp.hpp"

void *my_memset(void *b, int c, size_t len)
{
	size_t 	i;
	char	*str;

	i = 0;
	str = (char *)b;

	while (i < len)
	{
		str[i] = c;
		i += 1;
	}
	return (b);
}

Udp::Udp(const std::string &host, int port, int timeout_ms) : fd(-1)
{
	fd = socket(AF_INET, SOCK_DGRAM, 0);
	if (fd < 0){
		throw std::runtime_error("socket func failed...");
	}

	timeval tv;
	tv.tv_sec = timeout_ms / 1000;
	tv.tv_usec = (timeout_ms % 1000) * 1000;
	if (setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) < 0){
		close(fd);
		throw std::runtime_error("setsocket failed");
	}

	my_memset(&server, 0, sizeof(server));
	server.sin_family = AF_INET;
	server.sin_port = htons(static_cast<uint16_t>(port));
	if (inet_pton(AF_INET, host.c_str(), &server.sin_addr) != 1) {
		close(fd);
		throw std::runtime_error("invalid host address..." + host);
	}
}

Udp::~Udp()
{
	if (fd >= 0)
		close(fd);
}

bool Udp::send(const std::string &message)
{
	ssize_t n = sendto(fd, message.data(), message.size(), 0,
	                   reinterpret_cast<const sockaddr *>(&server), sizeof(server));
	return (n == static_cast<ssize_t>(message.size()));
}

bool Udp::receive(std::string &out)
{
	char	buf[65536];
	ssize_t	n;

	n = recvfrom(fd, buf, sizeof(buf), 0, nullptr, nullptr);
	if (n < 0)
		return (false);
	out.assign(buf, static_cast<size_t>(n));
	return (true);
}
