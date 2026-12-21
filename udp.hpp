#ifndef UDP_HPP
# define UDP_HPP

#include <iostream>
#include <string>

// sockaddr_in
#include <netinet/in.h>
#include <arpa/inet.h>   
#include <sys/socket.h>
#include <sys/time.h>    
#include <unistd.h>      
#include <cstring>        
#include <stdexcept>     

// a small udp client that talks to one server
class Udp
{
	public:
		Udp(const std::string &host, int port, int timeout_ms);
		~Udp();

		Udp(const Udp&) = delete;
		Udp &operator = (const Udp&) = delete;

		bool send(const std::string &message);
		bool receive(std::string &out);

	private:
		int fd;
		sockaddr_in server;
};

#endif
