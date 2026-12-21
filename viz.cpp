#include "viz.hpp"
#include <algorithm>
#include <arpa/inet.h>
#include <csignal>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <netinet/in.h>
#include <sstream>
#include <stdexcept>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

static const long	KEEP_EVERY = 10;
static const size_t	MAX_SEND = 20000;
static const size_t	MAX_BODY = 50 * 1024 * 1024;
static const char	*RESULT_FILE = "kalman_result.png";

static bool read_request(int client, std::string &request)
{
	char	buf[65536];
	size_t	header_end = std::string::npos;

	while (header_end == std::string::npos)
	{
		ssize_t n = recv(client, buf, sizeof(buf), 0);
		if (n <= 0 || request.size() > 65536)
			return (false);
		request.append(buf, n);
		header_end = request.find("\r\n\r\n");
	}
	size_t length = 0;
	size_t pos = request.find("Content-Length:");
	if (pos != std::string::npos && pos < header_end)
		length = std::strtoul(request.c_str() + pos + 15, nullptr, 10);
	if (length > MAX_BODY)
		return (false);
	while (request.size() < header_end + 4 + length)
	{
		ssize_t n = recv(client, buf, sizeof(buf), 0);
		if (n <= 0)
			return (false);
		request.append(buf, n);
	}
	return (true);
}

static void send_all(int client, const std::string &data)
{
	size_t sent = 0;

	while (sent < data.size())
	{
		ssize_t n = send(client, data.data() + sent, data.size() - sent, 0);
		if (n <= 0)
			return ;
		sent += n;
	}
}

static void put(std::ostringstream &out, const Vec3 &v)
{
	out << "," << v.x << "," << v.y << "," << v.z;
}

Viz::Viz(int port, const std::string &html_path) : fd(-1)
{
	std::ifstream file(html_path);
	if (!file)
		throw std::runtime_error("cannot open " + html_path);
	std::ostringstream content;
	content << file.rdbuf();
	page = content.str();

	std::signal(SIGPIPE, SIG_IGN);
	fd = socket(AF_INET, SOCK_STREAM, 0);
	if (fd < 0)
		throw std::runtime_error("viz socket failed");

	int yes = 1;
	setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

	sockaddr_in addr{};
	addr.sin_family = AF_INET;
	addr.sin_port = htons(port);
	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	if (bind(fd, (sockaddr *)&addr, sizeof(addr)) < 0 || listen(fd, 8) < 0)
	{
		close(fd);
		throw std::runtime_error("cannot open port " + std::to_string(port));
	}
	fcntl(fd, F_SETFL, O_NONBLOCK);
}

Viz::~Viz()
{
	if (fd >= 0)
		close(fd);
}

void Viz::push(const VizPoint &p)
{
	if (step % KEEP_EVERY == 0 || p.has_gps)
		points.push_back(p);
	++step;
}

void Viz::finish()
{
	done = true;
}

void Viz::poll()
{
	int client = accept(fd, nullptr, nullptr);
	if (client < 0)
		return ;
	fcntl(client, F_SETFL, 0);
	timeval tv{0, 100000};
	setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
	setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
	std::string request;
	if (read_request(client, request))
		answer(client, request);
	close(client);
}

void Viz::answer(int client, const std::string &request) const
{
	std::string status = "200 OK";
	std::string type = "text/html; charset=utf-8";
	std::string body;

	if (request.compare(0, 6, "GET / ") == 0)
		body = page;
	else if (request.compare(0, 16, "GET /state?from=") == 0)
	{
		type = "application/json";
		body = state_json(std::strtoul(request.c_str() + 16, nullptr, 10));
	}
	else if (request.compare(0, 11, "POST /save ") == 0)
	{
		std::ofstream out(RESULT_FILE, std::ios::binary);
		out << request.substr(request.find("\r\n\r\n") + 4);
		type = "text/plain";
		body = out ? "saved" : "error";
		std::cout << (out ? "Saved " : "Could not save ") << RESULT_FILE << "\n";
	}
	else
	{
		status = "404 Not Found";
		type = "text/plain";
		body = "not found";
	}

	std::ostringstream head;
	head << "HTTP/1.1 " << status << "\r\n"
		<< "Content-Type: " << type << "\r\n"
		<< "Content-Length: " << body.size() << "\r\n"
		<< "Cache-Control: no-store\r\n"
		<< "Connection: close\r\n\r\n";
	send_all(client, head.str() + body);
}

std::string Viz::state_json(size_t from) const
{
	std::ostringstream out;
	size_t start = std::min(from, points.size());
	size_t end = std::min(points.size(), start + MAX_SEND);

	out << std::fixed << std::setprecision(3);
	out << "{\"done\":" << (done ? "true" : "false") << ",\"points\":[";
	for (size_t i = start; i < end; ++i)
	{
		const VizPoint &p = points[i];
		if (i != start)
			out << ",";
		out << "[" << p.t;
		put(out, p.est);
		out << std::setprecision(5);
		put(out, p.sigma);
		if (p.has_gps)
		{
			out << std::setprecision(3);
			put(out, p.gps);
			put(out, p.info.prior);
			put(out, p.info.post);
			out << std::setprecision(6);
			put(out, p.info.prior_var);
			put(out, p.info.post_var);
			out << "," << p.info.r;
		}
		out << std::setprecision(3) << "]";
	}
	out << "]}";
	return (out.str());
}
