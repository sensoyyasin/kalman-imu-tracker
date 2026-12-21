NAME	= kalman
CXX		= g++
FLAGS	= -Wall -Wextra -Werror -std=c++17 -O2

SRCS	= main.cpp udp.cpp parser.cpp kalman.cpp viz.cpp
OBJS	= $(SRCS:.cpp=.o)
HDRS	= udp.hpp parser.hpp kalman.hpp viz.hpp

all: $(NAME)

$(NAME): $(OBJS)
	$(CXX) $(FLAGS) $(OBJS) -o $(NAME)

%.o: %.cpp $(HDRS)
	$(CXX) $(FLAGS) -c $< -o $@

clean:
	rm -f $(OBJS)

fclean: clean
	rm -f $(NAME)

re: fclean all

.PHONY: all clean fclean re
