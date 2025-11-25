CXX=g++
CXXFLAGS=-std=gnu++17 -O2 -pipe -Wall -Wextra -Iinclude
SRC=$(wildcard src/*.cpp)
OBJ=$(SRC:.cpp=.o)
TARGET=net_sim

all: $(TARGET)

$(TARGET): $(SRC)
	$(CXX) $(CXXFLAGS) -o $(TARGET) $(SRC)

clean:
	rm -f $(TARGET) src/*.o
