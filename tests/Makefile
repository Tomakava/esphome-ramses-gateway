# Host tests for the ESP-independent parts of ramses_gateway.
#   make -C tests            build and run with g++
#   make -C tests CXX=clang++
# Needs a C++17 compiler; AddressSanitizer and UBSan catch out-of-bounds reads.

CXX ?= g++
COMPONENT := ../components/ramses_gateway
CXXFLAGS ?= -std=c++17 -O1 -g -Wall -Wextra -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer
SOURCES := test_ramses_gateway.cpp $(COMPONENT)/message.cpp $(COMPONENT)/decoder.cpp
HEADERS := $(COMPONENT)/message.h $(COMPONENT)/decoder.h

.PHONY: test clean

test: test_ramses_gateway
	./test_ramses_gateway

test_ramses_gateway: $(SOURCES) $(HEADERS)
	$(CXX) $(CXXFLAGS) -I$(COMPONENT) -o $@ $(SOURCES)

clean:
	rm -f test_ramses_gateway
