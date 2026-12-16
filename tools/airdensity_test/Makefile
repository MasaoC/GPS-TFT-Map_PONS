# src/air_density.h（風の推定の気温・気圧補正。表の気温と IAS* → TAS の係数）を PC 上で検証する。
CXXFLAGS = -std=c++17 -O2 -Wall -Wextra -I. -I../..
DEPS = ../../src/air_density.h ../../settings.h

all: test
	@echo "--- 風の推定の気温・気圧補正（表の気温・気圧の選び方・係数）---" && ./test

test: main.cpp $(DEPS)
	g++ $(CXXFLAGS) -o test main.cpp

clean:
	rm -f test
.PHONY: all clean
