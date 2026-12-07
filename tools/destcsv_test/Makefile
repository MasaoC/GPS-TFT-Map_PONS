# src/dest_csv_rules.h（Re:PONS から destinations.csv を書き直すときの行の決まりと決めかけ）を PC 上で検証する。
# vectors.txt は Re:PONS の dest_editor.js にも同じものを通す（tools/repons/test/run_dest_tests.py）。
CXXFLAGS = -std=c++17 -O2 -Wall -Wextra -I. -I../..
DEPS = ../../src/dest_csv_rules.h

all: test
	@echo "--- destinations.csv の行の決まり・決めかけ（begin / line / end）---" && ./test

test: main.cpp $(DEPS)
	g++ $(CXXFLAGS) -o test main.cpp

clean:
	rm -f test
.PHONY: all clean
