# Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
# Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
# Host unit tests for Ai-Thinker-RD-03 (no hardware needed).
#   make          build and run (at the default log level and with all logging compiled in)
#   make clean
# Without make:
#   g++ -std=gnu++11 -Istubs -I../src stubs/Arduino.cpp ../src/Ai-Thinker-RD-03.cpp test_ai_thinker_rd03.cpp -o test_runner && ./test_runner

CXX ?= g++
CXXFLAGS ?= -std=gnu++11 -Wall -Wextra -g -O1
SOURCES = stubs/Arduino.cpp ../src/Ai-Thinker-RD-03.cpp test_ai_thinker_rd03.cpp
HEADERS = stubs/Arduino.h testing.h ../src/Ai-Thinker-RD-03.h

run: test_runner test_runner_verbose test_runner_nomap
	./test_runner
	./test_runner_verbose
	./test_runner_nomap

test_runner: $(SOURCES) $(HEADERS)
	$(CXX) $(CXXFLAGS) -Istubs -I../src $(SOURCES) -o $@

# the same tests with all logging compiled in (RD03_LOG_LEVEL 8)
test_runner_verbose: $(SOURCES) $(HEADERS)
	$(CXX) $(CXXFLAGS) -DRD03_LOG_LEVEL=8 -Istubs -I../src $(SOURCES) -o $@

# without the RDMap buffer (RD03_DEBUG_FRAMES 0): only the build is checked, the RDMap tests are skipped
test_runner_nomap: $(SOURCES) $(HEADERS)
	$(CXX) $(CXXFLAGS) -DRD03_DEBUG_FRAMES=0 -Istubs -I../src $(SOURCES) -o $@

clean:
	rm -f test_runner test_runner.exe test_runner_verbose test_runner_verbose.exe test_runner_nomap test_runner_nomap.exe

.PHONY: run clean
