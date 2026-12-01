CXX ?= g++
FLAGS = -O2 -std=c++17 -Wall -Wextra
# Windows (MSYS2 / MinGW-w64): .exe suffix + static link so the .exe runs from any cmd/PowerShell without MSYS2 DLLs on PATH
ifeq ($(OS),Windows_NT)
EXE = .exe
FLAGS += -static
endif
all: nav_node$(EXE) nav_node_civilian$(EXE) nav_node_defence$(EXE)
nav_node$(EXE): nav_node_main.cpp nav_core.hpp
	$(CXX) $(FLAGS) nav_node_main.cpp -o $@
nav_node_civilian$(EXE): nav_node_main.cpp nav_core.hpp
	$(CXX) $(FLAGS) -DSWARMOS_MODE_CIVILIAN nav_node_main.cpp -o $@
nav_node_defence$(EXE): nav_node_main.cpp nav_core.hpp
	$(CXX) $(FLAGS) -DSWARMOS_MODE_DEFENCE nav_node_main.cpp -o $@
clean:
	rm -f nav_node nav_node_civilian nav_node_defence nav_node.exe nav_node_civilian.exe nav_node_defence.exe
