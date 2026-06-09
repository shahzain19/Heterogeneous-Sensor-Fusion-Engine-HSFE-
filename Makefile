CXX = g++
CXXFLAGS = -std=c++20 -Wall -Wextra -O3 -Iinclude -Iexternal/eigen
LDFLAGS = -lpthread

SRC_DIR = src
INC_DIR = include
OBJ_DIR = obj
BIN_DIR = bin
TEST_DIR = tests

SOURCES = $(filter-out $(SRC_DIR)/main.cpp $(SRC_DIR)/FusionService.cpp $(SRC_DIR)/RadarMock.cpp $(SRC_DIR)/EOIRMock.cpp $(SRC_DIR)/TacticalMonitor.cpp, $(wildcard $(SRC_DIR)/*.cpp))
OBJECTS = $(patsubst $(SRC_DIR)/%.cpp, $(OBJ_DIR)/%.o, $(SOURCES))

BINARIES = $(BIN_DIR)/fusion_engine $(BIN_DIR)/fusion_service $(BIN_DIR)/radar_mock $(BIN_DIR)/eoir_mock $(BIN_DIR)/tactical_monitor

all: $(BINARIES)

$(BIN_DIR)/fusion_engine: $(OBJ_DIR)/main.o $(OBJECTS) | $(BIN_DIR)
	$(CXX) $^ -o $@ $(LDFLAGS)

$(BIN_DIR)/fusion_service: $(OBJ_DIR)/FusionService.o $(OBJECTS) | $(BIN_DIR)
	$(CXX) $^ -o $@ $(LDFLAGS)

$(BIN_DIR)/radar_mock: $(OBJ_DIR)/RadarMock.o $(OBJECTS) | $(BIN_DIR)
	$(CXX) $^ -o $@ $(LDFLAGS)

$(BIN_DIR)/eoir_mock: $(OBJ_DIR)/EOIRMock.o $(OBJECTS) | $(BIN_DIR)
	$(CXX) $^ -o $@ $(LDFLAGS)

$(BIN_DIR)/tactical_monitor: $(OBJ_DIR)/TacticalMonitor.o $(OBJECTS) | $(BIN_DIR)
	$(CXX) $^ -o $@ $(LDFLAGS)

$(OBJ_DIR)/%.o: $(SRC_DIR)/%.cpp | $(OBJ_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BIN_DIR)/%: $(TEST_DIR)/%.cpp $(OBJECTS) | $(BIN_DIR)
	$(CXX) $(CXXFLAGS) $< $(filter-out $(OBJ_DIR)/main.o, $(OBJECTS)) -o $@ $(LDFLAGS)

$(OBJ_DIR) $(BIN_DIR):
	mkdir -p $@

tests: $(TEST_BINARIES)
	@for test in $(TEST_BINARIES); do \
		echo "Running $$test..."; \
		./$$test; \
	done

clean:
	rm -rf $(OBJ_DIR) $(BIN_DIR)

.PHONY: all tests clean
