CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Wpedantic

ROOT := ..
TARGET := mcl_tests
ODOMETRY := odometry_tests
EKF := ekf_tests
BENCHMARK := mcl_benchmark
SOURCES := mcl_tests.cpp $(ROOT)/src/odyssey/mcl.cpp $(ROOT)/src/odyssey/pose.cpp
ODOMETRY_SOURCES := odometry_tests.cpp $(ROOT)/src/odyssey/odommath.cpp $(ROOT)/src/odyssey/pose.cpp
EKF_SOURCES := ekf_tests.cpp $(ROOT)/src/odyssey/ekf.cpp $(ROOT)/src/odyssey/mcl.cpp $(ROOT)/src/odyssey/pose.cpp
BENCHMARK_SOURCES := mcl_benchmark.cpp $(ROOT)/src/odyssey/mcl.cpp $(ROOT)/src/odyssey/pose.cpp

.PHONY: test benchmark clean

test: $(TARGET) $(ODOMETRY) $(EKF)
	./$(TARGET)
	./$(ODOMETRY)
	./$(EKF)

$(TARGET): $(SOURCES)
	$(CXX) $(CXXFLAGS) -I$(ROOT)/include $(SOURCES) -o $(TARGET)

$(ODOMETRY): $(ODOMETRY_SOURCES)
	$(CXX) $(CXXFLAGS) -I$(ROOT)/include $(ODOMETRY_SOURCES) -o $(ODOMETRY)

$(EKF): $(EKF_SOURCES)
	$(CXX) $(CXXFLAGS) -I$(ROOT)/include $(EKF_SOURCES) -o $(EKF)

benchmark: $(BENCHMARK)
	./$(BENCHMARK)

$(BENCHMARK): $(BENCHMARK_SOURCES)
	$(CXX) $(CXXFLAGS) -I$(ROOT)/include $(BENCHMARK_SOURCES) -o $(BENCHMARK)

clean:
	rm -f $(TARGET) $(ODOMETRY) $(EKF) $(BENCHMARK)
