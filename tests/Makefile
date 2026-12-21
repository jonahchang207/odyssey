CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Wpedantic

ROOT := ..
TARGET := mcl_tests
ODOMETRY := odometry_tests
EKF := ekf_tests
SELECTOR := autonselector_tests
DASHBOARD := dashboard_tests
BENCHMARK := mcl_benchmark
SOURCES := mcl_tests.cpp $(ROOT)/src/odyssey/mcl.cpp $(ROOT)/src/odyssey/pose.cpp
ODOMETRY_SOURCES := odometry_tests.cpp $(ROOT)/src/odyssey/odommath.cpp $(ROOT)/src/odyssey/pose.cpp
EKF_SOURCES := ekf_tests.cpp $(ROOT)/src/odyssey/ekf.cpp $(ROOT)/src/odyssey/mcl.cpp $(ROOT)/src/odyssey/pose.cpp
SELECTOR_SOURCES := autonselector_tests.cpp $(ROOT)/src/odyssey/autonselector.cpp $(ROOT)/src/odyssey/selectionfile.cpp
DASHBOARD_SOURCES := dashboard_tests.cpp $(ROOT)/src/odyssey/framebuffer.cpp $(ROOT)/src/odyssey/dashboardfonts.cpp \
	$(ROOT)/src/odyssey/dashboardview.cpp $(ROOT)/src/odyssey/mcl.cpp $(ROOT)/src/odyssey/pose.cpp
BENCHMARK_SOURCES := mcl_benchmark.cpp $(ROOT)/src/odyssey/mcl.cpp $(ROOT)/src/odyssey/pose.cpp

.PHONY: test benchmark preview clean

test: $(TARGET) $(ODOMETRY) $(EKF) $(SELECTOR) $(DASHBOARD)
	./$(TARGET)
	./$(ODOMETRY)
	./$(EKF)
	./$(SELECTOR)
	./$(DASHBOARD)

$(TARGET): $(SOURCES)
	$(CXX) $(CXXFLAGS) -I$(ROOT)/include $(SOURCES) -o $(TARGET)

$(ODOMETRY): $(ODOMETRY_SOURCES)
	$(CXX) $(CXXFLAGS) -I$(ROOT)/include $(ODOMETRY_SOURCES) -o $(ODOMETRY)

$(EKF): $(EKF_SOURCES)
	$(CXX) $(CXXFLAGS) -I$(ROOT)/include $(EKF_SOURCES) -o $(EKF)

$(SELECTOR): $(SELECTOR_SOURCES) $(ROOT)/src/odyssey/selectionfile.hpp
	$(CXX) $(CXXFLAGS) -pthread -I$(ROOT)/include -I$(ROOT)/src/odyssey $(SELECTOR_SOURCES) -o $(SELECTOR)

$(DASHBOARD): $(DASHBOARD_SOURCES) $(ROOT)/src/odyssey/framebuffer.hpp $(ROOT)/src/odyssey/dashboardview.hpp
	$(CXX) $(CXXFLAGS) -I$(ROOT)/include $(DASHBOARD_SOURCES) -o $(DASHBOARD)

PREVIEW := dashboard_preview
PREVIEW_SOURCES := $(ROOT)/tools/dashboard_preview.cpp $(ROOT)/src/odyssey/dashboardview.cpp \
	$(ROOT)/src/odyssey/framebuffer.cpp $(ROOT)/src/odyssey/dashboardfonts.cpp \
	$(ROOT)/src/odyssey/mcl.cpp $(ROOT)/src/odyssey/pose.cpp

# renders the brain-screen dashboard into preview/*.bmp
preview: $(PREVIEW)
	mkdir -p preview
	./$(PREVIEW) preview

$(PREVIEW): $(PREVIEW_SOURCES)
	$(CXX) $(CXXFLAGS) -I$(ROOT)/include -I$(ROOT)/src/odyssey $(PREVIEW_SOURCES) -o $(PREVIEW)

benchmark: $(BENCHMARK)
	./$(BENCHMARK)

$(BENCHMARK): $(BENCHMARK_SOURCES)
	$(CXX) $(CXXFLAGS) -I$(ROOT)/include $(BENCHMARK_SOURCES) -o $(BENCHMARK)

clean:
	rm -f $(TARGET) $(ODOMETRY) $(EKF) $(SELECTOR) $(DASHBOARD) $(BENCHMARK) $(PREVIEW)
	rm -rf preview
