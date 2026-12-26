CXX ?= g++
CXXFLAGS ?= -O2
CPPFLAGS += -I../include -I/usr/include/opencv4 -DDRIVER_ASSIST_HEADLESS
LDLIBS += -lopencv_videoio -lopencv_video -lopencv_objdetect -lopencv_imgproc -lopencv_core

bench: benchmark.cpp prefetch.hpp ../src/analysis.cpp ../include/analysis.hpp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -DNDEBUG -std=c++17 -pthread benchmark.cpp ../src/analysis.cpp $(LDLIBS) -o $@
