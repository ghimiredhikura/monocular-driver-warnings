CXX ?= g++
CXXFLAGS ?= -O2
CPPFLAGS += -I.. -I/usr/include/opencv4 -DDRIVER_ASSIST_HEADLESS
LDLIBS += -lopencv_videoio -lopencv_video -lopencv_objdetect -lopencv_imgproc -lopencv_core

bench: benchmark.cpp prefetch.hpp ../analysis.cpp ../analysis.hpp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -DNDEBUG -std=c++17 -pthread benchmark.cpp ../analysis.cpp $(LDLIBS) -o $@
