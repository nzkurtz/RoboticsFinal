SDK_DIR ?= $(HOME)/ClonedRepos/rplidar_sdk
SDK_LIB := $(SDK_DIR)/output/Linux/Release/libsl_lidar_sdk.a

CXXFLAGS += -O2 -Wall -I$(SDK_DIR)/sdk/include -I$(SDK_DIR)/sdk/src
LDLIBS   += -lpthread

closest_point: closest_point.cpp $(SDK_LIB)
	$(CXX) $(CXXFLAGS) -o $@ $< $(SDK_LIB) $(LDLIBS)

$(SDK_LIB):
	$(MAKE) -C $(SDK_DIR)

clean:
	rm -f closest_point

.PHONY: clean
