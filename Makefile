CXX := /opt/homebrew/opt/llvm/bin/clang++

TARGET := spiderman
SRC_DIR := src
BUILD_DIR := build

SOURCES := $(wildcard $(SRC_DIR)/*.cpp)
OBJECTS := $(patsubst $(SRC_DIR)/%.cpp,$(BUILD_DIR)/%.o,$(SOURCES))
DEPENDENCIES := $(OBJECTS:.o=.d)

EIGEN_DIR ?= /opt/homebrew/opt/eigen/include/eigen3
LIBIGL_DIR ?= external/libigl/include
PNG_PREFIX ?= /opt/homebrew

CPPFLAGS := -Iinclude -I$(EIGEN_DIR) -I$(LIBIGL_DIR) -I$(PNG_PREFIX)/include
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -Werror -Wno-deprecated-literal-operator -Wno-tautological-overlap-compare -MMD -MP
LDFLAGS := -L$(PNG_PREFIX)/lib
LDLIBS := -lpng -lz

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJECTS)
	$(CXX) $(CXXFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.cpp
	mkdir -p $(BUILD_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@

clean:
	rm -rf $(BUILD_DIR) $(TARGET)

-include $(DEPENDENCIES)
