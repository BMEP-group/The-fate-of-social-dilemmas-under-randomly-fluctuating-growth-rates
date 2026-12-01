
CC := g++
CC_DFLAGS := -std=c++23 -I./src -I./include/glm -g -ggdb
CC_FLAGS := -std=c++23 -I./src -I./include/glm -Ofast -ffast-math

ifeq ($(DEBUG), 1)
	CC_FLAGS := $(CC_DFLAGS)
endif

DIR_GUARD=@mkdir -p $(@D)

TARGET := ./bin/pdmp_example
SOURCES := $(shell find ./src -name "*.cpp" -o -name "*.h")

all: $(TARGET)

$(TARGET): examples/pdmp/main.cpp $(SOURCES)
	$(DIR_GUARD)
	$(CC) $< $(CC_FLAGS) -o $(TARGET) 

clean:
	rm $(TARGET)


