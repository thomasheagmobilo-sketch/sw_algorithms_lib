# Build and run the library regression tests.
#
#   make host            build and run on the host (SIL-like configuration)
#   make target          build and run on a Cortex-M4F in QEMU (firmware-like configuration)
#   make target-compile  compile every library source with the firmware compiler flags
#
# OPT selects the optimization level for the target (default -O3, like the Release build).

LIB      := ..
BUILD    := build
OPT      ?= -O3

INCLUDES := -Istubs -I$(LIB)/Generic_Algorithms -I$(LIB)/NAV_Algorithms \
            -I$(LIB)/Output_Formatter -I$(LIB)/Persistent_Data -I$(LIB)/ARM_math

LIB_SOURCES := $(wildcard $(LIB)/Generic_Algorithms/*.cpp $(LIB)/NAV_Algorithms/*.cpp \
                          $(LIB)/Output_Formatter/*.cpp $(LIB)/Persistent_Data/*.cpp)
ARM_MATH_SOURCES := $(wildcard $(LIB)/ARM_math/*.c)
TEST_SOURCES := test_regression.cpp $(LIB)/Output_Formatter/ascii_support.cpp $(LIB)/Output_Formatter/NMEA_format.cpp \
                $(LIB)/Persistent_Data/CRC16_table.cpp $(LIB)/Persistent_Data/flexible_log_file.cpp \
                $(LIB)/Generic_Algorithms/microphone_analysis.cpp $(LIB)/Persistent_Data/persistent_data.cpp \
                $(LIB)/NAV_Algorithms/earth_induction_model.cpp $(LIB)/NAV_Algorithms/AHRS.cpp $(LIB)/NAV_Algorithms/compass_calibrator_3D.cpp \
                $(LIB)/NAV_Algorithms/sensor_orientation_setup.cpp \
                $(addprefix $(LIB)/NAV_Algorithms/, organizer.cpp navigator.cpp variometer.cpp atmosphere.cpp \
                  air_density_observer.cpp KalmanVario.cpp KalmanVario_PVA.cpp Kalman_V_A_observer.cpp \
                  Kalman_V_A_Aoff_observer.cpp)
# C sources the tested code needs, compiled as C
TEST_C_SOURCES := $(LIB)/ARM_math/arm_mat_inverse_f32.c $(LIB)/ARM_math/arm_mat_mult_f32.c \
                  $(LIB)/ARM_math/arm_mat_trans_f32.c $(LIB)/ARM_math/arm_mat_inverse_f64.c

# language standards and flags as in sw_sensor's release builds (see its README, "Release toolchain")
CXXSTD   := -std=gnu++14 -fno-exceptions -fno-rtti
CSTD     := -std=gnu11

# like sw_sensor's STM32CubeIDE project
TARGET_PREFIX := arm-none-eabi-
TARGET_FLAGS  := -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb
QEMU          := qemu-system-arm -M mps2-an386 -nographic -semihosting-config enable=on,target=native

.PHONY: host target target-compile clean

host:
	mkdir -p $(BUILD)
	for f in $(TEST_C_SOURCES); do $(CC) $(CSTD) -O2 $(INCLUDES) -c $$f -o $(BUILD)/host_$$(basename $$f).o || exit 1; done
	$(CXX) $(CXXSTD) -O2 -Wall -DDEVELOPMENT_ADDITIONS=1 $(INCLUDES) $(TEST_SOURCES) \
	  $(patsubst %,$(BUILD)/host_%.o,$(notdir $(TEST_C_SOURCES))) -lm -o $(BUILD)/test_host
	$(BUILD)/test_host

target:
	mkdir -p $(BUILD)
	$(TARGET_PREFIX)gcc $(TARGET_FLAGS) -O2 $(CSTD) -c target/startup.c -o $(BUILD)/startup.o
	for f in $(TEST_C_SOURCES); do $(TARGET_PREFIX)gcc $(TARGET_FLAGS) $(OPT) $(CSTD) $(INCLUDES) -c $$f \
	  -o $(BUILD)/target$(OPT)_$$(basename $$f).o || exit 1; done
	$(TARGET_PREFIX)g++ $(TARGET_FLAGS) $(OPT) $(CXXSTD) -Wall $(INCLUDES) --specs=rdimon.specs \
	  -T target/mps2_an386.ld -Wl,--no-warn-rwx-segments $(TEST_SOURCES) $(BUILD)/startup.o \
	  $(patsubst %,$(BUILD)/target$(OPT)_%.o,$(notdir $(TEST_C_SOURCES))) -lm -o $(BUILD)/test_target$(OPT).elf
	timeout 600 $(QEMU) -kernel $(BUILD)/test_target$(OPT).elf

target-compile:
	mkdir -p $(BUILD)/objects
	@for f in $(LIB_SOURCES); do \
	  echo "$$f"; \
	  $(TARGET_PREFIX)g++ $(TARGET_FLAGS) $(OPT) $(CXXSTD) $(INCLUDES) -c $$f -o $(BUILD)/objects/$$(basename $$f).o || exit 1; \
	done
	@for f in $(ARM_MATH_SOURCES); do \
	  echo "$$f"; \
	  $(TARGET_PREFIX)gcc $(TARGET_FLAGS) $(OPT) $(CSTD) $(INCLUDES) -c $$f -o $(BUILD)/objects/$$(basename $$f).o || exit 1; \
	done

clean:
	rm -rf $(BUILD)
