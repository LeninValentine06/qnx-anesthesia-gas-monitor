# =============================================================================
# AGM — Anaesthesia Gas Monitor  |  QNX SDP 8.0  |  aarch64le (Raspberry Pi 4)
# =============================================================================
PLATFORM      ?= aarch64le
BUILD_PROFILE ?= debug
CONFIG_NAME    = $(PLATFORM)-$(BUILD_PROFILE)
OUTPUT_DIR     = build/$(CONFIG_NAME)
BIN_DIR        = $(OUTPUT_DIR)/bin
OBJ_DIR        = $(OUTPUT_DIR)/obj

# Toolchain
CC  = qcc -Vgcc_nto$(PLATFORM)
CXX = q++ -Vgcc_nto$(PLATFORM)_cxx
LD  = $(CC)

# Flags
INCLUDES   = -Isrc -Isrc/lvgl
CCFLAGS_all     = -Wall -fmessage-length=0 -DLV_CONF_INCLUDE_SIMPLE
CCFLAGS_debug   = -g -O0 -fno-builtin
CCFLAGS_release = -O2
CCFLAGS_coverage = -g -O0 -ftest-coverage -fprofile-arcs
CCFLAGS_profile  = -g -O0 -finstrument-functions
LDFLAGS_coverage = -ftest-coverage -fprofile-arcs
LIBS_profile     = -lprofilingS

CCFLAGS = $(CCFLAGS_all) $(CCFLAGS_$(BUILD_PROFILE))
LDFLAGS = $(LDFLAGS_$(BUILD_PROFILE))
LIBS    = $(LIBS_$(BUILD_PROFILE))
DEPS    = -Wp,-MMD,$(@:%.o=%.d),-MT,$@

# Recursive wildcard
rwildcard = $(wildcard $(addprefix $1/*.,$2)) \
            $(foreach d,$(wildcard $1/*),$(call rwildcard,$d,$2))

# ---- LVGL sources (exclude non-core directories) ------------------------
LVGL_EXCLUDE = src/lvgl/demos \
               src/lvgl/tests \
               src/lvgl/examples \
               src/lvgl/env_support \
               src/lvgl/src/drivers/sdl \
               src/lvgl/src/drivers/x11 \
               src/lvgl/src/drivers/wayland \
               src/lvgl/src/drivers/windows \
               src/lvgl/src/drivers/evdev \
               src/lvgl/src/drivers/libinput \
               src/lvgl/src/libs/freetype \
               src/lvgl/src/libs/rlottie \
               src/lvgl/src/libs/ffmpeg \
               src/lvgl/src/libs/lodepng \
               src/lvgl/src/libs/libpng \
               src/lvgl/src/libs/tiny_ttf \
               src/lvgl/src/libs/tjpgd \
               src/lvgl/src/libs/libjpeg_turbo \
               src/lvgl/src/libs/gif \
               src/lvgl/src/libs/qrcode \
               src/lvgl/src/libs/barcode \
               src/lvgl/src/libs/svg \
               src/lvgl/src/libs/bmp

ALL_LVGL_SRCS = $(call rwildcard, src/lvgl, c)
LVGL_SRCS     = $(filter-out \
                    $(foreach d,$(LVGL_EXCLUDE),$(call rwildcard,$d,c)),\
                    $(ALL_LVGL_SRCS))

# Map  src/lvgl/foo/bar.c  →  $(OBJ_DIR)/lvgl/foo/bar.o
# The key: strip the leading "src/" so we get  lvgl/foo/bar.o under OBJ_DIR
LVGL_OBJS = $(patsubst src/%,$(OBJ_DIR)/%,$(LVGL_SRCS:.c=.o))

# ---- Per-process objects -------------------------------------------------
SIM_OBJ      = $(OBJ_DIR)/sensor/sim_engine.o
SENSOR_OBJ   = $(OBJ_DIR)/sensor_process.o
COMPUTE_OBJ  = $(OBJ_DIR)/compute_process.o
SAFETY_OBJ   = $(OBJ_DIR)/safety_process.o
LOGGER_OBJ   = $(OBJ_DIR)/logger_process.o
WATCHDOG_OBJ = $(OBJ_DIR)/watchdog_process.o
GUI_OBJ      = $(OBJ_DIR)/gui_process.o

# ---- Binary targets ------------------------------------------------------
SENSOR_BIN   = $(BIN_DIR)/sensor_process
COMPUTE_BIN  = $(BIN_DIR)/compute_process
SAFETY_BIN   = $(BIN_DIR)/safety_process
LOGGER_BIN   = $(BIN_DIR)/logger_process
WATCHDOG_BIN = $(BIN_DIR)/watchdog_process
GUI_BIN      = $(BIN_DIR)/gui_process

ALL_BINS = $(SENSOR_BIN) $(COMPUTE_BIN) $(SAFETY_BIN) \
           $(LOGGER_BIN) $(WATCHDOG_BIN) $(GUI_BIN)

# ==========================================================================
.PHONY: all clean rebuild
all: $(ALL_BINS)
	@echo ""
	@echo "=== Build complete: $(CONFIG_NAME) ==="
	@ls -lh $(BIN_DIR)/

# ---- Compile rules -------------------------------------------------------

# AGM process sources: src/foo.c → $(OBJ_DIR)/foo.o
$(OBJ_DIR)/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(CC) -c $(DEPS) -o $@ $(INCLUDES) $(CCFLAGS) $<

# LVGL library sources: src/lvgl/foo/bar.c → $(OBJ_DIR)/lvgl/foo/bar.o
# Rule must be more specific than the generic one above.
# We use a static pattern rule over the exact LVGL object list.
$(LVGL_OBJS): $(OBJ_DIR)/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(CC) -c $(DEPS) -o $@ $(INCLUDES) $(CCFLAGS) $<

# ---- Link rules ----------------------------------------------------------

$(BIN_DIR):
	@mkdir -p $(BIN_DIR)

$(SENSOR_BIN): $(SENSOR_OBJ) $(SIM_OBJ) | $(BIN_DIR)
	$(LD) -o $@ $(LDFLAGS) $^ $(LIBS) -lm
	@echo "[LINK] $@"

$(COMPUTE_BIN): $(COMPUTE_OBJ) | $(BIN_DIR)
	$(LD) -o $@ $(LDFLAGS) $^ $(LIBS) -lm
	@echo "[LINK] $@"

$(SAFETY_BIN): $(SAFETY_OBJ) | $(BIN_DIR)
	$(LD) -o $@ $(LDFLAGS) $^ $(LIBS) -lm
	@echo "[LINK] $@"

$(LOGGER_BIN): $(LOGGER_OBJ) | $(BIN_DIR)
	$(LD) -o $@ $(LDFLAGS) $^ $(LIBS)
	@echo "[LINK] $@"

$(WATCHDOG_BIN): $(WATCHDOG_OBJ) | $(BIN_DIR)
	$(LD) -o $@ $(LDFLAGS) $^ $(LIBS)
	@echo "[LINK] $@"

$(GUI_BIN): $(GUI_OBJ) $(LVGL_OBJS) | $(BIN_DIR)
	$(LD) -o $@ $(LDFLAGS) $^ $(LIBS) -lscreen -lm
	@echo "[LINK] $@"

# ---- Housekeeping --------------------------------------------------------
clean:
	rm -rf $(OUTPUT_DIR)

rebuild: clean all

-include $(shell find $(OBJ_DIR) -name "*.d" 2>/dev/null)