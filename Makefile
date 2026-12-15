# Bandai - Tamagotchi libretro core
#   make                      host build (Linux/macOS/MinGW)
#   make platform=android     (use with the NDK toolchain, see .github/workflows)
TARGET_NAME := tamagotchi
RUST_TARGET ?=
CARGO ?= cargo
PARADISE_DIR := paradise

ifeq ($(RUST_TARGET),)
  PARADISE_LIB := $(PARADISE_DIR)/target/release/libtama_paradise.a
  CARGO_FLAGS :=
else
  PARADISE_LIB := $(PARADISE_DIR)/target/$(RUST_TARGET)/release/libtama_paradise.a
  CARGO_FLAGS := --target $(RUST_TARGET)
endif

ifeq ($(platform),win)
  TARGET := $(TARGET_NAME)_libretro.dll
  LDFLAGS += -shared -static-libgcc -Wl,--version-script=link.T
  LIBS := -lws2_32 -luserenv -lbcrypt -lntdll -ladvapi32 -lsynchronization -lkernel32
  ifeq ($(RUST_TARGET),)
    PARADISE_LIB := $(PARADISE_DIR)/target/release/tama_paradise.lib
  endif
else ifeq ($(platform),osx)
  TARGET := $(TARGET_NAME)_libretro.dylib
  LDFLAGS += -dynamiclib
  LIBS := -lpthread -lm
else ifeq ($(platform),android)
  TARGET := $(TARGET_NAME)_libretro_android.so
  LDFLAGS += -shared -Wl,--version-script=link.T -Wl,--no-undefined -Wl,-z,max-page-size=16384
  LIBS := -llog -ldl -lm
else
  TARGET := $(TARGET_NAME)_libretro.so
  LDFLAGS += -shared -Wl,--version-script=link.T -Wl,--no-undefined
  LIBS := -lpthread -ldl -lm
endif

CFLAGS += -O2 -fPIC -std=c99 -Wall -Wno-unused-function -D_POSIX_C_SOURCE=200809L \
          -Iinclude -Isrc -Ideps/tamalib
SOURCES := src/core.c src/m6502.c src/tamago.c src/conn.c src/s1c33.c src/colour.c src/pn512.c src/arm9.c src/meets.c src/unsp.c src/gpl_ppu.c src/gpl_spu.c src/smart.c src/unzip.c deps/tamalib/cpu.c deps/tamalib/hw.c deps/tamalib/tamalib.c
OBJECTS := $(SOURCES:.c=.o)

all: $(TARGET)

$(PARADISE_LIB):
	cd $(PARADISE_DIR) && $(CARGO) build --release $(CARGO_FLAGS)

.PHONY: $(PARADISE_LIB)

$(TARGET): $(OBJECTS) $(PARADISE_LIB)
	$(CC) -o $@ $(OBJECTS) $(PARADISE_LIB) $(LDFLAGS) $(LIBS)

%.o: %.c
	$(CC) $(CFLAGS) -MMD -MP -c -o $@ $<

-include $(OBJECTS:.o=.d)

clean:
	rm -f $(OBJECTS) $(OBJECTS:.o=.d) $(TARGET)
	cd $(PARADISE_DIR) && $(CARGO) clean
