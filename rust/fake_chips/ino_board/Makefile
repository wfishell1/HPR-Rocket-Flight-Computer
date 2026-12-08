# Runs the ORIGINAL firmware (Main Code/*.ino, unchanged) on the Rust fake chips.
#   make              build ./ino_board
#   make run          fly the single- and two-stage OpenRocket flights through it
#   make clean
#
# Needs clang++, python3 and cargo.

MAIN_CODE := $(abspath ../../..)/Main Code
OPENROCKET := $(abspath ../../../OpenRocket)
RUST := $(abspath ../..)
FFI := $(RUST)/target/release/libfake_chips_ffi.a
OUT := out

CXX := clang++
# -w: the firmware is compiled unchanged and produces warnings we don't fix here
# Teensy 4.1 defines select the same code paths as the flight board
CXXFLAGS := -std=gnu++17 -O1 -g -w -D__IMXRT1062__ -DARDUINO_TEENSY41 -DTEENSYDUINO=159 -DARDUINO=10819 \
            -I arduino -I build -I'$(MAIN_CODE)' -DMAIN_CODE_DIR='"$(MAIN_CODE)"'


ino_board: main.cpp build/sketch.cpp $(wildcard arduino/*.h) $(FFI)
	$(CXX) $(CXXFLAGS) main.cpp "$(FFI)" -o $@

# regenerated every build (cheap) so edits to the .ino files are always picked up
build/sketch.cpp: gen_sketch.py FORCE
	python3 gen_sketch.py "$(MAIN_CODE)" HPR_Rocket_Flight_PC_V4_7_2.ino $@ -- $(CXX) $(CXXFLAGS)

$(FFI): FORCE
	cd "$(RUST)" && cargo build -q -p fake_chips_ffi --release

run: ino_board
	mkdir -p $(OUT)
	./ino_board "$(OPENROCKET)/Single_Stage_High_Powered_Rocket_Test_sensors.csv" --profile S --out $(OUT)/single
	./ino_board "$(OPENROCKET)/2_Stage_High_Powered_Rocket_Test_sensors.csv" --profile 2 --out $(OUT)/two_stage

clean:
	rm -rf ino_board ino_board.dSYM build $(OUT)

.PHONY: run clean FORCE
