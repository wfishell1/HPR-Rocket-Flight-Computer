# Builds the C++ test harness that runs HPR's original Event_Logic.ino on a laptop.
#   make            build ./harness
#   make run        convert the two-stage OpenRocket export and replay it

HARNESS_CXX := clang++
# -w: declarations.h and Event_Logic.ino are compiled unchanged and produce warnings we don't want to fix here
HARNESS_FLAGS := -std=c++17 -O2 -w

SRC := harness.cpp
DEPS := arduino_stubs.h ../../Main\ Code/declarations.h ../../Main\ Code/Event_Logic.ino

harness: $(SRC) $(DEPS)
	$(HARNESS_CXX) $(HARNESS_FLAGS) -o $@ $(SRC)

run: harness
	python3 ../../Parser/openrocket_to_test.py ../2_Stage_High_Powered_Rocket_Test.csv
	./harness ../2_Stage_High_Powered_Rocket_Test_sensors.csv --profile 2

# Reference outputs for the Rust SD port: compiles the real Main Code/SD.ino against an
# in-memory SdFat (sd_stubs/SdFat.h) and writes rust/flight/tests/sd_golden/*.cpp.txt
GOLDEN := ../../rust/flight/tests/sd_golden
TRACE1 := ../Single_Stage_High_Powered_Rocket_Test_sensors_baro50hz_cpp_trace.csv
TRACE2 := ../2_Stage_High_Powered_Rocket_Test_sensors_baro50hz_cpp_trace.csv

sd_oracle: sd_oracle.cpp sd_stubs/SdFat.h ../../Main\ Code/declarations.h ../../Main\ Code/SD.ino
	$(HARNESS_CXX) $(HARNESS_FLAGS) -I sd_stubs -o $@ sd_oracle.cpp

sd_golden: sd_oracle
	for f in original 2stage_metric airstart booster; do \
	  ./sd_oracle settings $(GOLDEN)/settings_$$f.txt > $(GOLDEN)/settings_$$f.cpp.txt; \
	  ./sd_oracle footer $(GOLDEN)/settings_$$f.txt > $(GOLDEN)/footer_$$f.cpp.txt; done
	./sd_oracle floats > $(GOLDEN)/floats.cpp.txt
	./sd_oracle header > $(GOLDEN)/header.cpp.txt
	./sd_oracle rows $(TRACE1) S 0 100 > $(GOLDEN)/rows_S_tm0.cpp.txt
	./sd_oracle rows $(TRACE2) 2 1 100 > $(GOLDEN)/rows_2_tm1.cpp.txt
	./sd_oracle rows $(TRACE2) A 0 100 > $(GOLDEN)/rows_A_tm0.cpp.txt
	./sd_oracle rows $(TRACE1) B 1 100 > $(GOLDEN)/rows_B_tm1.cpp.txt
	./sd_oracle gpslog 2500 > $(GOLDEN)/gpslog_2500.cpp.txt

clean:
	rm -f harness sd_oracle

.PHONY: run clean sd_golden
