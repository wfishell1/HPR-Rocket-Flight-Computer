// C interface to the fake chips (rust/fake_chips/ffi). The Arduino stand-ins in this folder
// call these instead of touching hardware.
#pragma once
#include <cstddef>
#include <cstdint>

extern "C" {
int32_t fcb_init(const char* csv_path, double pad_hold_s, uint32_t connected_mask, double extra_tilt_deg);
uint32_t fcb_micros(void);
void fcb_advance_us(uint32_t us);
void fcb_start_flight(void);
double fcb_flight_time_s(void);
int32_t fcb_flight_data_done(void);

int32_t fcb_i2c_write(uint8_t bus, uint8_t addr, const uint8_t* data, size_t len);
size_t fcb_i2c_read(uint8_t bus, uint8_t addr, uint8_t* buf, size_t len);

void fcb_spi_cs(uint8_t pin, int32_t level);
uint8_t fcb_spi_transfer(uint8_t mosi);
int32_t fcb_radio_dio0(void);

int32_t fcb_gps_available(void);
int32_t fcb_gps_read(void);
void fcb_gps_write(uint8_t byte);

int32_t fcb_digital_read(uint8_t pin);
void fcb_digital_write(uint8_t pin, int32_t level);

int32_t fcb_write_results(const char* prefix);
}
