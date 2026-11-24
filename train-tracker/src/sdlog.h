#pragma once
#include <cstddef>
#include <cstdint>

#include "sample.h"

// CSV recording to microSD and replay of recorded runs.
//   t_us,gx,gy,gz,ax,ay,az     (t_us from the first sample; deg/s; g)
// All file writes happen in a low-priority task fed through a ring buffer,
// never in the IMU task. The LCD and the SD card share SPI pins on the CoreS3,
// so every SD access and every display push holds bus_lock().
namespace sdlog {

void begin();
bool present();
void bus_lock();
void bus_unlock();

// --- recording (asynchronous: the SD task does the work) ---
void start_recording();
void stop_recording();
bool recording();
void push(const tracking::Sample& s);   // main loop, only while recording()
const char* rec_name();
uint32_t rec_bytes();
uint32_t rec_seconds();
size_t rec_dropped();
bool rec_error();
int64_t free_bytes();                    // -1 until known; minus bytes written since

// --- file list (call refresh_list() when entering the screen) ---
void refresh_list();
int file_count();
const char* file_name(int i);            // ascending, newest last
uint32_t file_size(int i);

// --- replay (main loop; one sample per call) ---
bool replay_open(const char* name);
void replay_close();
bool replay_next(tracking::Sample& s);   // false at end of file
float replay_progress();

}  // namespace sdlog
