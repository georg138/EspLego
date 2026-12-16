#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

#include "sample.h"

// CSV recording to microSD and replay of recorded runs.
//   t_us,gx,gy,gz,ax,ay,az     (t_us from the first sample; deg/s; g)
// All file writes happen in a low-priority task fed through a ring buffer,
// never in the IMU task. The LCD and the SD card share SPI pins on the CoreS3,
// so every SD access and every display push holds bus_lock().
namespace sdlog {

// Train B's samples (a second node's IMU) go through the same ring and file: Sample::t_us has
// this bit set, and the file row is "#b,<t_us>,gx,..." (old readers skip it as a comment). The
// calibration of B at REC time is a "#calb,..." line next to "#cal". replay_next() hands B's
// rows back with the bit set.
constexpr int64_t kTrainB = int64_t(1) << 60;

void begin();
bool present();
void bus_lock();
void bus_unlock();

// --- recording (asynchronous: the SD task does the work) ---
// note: optional extra line written after the CSV header (e.g. "#cal,...").
void start_recording(const char* note = nullptr);
void stop_recording();
bool recording();
// Bumped each time a recording's file is closed (asynchronously, shortly after
// stop_recording()): reload the list when it changes.
uint32_t closed_count();
void notify_list_changed();             // a file was deleted elsewhere (web)
void push(const tracking::Sample& s);   // main loop, only while recording()
// The speed setting the hub runs at (Pipeline::set_drive), in the same
// stream: a "#drv,<t>,<known>,<pct>" line. replay_next() returns it as a
// sample with gx NaN, gy known, gz pct.
void push_b(const tracking::Sample& s);  // main loop, only while recording()
void push_drive(int64_t t_us, bool known, int pct, float level, int train = 0);  // B: "#drvb"
// Two trains running together: "#x,<t>,<state>,<holder>,<what A does>,<what B does>" (coord's
// State, the train in the first crossing or -1, Why). Only for reading; replays skip it.
void push_pair(int64_t t_us, int state, int holder, int why_a, int why_b);
const char* rec_name();
uint32_t rec_bytes();
uint32_t rec_seconds();
size_t rec_dropped();
bool rec_error();
uint32_t rec_retries();                  // recovered write errors this recording
uint32_t rec_gaps();                     // ... that still lost data
const char* rec_error_text();            // why recording stopped ("" if it did not)
int64_t free_bytes();                    // -1 until known; minus bytes written since

// --- small text files (the saved layout); main loop, blocking ---
// Written to <path>.tmp and renamed, so a cut-off write leaves the old file.
bool write_text(const char* path, const std::string& text);
bool read_text(const char* path, std::string* text);
bool remove_file(const char* path);

// --- file list (call refresh_list() when entering the screen) ---
void refresh_list();
int file_count();
const char* file_name(int i);            // ascending, newest last
uint32_t file_size(int i);

// --- replay (main loop; one sample per call) ---
bool replay_open(const char* name);
void replay_close();
bool replay_next(tracking::Sample& s);   // false at end of file (drive markers: see push_drive)
// The "#cal,bgx,bgy,bgz,ux,uy,uz" line of the file being replayed, once
// replay_next() has passed it (it comes right after the header).
bool replay_cal(float bias[3], float up[3]);
// ... and "#calb" for train B.
bool replay_cal_b(float bias[3], float up[3]);
float replay_progress();

}  // namespace sdlog
