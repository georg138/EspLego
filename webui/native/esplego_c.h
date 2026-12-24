/* C ABI over train-tracker/lib/tracking, for P/Invoke from the web UI (.NET).
 * Plain types only: opaque handles, ints, floats, UTF-8 strings. The C#
 * declarations in webui/src/Native/Generated are generated from this file
 * (gen-bindings.sh); change it, regenerate, commit both. */
#ifndef ESPLEGO_C_H
#define ESPLEGO_C_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(ESP_BINDGEN)
#define ESP_API /* ClangSharp does not need the export attribute */
#elif defined(_WIN32)
#define ESP_API __declspec(dllexport)
#else
#define ESP_API __attribute__((visibility("default")))
#endif

/* One tracking pipeline plus the curves it has found (kept for the caller). */
typedef struct EspPipeline EspPipeline;

/* The train and the pipeline now. x, y, hdg: display frame (the MAP screen's),
 * valid when on != 0. Flags are 0/1. */
typedef struct EspState {
  int64_t t_us;           /* time of the last sample fed */
  float x, y, hdg;
  int32_t on;             /* the train is placed on the map */
  int32_t unsure;         /* placed, but still finding (frozen map) */
  int32_t sure;           /* the graph locator is sure */
  int32_t stationary;
  float speed_cms;
  float level;            /* drive level (% of 9 V), -1 unknown */
  float heading_deg;      /* the gyro heading */
  float reserved0;
  uint32_t layout_version;
  uint32_t geometry_stamp; /* changes when esp_geometry_json() would */
  int32_t located_route;  /* -1 none */
  int32_t frozen;
} EspState;

/* A curve found (straights are not kept). type: 1 left, 2 right. */
typedef struct EspSegment {
  int64_t t_start_us;
  int32_t type;
  int32_t pieces;
  float angle_deg;
  float mean_rate_dps;
  float duration_s;
  float radius_cm;        /* 0 when not measured */
  int32_t kink;
  int32_t wide;           /* R56 */
} EspSegment;

/* Called by esp_replay_file() with the state at each step. */
typedef void (*EspReplayCallback)(void* user, const EspState* state);

ESP_API EspPipeline* esp_pipeline_new(void);
ESP_API void esp_pipeline_free(EspPipeline* h);

/* Gyro bias / accel "up" (3 floats each), as the "#cal" line of a recording. */
ESP_API void esp_set_calibration(EspPipeline* h, const float* bias, const float* up);
/* One IMU sample: gyro deg/s, accel g, time in microseconds. */
ESP_API void esp_feed(EspPipeline* h, int64_t t_us, float gx, float gy, float gz, float ax,
                      float ay, float az);
/* The speed setting the hub runs at (Pipeline::set_drive); level < 0 unknown. */
ESP_API void esp_set_drive(EspPipeline* h, int32_t known, int32_t pct, float level);

/* Replaces the layout with saved text (UTF-8); 0 when unreadable. */
ESP_API int32_t esp_load_layout(EspPipeline* h, const char* utf8);
/* The layout as text; free with esp_free(). NULL on failure. */
ESP_API char* esp_save_layout(EspPipeline* h);
/* GET /api/geometry's JSON (see lib/tracking/api_json.h); free with esp_free(). */
ESP_API char* esp_geometry_json(EspPipeline* h);

ESP_API int32_t esp_state(EspPipeline* h, EspState* out);
ESP_API int32_t esp_segment_count(EspPipeline* h);
ESP_API int32_t esp_segment(EspPipeline* h, int32_t i, EspSegment* out);

/* Replays a recording (CSV as the SD log writes it) through the pipeline,
 * calling cb every every_s seconds of recorded time (and after the last
 * sample). Returns 1 when it ran, 0 when the file is unreadable or empty. */
ESP_API int32_t esp_replay_file(EspPipeline* h, const char* path_utf8, float every_s,
                                EspReplayCallback cb, void* user);

/* The track map from a photo of the layout (lib/photo): rgba is w * h * 4 bytes, rows
 * top down, at most 4000 x 4000; hints_utf8 the user's corrections as JSON (see
 * lib/photo/photo_json.h), NULL or "" for none. Returns the result as JSON
 * (photo_json.h: the layout text, its geometry, overlays in photo pixels, or "why"
 * not); free with esp_free(). NULL on bad arguments. */
ESP_API char* esp_photo_map(const uint8_t* rgba, int32_t w, int32_t h, const char* hints_utf8);

/* The same from the photo's file (JPEG or PNG, len bytes; at most 4000 px on a side): a
 * photo that is not one, or too large, gives {"ok":false,"why":...}. NULL on bad
 * arguments. */
ESP_API char* esp_photo_map_file(const uint8_t* data, int32_t len, const char* hints_utf8);

ESP_API void esp_free(void* p);

#ifdef __cplusplus
}
#endif

#endif
