#include "photo_decode.h"

#include <climits>

// only what a phone / browser photo is
#define STB_IMAGE_IMPLEMENTATION
#define STB_IMAGE_STATIC
#define STBI_ONLY_JPEG
#define STBI_ONLY_PNG
#define STBI_NO_STDIO
#define STBI_NO_LINEAR
#define STBI_NO_HDR
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#include "stb_image.h"
#pragma GCC diagnostic pop

namespace photo {

bool decode_image(const uint8_t* data, size_t len, Image* out, std::string* err, int max_side) {
  if (!data || len < 8 || len > size_t(INT_MAX)) {
    *err = "no photo";
    return false;
  }
  int w = 0, h = 0, n = 0;
  // the size from the header first: no decoding of a huge (or hostile) one
  if (!stbi_info_from_memory(data, int(len), &w, &h, &n)) {
    *err = "not a JPEG or PNG photo";
    return false;
  }
  if (w < 1 || h < 1 || w > max_side || h > max_side) {
    *err = "the photo is larger than " + std::to_string(max_side) + " px on a side";
    return false;
  }
  uint8_t* px = stbi_load_from_memory(data, int(len), &w, &h, &n, 4);
  if (!px) {
    *err = std::string("cannot decode the photo: ") + stbi_failure_reason();
    return false;
  }
  out->w = w;
  out->h = h;
  out->rgba.assign(px, px + size_t(w) * size_t(h) * 4);
  stbi_image_free(px);
  return true;
}

}  // namespace photo
