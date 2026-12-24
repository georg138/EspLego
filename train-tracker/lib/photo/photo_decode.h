#pragma once
// A JPEG or PNG photo (the bytes of the file) decoded to RGBA, with stb_image (public domain,
// lib/photo/stb_image.h). Host / web UI only.
#include <cstddef>
#include <cstdint>
#include <string>

#include "photo.h"

namespace photo {

// False (and *err why) when it is not a JPEG / PNG, or larger than max_side on a side.
bool decode_image(const uint8_t* data, size_t len, Image* out, std::string* err,
                  int max_side = 4000);

}  // namespace photo
