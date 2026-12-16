#include "fleet.h"

#include <cstdio>

namespace tracking {

void Fleet::relink_others(int from) {
  for (int j = 0; j < kTrains; j++)
    if (j != from) train(j).relink();
}

void Fleet::feed(int i, const Sample& s) {
  const uint32_t g = train(i).graph_version();
  train(i).feed(s);
  if (train(i).graph_version() != g) relink_others(i);
}

void Fleet::reset() {
  train(0).reset();  // clears the shared layout
  for (int i = 1; i < kTrains; i++) train(i).reset(true);
  for (int i = 0; i < kTrains; i++) train(i).relink();
}

void Fleet::reset_train(int i) {
  const bool fz = train(i).frozen();
  train(i).reset(true);
  train(i).relink();
  train(i).set_frozen(fz);  // the map stays as it is, also for this train
}

void Fleet::clear_map() {
  train(0).clear_map();
  for (int i = 1; i < kTrains; i++) train(i).clear_map();
  for (int i = 0; i < kTrains; i++) train(i).relink();
}

void Fleet::set_frozen(bool f) {
  train(0).set_frozen(f);
  for (int i = 1; i < kTrains; i++) train(i).set_frozen(f);
}

std::string Fleet::save_layout() const {
  char b[48];
  snprintf(b, sizeof b, "gyro2 %.5f %d\n", train(1).yaw.scale(), train(1).scale_laps());
  return train(0).save_layout(b);
}

bool Fleet::load_layout(const std::string& text) {
  float k2 = 0;
  int laps2 = 0;
  if (!train(0).load_layout(text, &k2, &laps2)) return false;
  if (k2 > 0) train(1).restore_scale(k2, laps2);
  for (int i = 1; i < kTrains; i++) train(i).adopt_layout(train(0).layout_loaded(), train(0).frozen());
  return true;
}

}  // namespace tracking
