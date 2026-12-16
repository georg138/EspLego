#pragma once
#include <string>

namespace tracking {

// One line of the web API's POST /api/cmd, parsed (the firmware runs it on
// its main loop; see src/api.cpp). Syntax, one command per line:
//   auto on|off          target N         stop            cruise N
//   hub N                limits LO HI     cal start|stop  model forget
//   rule station|split|trail on|off
//   wait station|switch SECONDS           gap CM
//   pair start|virtual|go|stop|off        two trains (coord::RunTrains): start (virtual: train B
//                                         imagined), go on / next step, both stand, end
//   size NOSE TAIL                        how far the train reaches from its sensor, cm
//   b <any of auto target stop cruise hub limits cal model size>    the same for train B
//   map clear            map freeze on|off
//   station X Y          station clear    (layout frame, cm)
//   rec start|stop       lapmark
//   layout load <text>   (the saved-layout text follows on the same line or
//                         after a newline)
struct Command {
  enum Type {
    NONE, AUTO, TARGET, STOP, CRUISE, HUB, LIMITS, CAL, MODEL_FORGET, RULE, WAIT, GAP,
    MAP_CLEAR, MAP_FREEZE, STATION_SET, STATION_CLEAR, REC, LAPMARK, LAYOUT_LOAD, PAIR, SIZE,
  };
  Type type = NONE;
  int a = 0, b = 0;      // numbers / on-off (1/0); RULE: 0 station 1 split 2 trail;
                         // WAIT: 0 station 1 switch; PAIR: 0 start 1 virtual 2 go 3 stop 4 off
  int train = 0;         // 1: "b ..."
  float x = 0, y = 0;    // STATION_SET
  std::string text;      // LAYOUT_LOAD
};

// False (cmd untouched except type NONE) for anything not understood or out of range.
bool parse_command(const std::string& line, Command* cmd);

}  // namespace tracking
