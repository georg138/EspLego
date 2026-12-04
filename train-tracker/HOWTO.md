# How to: teach the tracker a new layout

The tracker learns the layout from the train's gyro alone: it recognises
curves, counts track pieces, times the straights and recognises switches.
It has no markers, so the layout has to stay within the geometry it knows.
Details of how each step works are in the [README](README.md).

## 1. Build the layout

### Allowed

| Piece | Notes |
|---|---|
| LEGO straight, 16 studs (12.8 cm) | Lengths are rounded to whole pieces. |
| LEGO R40 curve, 22.5° | Radius 32 cm. |
| BlueBrixx R56 curve, 22.5° | Radius 44.8 cm. |
| LEGO manual switch (32 studs) | Its branch is an R40 S-bend, 22.5° net. Usually followed by an R40 piece that straightens the branch. |

- **Any closed loop** built from these pieces: ovals, loops with S-curves,
  curves in both directions.
- **Several loops joined by switches**, for example a figure 8 made of two loops
  joined points to points, or a passing loop beside a main line. Each route the
  train can drive round and round is learned as a lap of its own.
- **Curves turning opposite ways directly after one another** (S-curves) with no
  straight between them.
- **Curves turning the same way** directly after one another are fine if they
  all have the same radius. They count as one longer curve.

### Avoid (drawn wrong)

- **R40 and R56 in one continuous curve.** Each curve gets one radius. Put at
  least one straight piece between them.
- **Other pieces**: other radii (R72, R88, R104, …), half curves or half
  straights, flexible track. They come out as the nearest whole R40/R56/straight.
- **Parallel tracks closer than about 25 cm.** Track the tracker has not learned
  yet is drawn by dead reckoning, which can't tell them apart.
- **More than 6 different routes.** Only 6 are kept.

### Not supported

- **Dead ends and anything where the train reverses** (sidings with buffer stops,
  wyes, shunting). The tracker assumes it always moves forwards. After
  reversing it gets lost until the next curves place it again.
- **Hills and ramps.** The tracker must stay level. A slope tilts the gyro's
  axis and distorts the angles.
- **Crossings, reversing loops and switch ladders** (several switches in a row)
  have not been tested.

## 2. Mount and start

1. Mount the CoreS3 flat and **stiff** on a car. Tape or clamp it, don't use
   anything springy. Screen up or down are both fine.
2. Park the train with the motors off for at least a second. The gyro
   calibrates itself whenever the train stands still.
3. On **REC**, press **RESET** to forget the previous layout. Optionally start
   a recording, so you can replay and check the run later.

## 3. Drive it in

1. **Drive at a steady speed, at least about 0.3 m/s.** Straights are measured as
   time × speed, so speed changes within a lap make straights come out wrong.
2. **Drive each route at least twice in a row.** The first lap that repeats
   appears on **MAP** (header `x2`, `x3`, …). Check its shape and the `gap` in
   the footer: 0 cm means the lap closes exactly.
3. **Set the switches and drive the next route twice.** A route is added to the
   layout through curves it shares with routes already learned (at least 2 in a
   row). On a figure 8, drive one lap that goes through both loops (switching
   every lap) early. That lap links the two loops.
4. **Watch MAP while driving.** Track it doesn't know yet is drawn as thin lines
   from the moment the train leaves the known track (header `new track`). The
   thin lines are only a preview and can be 10–25 cm off. They are replaced by
   the real pieces once a lap through that track has been driven twice.
5. **Done** when MAP shows every route and no grey stubs. A grey stub is a
   switch exit no learned route has driven yet. From then on, the header `on
   track` means the train is located on the layout, however the switches are set.

## 4. Keep it

- The layout is saved to the SD card after every change and loaded again
  after sleep or a reboot. MAP shows it at once, with the header
  `finding...` until the train has been located, usually within a curve or two.
  The train can be put down anywhere, facing either way.
- Once the layout is complete, press **FREEZE** on MAP (top right). The layout
  then stays exactly as it is: laps no longer change it and no new track is
  drawn. The train is assumed to always be on it, and the dot shows the best
  guess (a ring while it is still finding the train). Press it again to unfreeze.
- **RESET** on REC forgets the layout and unfreezes. Do that after rebuilding
  the track. If you forget, MAP will say `layout changed? RESET` once two laps
  in a row don't fit the saved layout (not while frozen).
- With the layout frozen, a replay started on REC runs on the frozen layout.
  It's a quick way to check how well the train is located.

## 5. If it looks wrong

- **A straight one piece too long or too short, or two swapped:** straights
  beside R40 pieces and switches are only accurate to about ±1 piece. The lap
  total is still right.
- **A curve with the wrong radius colour:** the first curves of a run, before
  the train has driven both R40 and R56, can be tagged wrong. Keep driving; the
  map is rebuilt after every lap.
- **A loop that never joins the rest:** it shares fewer than 2 curves with the
  routes already learned. Drive a lap that goes from it into the known track
  and back.
- **Another train, or a very different speed:** the straight-length factor
  (×1.12) was measured on one train. Straights may come out a piece off.
