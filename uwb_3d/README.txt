UWB 4-anchor 3D firmware - improved build
=========================================

There are now two independent test setups. Do not mix the distance-test
firmware with the four-anchor calibration firmware.

TEST 1 - DISTANCE ACCURACY (two modules)
- test_1_distance_500_samples/distance_test_tag/distance_test_tag.ino:
  initiator; completes DS-TWR, independently calculates range, and summarizes
  500 valid results.
- test_1_distance_500_samples/distance_test_anchor/distance_test_anchor.ino:
  responder; completes DS-TWR calculation and sends its result to the Tag.
  Flash to the second module (fixed ID A1).

Flash only these two sketches for Test 1. Start the Anchor first, then the Tag.
At 115200 baud, send `m 0.5` in the Tag Serial Monitor for the first 0.5 m
position; then move a module by 0.5 m and send `m 1.0`, continuing in 0.5 m
steps. Keep the modules stationary for each measurement run. A run ends after
500 valid samples or 1200 attempts; the summary marks a run incomplete if it
could not collect 500 valid samples.
Each exchange is Poll, Response, Final, followed by an Anchor result report.
The Tag computes distance from timestamps independently of the Anchor's
reported distance. The Tag Serial Monitor prints and summarizes the two result
streams separately; the Anchor Serial Monitor prints its own result for every
completed exchange. Test 1 uses DS-TWR and does not require clock
synchronization or a shared clock.

TEST 2 - FOUR-ANCHOR 3D CALIBRATION (four modules)
- anchor_A0_3D/anchor_A0_3D.ino: master; calculates and prints coordinates.
- anchor_A1_3D/anchor_A1_3D.ino: measures A1-A2 and A1-A3.
- anchor_A2_3D/anchor_A2_3D.ino: measures A2-A3.
- anchor_A3_3D/anchor_A3_3D.ino: responder for peer ranging.

Flash these four sketches to their matching boards. Start in order A3, A2, A1,
then A0. Watch A0's Serial Monitor for the four coordinates and six measured /
reconstructed pair distances with their errors. The tag_3D sketch is optional
and is only needed afterward to estimate a Tag position.
This four-anchor firmware is a separate setup and is unchanged by the
standalone Test 1 DS-TWR implementation.

Improvements:
- Anchor-pair calibration collects up to 60 valid samples, requires at least
  45 inliers, permits up to 180 attempts, and rejects results with standard
  deviation above 0.06 m. Failed quality checks are not stored as distances.
- After A0 completes 3D calibration, its Serial Monitor prints the coordinates
  for A0-A3 and all six pair distances with measured, reconstructed, and signed
  prediction error values (`predicted - measured`).
- On the tag, per-anchor distances and 3D positions use adaptive exponential
  smoothing. Small changes are smoothed more; larger changes increase the
  update weight to reduce lag while the tag is moving.
- The tag prints a labeled measurement-error table to its Serial Monitor. Per
  anchor, it shows raw and filtered distance, their absolute difference, and
  peak-to-peak range and standard deviation over the last 10 valid measurements.
  The position section shows raw/filtered XYZ and their per-axis and 3D
  differences. `N/A` means there is not enough valid data. These are internal
  measurement/filter differences, not true positioning error; true error needs
  a known reference position, which is not configured in this firmware.
- In the tag Serial Monitor (115200 baud), send `r` to broadcast a coordinate
  reset request. The tag retries until all four anchors acknowledge (or reports
  which ACKs are missing). Repeated copies carry one request ID, so anchors
  clear their RAM calibration data only once per command. A2 and A1 stagger
  their pair measurements, then A0 recalibrates and resumes beacons.
- Send `c` from the tag to request the current anchor configuration again.

For Test 2, reset uses the UWB radio network, so upload the matching calibration
firmware to all four anchors and the optional 3D Tag. Distances and calibration
data remain in RAM and are re-measured after power cycling as before.

The sketches require the same Arduino ESP32 core and Makerfabs `dw3000.h`
library as the original firmware. Compile each sketch for the board and library
version used by the project before flashing; hardware ranging behavior should
also be verified at the installation site.
