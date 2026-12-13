# Earlier single-servo tests

Before the [six-servo arm results](https://github.com/Jdowdy05/openxl330#results-on-a-six-servo-arm), we compared the two firmwares on a single XL330 driving a small pendulum (about 290 g). Both firmwares received the same commands. These tests used an earlier build of the PD controller, without gear-train compensation.

A joint is judged here on three properties:

- **Tracking fidelity:** the joint follows the shape of the trajectory, not just its end points.
- **Low lag:** commands take effect quickly, which leaves more room for outer control loops.
- **Stiffness against load:** the joint holds its position under gravity instead of sagging.

## Same commands, better tracking

The host streamed one chirp trajectory, `sin(t²)` rad for 6 s, at about 62 goals per second to both firmwares, with identical goal values and timing.

![Chirp trace: reference vs stock vs openxl330](https://raw.githubusercontent.com/Jdowdy05/openxl330/main/assets/perf/chirp-trace.png)

![RMS error, shape error after lag, and lag](https://raw.githubusercontent.com/Jdowdy05/openxl330/main/assets/perf/chirp-bars.png)

"Shape error after lag" is the RMS error left after shifting each response by its own best-fit delay. It measures how well the motion keeps the trajectory's shape, separately from how late it arrives.

## Faster steps, less sag

A single 20° step under gravity load illustrates the difference. Across all twelve ±10/20/45° steps and their returns, the 10–90% rise time was 60–104 ms for openxl330 and 105–136 ms for the stock firmware.

![20 degree step response](https://raw.githubusercontent.com/Jdowdy05/openxl330/main/assets/perf/step-20deg.png)

## Summary

| Test (one run each) | Stock firmware | openxl330 PD |
|---|---:|---:|
| Chirp, same goal stream: RMS error | 26.6° (P 400) / 21.9° (P 800) | **14.6°** |
| Chirp: shape error after lag | 6.9° / 7.5° | **1.9°** |
| Chirp: best-fit lag | 102 ms / 76 ms | **53 ms** |
| Steps ±10–45°: 10–90% rise | 105–136 ms | **60–104 ms** |
| Steps: mean gravity sag | 1.92° | **0.50°** |
| ±30° sweep: RMS error | 11.9° | **2.2°** |

## How we tested, and caveats

- **Sample size:** one XL330 unit with a pendulum load, and one run per condition.
- **Bus speed:** the stock firmware ran at 57,600 baud because its baud setting lives in its own non-volatile memory, which we did not change. openxl330 ran at 3 Mbaud but replayed the identical goal timeline the stock run received, so the command rate and values were the same.
- **Stock telemetry timing:** stock telemetry is timestamped when the host read returns, and at 57,600 baud that read takes several milliseconds. The stock lag is therefore overstated by a few ms, and stock step timing is resolved only to about 25 ms.
- **Step and sweep tests:** in the step and ±30° sweep tests, openxl330 generated its trajectory on board while the stock firmware received goals streamed at about 40 Hz. The sweep gap is therefore partly a command-rate effect. The chirp test above is the like-for-like comparison.
- **Firmware version:** these measurements used an earlier build of the PD controller, without gear-train compensation, with gains Kp 3.42 / Kd 0.086 (the same as 0.3.x's Kp 1.71 / Kd 0.043, the default gains without compensation). The released firmware adds that compensation.
- **Energy:** at stock-matched stiffness openxl330 rises about 25% faster but uses about 20% more energy over the move set; stiffer tunes trade more energy for speed. Energy is V·|duty|·|I| sampled at about 32–40 Hz, which is coarse.
- **No guarantee:** your servo, load, wiring and gains will give different numbers.

The plots were made from the raw recordings of these runs.
