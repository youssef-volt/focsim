<p align="center">
  <img src="docs/hero.svg" alt="focsim: design a field-oriented-control current loop and a speed loop" width="880">
</p>

<p align="center">
  <a href="demo/index.html"><b>Interactive demo</b></a> &nbsp;·&nbsp;
  <a href="results/design.md">Design report</a> &nbsp;·&nbsp;
  <a href="#method">Method</a> &nbsp;·&nbsp;
  <a href="#limits">Limits</a> &nbsp;·&nbsp;
  <a href="#reproduce-it">Reproduce it</a>
</p>

<p align="center">
  <img alt="python" src="https://img.shields.io/badge/python-3.10%2B-0b7285?style=flat-square">
  <img alt="deps" src="https://img.shields.io/badge/deps-numpy%20%C2%B7%20matplotlib-0b7285?style=flat-square">
  <img alt="simulated" src="https://img.shields.io/badge/all%20numbers-simulated-b45309?style=flat-square">
  <img alt="data" src="https://img.shields.io/badge/third--party%20data-none-1f6f43?style=flat-square">
  <img alt="code licence" src="https://img.shields.io/badge/code%20licence-MIT-1f6f43?style=flat-square">
  <img alt="ci" src="https://github.com/youssef-volt/focsim/actions/workflows/ci.yml/badge.svg">
</p>

**Size the current loop and the speed loop of a field-oriented drive, and see what the transport delay and the voltage limit actually cost you.**

The textbook design gives a current loop with a 90 degree phase margin. Put that design into a real digital loop, where the voltage computed in one control period is applied a period or two later, and the same gains come back with 54 degrees of margin and 31% overshoot. focsim prints both numbers, side by side, for the same gains.

Everything here is a simulation. No motor, drive or bench was involved, and the three motor parameter sets are examples written down for the tool, not datasheet values for a product. Do not quote a number from this page as a measurement.

|  |  |
|---|---|
| **Design** | zero cancellation: `Kp = L*wc`, `Ki = R*wc` for the current loop, `Kp = J*ws/kt`, `Ki = B*ws/kt` for the speed loop |
| **Model** | winding `1/(L s + R)`, back-EMF, voltage limit `Vdc/sqrt(3)`, current limit, inertia and friction, load torque |
| **Runs at** | 20 kHz control rate, speed loop at 2 kHz, two control periods of transport delay |
| **Reports** | gains, phase margin with and without the delay, simulated rise time, overshoot, settling, load dip, and the highest bandwidth that stays under 10% overshoot |

## Run it

```bash
pip install numpy matplotlib
python3 -m focsim design --rate-sweep      # a current loop designed at each switching rate, with its phase margin
python3 tests/test_focsim.py
```

## The demo

`demo/index.html` is one self-contained page: no server, no build step, no network calls. Move the bandwidth slider and watch the step response ring; change the delay and watch the margin collapse; load the motor and see the dip.

<p align="center">
  <a href="demo/index.html"><img src="results/demo_screenshot.png" alt="focsim demo: bandwidth, delay and load sliders, a current step and a speed step, and the design table" width="640"></a>
</p>

The page also carries the number the Limits section used to only admit: the d-axis current, computed
in the browser by `demo/coupling.js` with the same coupled model as `focsim/coupling.py`. The card
reads `12.1 to 0.0 A` for the 2207 at a 1 kHz loop, without d-axis control and then with the
feedforward, and a slider walks the electrical frequency up to the bus ceiling: at 30% of the
ceiling the card falls to `4.9 to 0.0 A`, and the note under the sliders prints the analytic
`we L iq / R` for the same point. The browser model uses the same back-EMF convention as the
package - `ke` per mechanical rad/s, so `ke * we / p` at an electrical frequency - and
`tools/parity_check.py` compares it against `coupling.py` at six operating points rather than
trusting that it does.

The page runs `demo/engine.js`, which is the same discrete loop the Python package runs. `tools/parity_check.py` runs both on five parameter sets and compares rise time, overshoot and final value; the worst relative difference is about 1e-13, so the page cannot drift away from the CLI.

The picture above is a capture of that page and `tools/make_screenshot.py` is what takes it, with
headless Chrome. Run it after any change to the page: the page and the package are held together by
the parity check, but the image in this README is only held to the page by that command, and until
this was written the command did not exist here at all.

## Results

<p align="center">
  <img src="results/current_loop.png" alt="loop gain and phase with and without the delay, and step responses for the three example motors" width="880">
</p>

The left column is the loop gain of the 1 kHz design, solid with the delay and dashed without it. The right column is the simulated step for each motor at its own design bandwidth. The 2207 gets to 5 A in 100 us and then overshoots to 6.5 A: 31% overshoot, from a design that has a 90 degree margin on paper.

<p align="center">
  <img src="results/bandwidth_sweep.png" alt="phase margin and simulated overshoot against current-loop bandwidth" width="880">
</p>

One motor, one delay, swept over bandwidth. The margin falls almost linearly with bandwidth, because the delay contributes phase proportional to frequency: 65 degrees at 700 Hz, 54 at 1 kHz, 36 at 1.5 kHz, and none left at 2.5 kHz. The overshoot follows the margin down and then falls off a cliff: 8% at 700 Hz, 31% at 1 kHz, 281% at 2 kHz. For this motor and this delay, 700 Hz is the last design that stays under 10%.

### What the control rate costs

That 700 Hz is a 20 kHz loop's number. The delay is two *control periods*, not 100 us, so a cheaper drive closing the same design at 5 kHz waits four times as long and pays four times the phase. `python3 -m focsim design --rate-sweep` walks the pair on the 2207 at the same 10% overshoot limit:

```bash
python3 -m focsim design --rate-sweep
```
```
| control rate | delay | max bandwidth at 10% overshoot | margin there | bw x delay |
| --- | --- | --- | --- | --- |
| 20.0 kHz | 100 us | 700 Hz | 64.8 deg | 0.070 |
| 10.0 kHz | 200 us | 350 Hz | 64.8 deg | 0.070 |
| 5.0 kHz | 400 us | 150 Hz | 68.4 deg | 0.060 |
| 2.5 kHz | 800 us | 100 Hz | 61.2 deg | 0.080 |
```

Halving the control rate roughly halves the loop you can close: 700, 350, 150, 100 Hz. The margin at
the ceiling barely moves, so the ceiling is where `bw x Td` reaches about 0.07 - a property of the
delay rather than of the motor - and the design rule that falls out of it is `bw_max ~ 0.07 / Td`.

Two caveats, both of them in the numbers. The sweep uses the design table's own 50 Hz bandwidth grid,
so the top row is exactly the 700 Hz found above; on a 5 Hz grid the four rows read 720, 370, 190 and
100 Hz, and the product drifts up from 0.072 to 0.080 because the zero-order hold adds half a control
period of lag on top of the transport delay. The 5 kHz row is grid-limited: on that grid the next
candidate is 200 Hz, which does fail, and the fine grid finds 190.

Bandwidth is not the only thing the delay buys. The peak current a clamp cannot prevent is
`vmax Td / L`, which is 21.6 A at 100 us of delay and 172 A at 800 us for this motor: on a 10 A drive
the slow loop cannot hold a current limit at all, because the winding integrates the full rail for
the whole delay before the controller sees the current. `sim.unavoidable_overshoot_a` is the function
that returns it.

<p align="center">
  <img src="results/windup.png" alt="left: the 20 A step into the voltage limit under three integrator strategies; right: the integrator state, which winds up to 3.6 A with no anti-windup, stays clamped under conditional integration, and tracks the applied voltage under back-calculation" width="880">
</p>

A 20 A step on a small 8.5 V bus asks for more volts than the drive has, for the first fraction of a
millisecond. Three answers to that nonlinearity, measured on the same step:

| what the integrator does when the voltage saturates | overshoot | settling to 2% |
| --- | --- | --- |
| nothing | 25.3% | 1.30 ms |
| conditional integration (stop charging) | 0.0% | 1.45 ms |
| back-calculation, tracking time constant `Kp/Ki` | 13.5% | 0.95 ms |

Conditional integration is the textbook answer and it is the one that overshoots least, but it is
also the slowest to settle, because the integrator has to unwind the whole way back at the error's
own rate. Back-calculation tracks the integrator to the voltage actually applied instead, and pays
for its 0.95 ms with 13.5% overshoot. Which of the two you want is a choice about overshoot against
settling, not a right answer.

The tracking time constant is the knob that moves you along that trade:

| `Tt` as a multiple of `Kp/Ki` | overshoot | settling |
| --- | --- | --- |
| 0.1 | 0.0% | 1.50 ms |
| 0.25 | 0.0% | 1.45 ms |
| 0.5 | 6.0% | 1.00 ms |
| 1 | 13.5% | 0.95 ms |
| 2 | 18.8% | 1.20 ms |
| 4 | 22.2% | 1.25 ms |

Short tracking is conditional integration in disguise, long tracking is no anti-windup at all, and
the fastest settling sits at `Tt = Kp/Ki`, which is the electrical time constant. `python3 -m focsim
report` writes the three traces and the sweep to `results/windup.json`.

### Whether the bus has the volts the design assumed

Every loop in this repository is designed at one bandwidth on one bus. The gains are a ratio of volts
to amps, so nothing in them knows how much bus is behind them: a PI with `Kp = L*wc` asks for
`L*wc*i_ref` volts the moment the reference steps, on top of the `R*i_ref + ke*wm` it needs to hold
it. Whether the bus has that sum is not a tuning question, and it decides whether the bandwidth in the
design is a number the winding ever sees.

`focsim bus` does that arithmetic for the three example motors, then runs the same gains on a bus that
has sagged:

```bash
python3 -m focsim bus
```

```
| motor | bus | vmax | volts to hold the reference | volts to swing it | together | share of vmax |
| --- | --- | --- | --- | --- | --- | --- |
| 2207 drone motor (drivetrain-scale) | 16.8 V | 9.7 V | 0.60 V | 0.99 V | 1.59 V | 16% |
| 5065 hub motor (small vehicle) | 48.0 V | 27.7 V | 0.25 V | 2.64 V | 2.89 V | 10% |
| small servo motor (high resistance) | 12.0 V | 6.9 V | 4.00 V | 5.50 V | 9.50 V | 137% |

The same 700 Hz loop on each example motor at its own bus, stepping to 5.0 A: the voltage a PI with Kp = L*wc asks for is the steady value plus one proportional kick, and whether the bus has it is not a matter of tuning. The small servo motor (high resistance) is the only one where it does not: 137% of vmax before the current moves at all, so its loop is voltage-bound from the start and the 700 Hz in its design is a number the winding never sees. The other two are at 10% and 16% of vmax, which is what a loop designed with headroom looks like.

| bus | vmax | headroom over what the step needs | 10-90% rise | peak current | settles at |
| --- | --- | --- | --- | --- | --- |
| 12.0 V | 6.9 V | -2.6 V | 600 us | 5.00 A | 5.00 A |
| 10.2 V | 5.9 V | -3.6 V | 700 us | 5.00 A | 5.00 A |
| 8.4 V | 4.8 V | -4.6 V | 750 us | 5.00 A | 5.00 A |
| 6.0 V | 3.5 V | -6.0 V | never | 4.33 A | 4.33 A |

Current loop 700 Hz stepping to 5.0 A, gains designed once at the motor's own bus and never changed. That step needs 4.00 V to hold and 5.50 V to swing, 9.50 V together, against 6.9 V of vmax at 12.0 V of bus - 137% of vmax before the current moves. The swing is what the rise time pays: 600 us here against the 500 us a 700 Hz loop implies, because the PI saturates and the winding ramps at vmax/L. The steady value is what the reference pays: at 6.0 V of bus the loop settles at 4.33 A, 670 mA short, and never reaches 90% of the reference at all. The gains are a ratio of volts to amps and nothing in them knows how much bus is behind them.
```

### What a gain schedule buys when the bus sags

The section above is one design run on a bus that has sagged, and it ends by noting that nothing here
adapts. The usual fix is a gain schedule: measure the bus, redesign the gains at the volts you
actually have. `adapt` measures what that buys, and the answer is narrower than the name suggests.
The design rule is `Kp = L*wc` and `Ki = R*wc`, and neither mentions the bus; what the bus decides is
whether the loop can deliver what those gains ask for. A step of `i_ref` needs `L*wc*i_ref` volts on
top of `R*i + ke*wm`, so the highest bandwidth a bus can fund has a closed form, and the schedule is
that bandwidth - never more than the design asked for.

```bash
python3 -m focsim adapt
```

```
Current loop designed at 700 Hz on servo-small, then run on each bus voltage. Fixed is the 700 Hz
design everywhere; scheduled is the same rule with the highest bandwidth that bus can fund, never
more than the design asked for.

The design, unchanged, on each bus:

| bus | bandwidth | rise | overshoot | steady error |
| --- | --- | --- | --- | --- |
| 6 V | 700 Hz | 700 us | 0.0% | -0.000 A |
| 9 V | 700 Hz | 200 us | 7.9% | -0.000 A |
| 12 V | 700 Hz | 200 us | 7.9% | -0.000 A |
| 15 V | 700 Hz | 200 us | 7.9% | -0.000 A |

The design made at that bus:

| bus | bandwidth | rise | overshoot | steady error |
| --- | --- | --- | --- | --- |
| 6 V | 255 Hz | 1100 us | 0.0% | -0.000 A |
| 9 V | 637 Hz | 200 us | 3.6% | -0.000 A |
| 12 V | 700 Hz | 200 us | 7.9% | -0.000 A |
| 15 V | 700 Hz | 200 us | 7.9% | -0.000 A |
```

The schedule does not recover the volts, and at the worst bus it is slower than the design it
replaced: at 6 V the fixed 700 Hz loop rises in 700 us and the 255 Hz scheduled loop takes 1100 us,
because the fixed gains spend every volt the bus has on getting there and the scheduled ones
deliberately do not. What the schedule actually buys is visible at 9 V - the same 200 us rise with
less than half the overshoot, 3.6% against 7.9% - so it spends headroom on damping instead of on
speed, and it turns a loop whose behaviour depends on a number nobody measured into one that behaves
as designed at a lower bandwidth. That is worth having and it is not the same thing as the original
design working.

What the table cannot say is anything about a real bus. It holds the winding's R and L fixed at the
model's values, which is what the schedule is computed from, so a motor whose resistance rises 30%
when hot would be scheduled from a number that is 30% wrong. The step is a step: a real bus sags
under the load the loop itself draws, and there is no source impedance here, so the 6 V row is a bus
that stays at 6 V. And the schedule needs the bus voltage measured, which is a sensor this package
does not model.

### What a hot winding does to the same loop

The schedule above assumes the winding's resistance is a number you know. It is a number that moves:
copper's coefficient is about 0.39% per kelvin, so a winding at 120 C has 39% more resistance than the
one the parameters were written on at 20 C. The design rule's integral gain is `Ki = R*wc`, so a cold
design on a hot winding has an integral that is 39% slow, while `Kp = L*wc` does not contain R at all.
`adapt --hot` runs both: the cold gains on the hot winding, and the same rule redesigned at that
temperature's resistance.

```bash
python3 -m focsim adapt --hot --speed-rpm 2000
python3 -m focsim winding --motor servo-small   # how long a current can be held before the limit
python3 -m focsim encoder --motor servo-small   # what the encoder's resolution costs the speed
```

```
Current loop designed at 700 Hz on the winding at 20 C, then run on the same winding at 20, 80, 120
C. Cold gains are the design's, unchanged; hot gains are the same rule at that temperature's
resistance. Copper is assumed at 0.0039 per K and the magnets at -0.0012 per K, both handbook
numbers rather than measurements.

| winding | R | Ke | volts needed | bus funds | rise, cold gains | rise, hot gains |
| --- | --- | --- | --- | --- | --- | --- |
| 20 C | 800.0 mOhm | 1.00x | 12.0 V | 53 Hz | 750 us | 750 us |
| 80 C | 987.2 mOhm | 0.93x | 12.8 V | nothing | 1050 us | 950 us |
| 120 C | 1112.0 mOhm | 0.88x | 13.3 V | nothing | not within 6 ms | not within 6 ms |
```

Heat is two effects pulling opposite ways, and the table runs at 2000 rpm because at standstill the
second one is invisible. The resistance rises, which costs volts and slows the integral. The magnets
weaken, which *reduces* the back-EMF the loop has to overcome, and at speed that is worth more than
the resistance costs. Set the magnet coefficient to zero and the same run asks 13.6 V at 120 C instead
of 13.3 V, and at 80 C its rise time goes from 1050 us to 1550 us: the weaker magnets hand the loop
back a third of the volts the resistance took. Heat is therefore not simply bad for a current loop -
it is bad for the integral and good for the headroom, and which one wins depends on the speed.

The bus column is a loop that is already out of volts. At 2000 rpm this motor's bus has 0.4 V of room
at 20 C, which funds 53 Hz of bandwidth against the 700 Hz the design asks for, and by 80 C the room
is negative: the bus funds nothing at all, and no gain schedule can change that. At 120 C the step
does not reach 90% inside the 6 ms window on either model. Redesigning at the hot resistance still
helps where there is room to help - at 80 C it is worth 100 us, 950 against 1050 - but the honest
reading of this table is that a current loop's thermal problem at speed is a voltage problem, and the
schedule is the smaller half of it.

What the table cannot say by itself is how a winding reaches 120 C, which is what a duty cycle asks:
the temperatures are inputs, and the coefficient is a handbook number for copper. `winding` below turns
a held current into a temperature and a time. What it still cannot say is what the temperature is while
the drive runs: nothing here reads R or fits a temperature in the loop, the resistance is assumed
uniform - one hot winding, not a hot spot in the end turns - a real motor's magnets weaken as it heats,
which pulls `ke` down and moves the answer the other way, and the bus is assumed to hold its voltage
while the current rises.

### How long a current can be held before the winding is that hot

`winding` is a lumped thermal model of the same winding: copper loss `i^2 R(T)` is the only heat
source, one thermal resistance to ambient and one thermal capacity, and R rising at copper's own
coefficient, `1 + 0.0039 (T - 20)`, which is 1.43 times cold at 130 C. The two thermal parameters are
assumed per motor, not measured, and the limit is an insulation class, not a measurement: 130 C is
class B.

```bash
python3 -m focsim winding --motor servo-small --currents 2 5 10 20 30
```

| motor | current (A) | time to 130 C | R ratio at 130 C | R*i at 130 C, of vmax | bandwidth that fits there (Hz) | 700 Hz design funded |
| --- | ---: | --- | ---: | --- | ---: | --- |
| servo-small | 2 | never, settles at 46 C | 1.43 | 2.29 of 6.93 | 1478 | yes |
| servo-small | 5 | 172 s | 1.43 | 5.72 of 6.93 | 154 | no |
| servo-small | 10 | 30 s | 1.43 | 11.43 of 6.93 | 0 | no |
| servo-small | 20 | 7 s | 1.43 | 22.86 of 6.93 | 0 | no |
| servo-small | 30 | 4 s | 1.43 | 34.30 of 6.93 | 0 | no |
| 2207-drone | 2 | never, settles at 27 C | 1.43 | 0.34 of 9.70 | 16546 | yes |
| 2207-drone | 5 | never, settles at 36 C | 1.43 | 0.86 of 9.70 | 6254 | yes |
| 2207-drone | 10 | never, settles at 76 C | 1.43 | 1.71 of 9.70 | 2824 | yes |
| 2207-drone | 20 | 108 s | 1.43 | 3.43 of 9.70 | 1109 | yes |
| 2207-drone | 30 | 40 s | 1.43 | 5.14 of 9.70 | 537 | no |
| 5065-hub | 2 | never, settles at 25 C | 1.43 | 0.14 of 27.71 | 18283 | yes |
| 5065-hub | 5 | never, settles at 27 C | 1.43 | 0.36 of 27.71 | 7256 | yes |
| 5065-hub | 10 | never, settles at 33 C | 1.43 | 0.71 of 27.71 | 3581 | yes |
| 5065-hub | 20 | never, settles at 60 C | 1.43 | 1.43 of 27.71 | 1743 | yes |
| 5065-hub | 30 | never, settles at 118 C | 1.43 | 2.14 of 27.71 | 1130 | yes |

Three readings. The first is that the servo's 5 A reference is not a rating: 172 s to class B, and by
then the 700 Hz design is not funded, 154 Hz is. Its voltage problem arrives before its thermal one -
at 130 C the steady term alone is 5.72 of its 6.93 V, so there is no room left for the transient term
the design rule also asks for. The second is that the 5065 hub is not thermally limited anywhere on
this list: 30 A settles at 118 C, under the limit, and it is still funded at 20 A. The third is the
drone motor's shape - 10 A forever at 76 C, 20 A for 108 s, 30 A for 40 s - which is what those
motors are actually asked for.

The check that matters is that heat and resistance are the same feedback: at 130 C the winding has
1.43 times the cold resistance, so a held current needs 43% more volts and dissipates 43% more heat
than it would cold. That is why the time to limit falls faster than `1/i^2` - 20 A to 30 A on the
drone motor is 2.25 times the loss but 2.7 times shorter to the limit.

None of this is in the loop. The drive still runs one gain set, the temperature is computed from a
duty rather than measured, and nothing derates or protects the current on the way to 130 C: the
current limit section below bounds the current, not the heat it makes.

### A current limit on the current, and what it cannot do

Everything above limits the *reference*. A drive that has to keep the current inside a rating clamps
the current instead: `sim_current_step(..., current_limit_a=10)` holds the voltage at the value that
sustains the limit as soon as the measured current passes it. On the same step, with back-calculation
and the same 4.9 V rail:

| | peak current | settles at |
| --- | --- | --- |
| reference limited to 20 A, no clamp | 22.7 A | 20.0 A |
| current clamped at 10 A | 19.9 A | 10.0 A |

The clamp cuts the peak by 12% and then holds the current where it was asked to. It cannot do better
than that, and the reason is a number rather than a tuning problem: with the voltage at the rail for
the transport delay, the winding integrates `vmax * Td / L`, which here is `4.9 V * 100 us / 45 uH =
10.9 A`. No controller can keep the peak below the limit plus that, so the best possible peak on this
step is 20.9 A, and the measured 19.9 A is inside it.

The right-hand panel shows the other consequence: the integrator winds up to 4.5 A, because the
reference is 20 A and the clamp makes it unreachable. Anti-windup cannot help with a permanent error;
that one needs the reference itself limited, which is what the speed loop in the cascade section does.

<p align="center">
  <img src="results/speed_loop.png" alt="speed step to 100 rad/s with a load step, and the current command during it" width="880">
</p>

The speed loop sits ten times slower than the current loop. It reaches 100 rad/s, then a 0.02 N m load step costs 6.4% of speed and is recovered. The current command shows the 10 A limit during the launch, and the small extra current the load needs afterwards.

### What the ten-to-one rule is worth

The rule is worth a number rather than a convention, so `python3 -m focsim cascade` sweeps it on the
2207 at a 1 kHz current loop. The margin comes from the linear model, where the inner loop is a
first-order lag; the step and the load dip come from the same cascade simulation as above.

| current : speed | speed loop | phase margin | step overshoot | load dip | peak current |
| --- | --- | --- | --- | --- | --- |
| 1 : 1 | 1000 Hz | 23.5 deg | 4.1% | 2.5% | 13.1 A |
| 2 : 1 | 500 Hz | 49.1 deg | 3.4% | 2.4% | 13.1 A |
| 3 : 1 | 333 Hz | 60.9 deg | 1.8% | 2.5% | 13.1 A |
| 5 : 1 | 200 Hz | 71.8 deg | 0.4% | 3.3% | 13.1 A |
| 10 : 1 | 100 Hz | 80.7 deg | 0.0% | 6.4% | 13.1 A |
| 20 : 1 | 50 Hz | 85.3 deg | 0.0% | 12.7% | 13.1 A |

Two things in that table are worth reading twice. The margin falls steadily as the loops approach
each other, 81 degrees at the design rule and 24 at parity, which is the interaction the rule exists
to avoid. The time domain barely shows it: the step overshoot *improves* as the speed loop gets
faster, and the load dip improves too, because a faster outer loop rejects a disturbance sooner. On
this plant the penalty for a close ratio is margin you are spending, not behaviour you can see, and
the visible cost of the ten-to-one rule is load rejection: 12.7% of speed lost at 20:1 against 2.4%
at 2:1.

The last column is a separate finding. The current limit is applied to the reference, so every ratio
peaks at 13.1 A against a 10 A reference: the loop overshoots the limit it was given, and a drive
that needs the limit respected has to clamp the current itself, not the command.

### A step the current limit does not reach, which is the one that shows the ratio

That step is a current-limited one at every ratio, so what the table above measures is a saturated
loop's response and not the linear one its margin describes. Step the reference by a hundredth of a
radian instead - small enough that nothing clips - and the picture is not the same one.

`python3 -m focsim cascade --small-step`

The first thing it prints is the inner loop itself, the way it is actually clocked (sampled, held for
the period, applied a couple of samples late) beside the first-order lag the margin assumes:

```
| frequency | as it is clocked: gain | phase | a first-order lag: gain | phase |
| ---: | ---: | ---: | ---: | ---: |
| 0.10x the bandwidth (100 Hz) | 1.001 | -5.7 deg | 0.995 | -5.7 deg |
| 0.50x the bandwidth (500 Hz) | 1.059 | -28.5 deg | 0.894 | -26.6 deg |
| 1.00x the bandwidth (1000 Hz) | 1.307 | -63.0 deg | 0.707 | -45.0 deg |
| 1.50x the bandwidth (1500 Hz) | 1.598 | -117.2 deg | 0.555 | -56.3 deg |
| 2.00x the bandwidth (2000 Hz) | 1.174 | -178.5 deg | 0.447 | -63.4 deg |
| 3.00x the bandwidth (3000 Hz) | 0.471 | 116.2 deg | 0.316 | -71.6 deg |
```

The clocked loop peaks at 1.598 just above its own crossover, where the lag is already down to 0.555,
and its phase there is -117 degrees against the lag's -56. That peak is the difference the outer loop
sees, and it is why the margin the table above reports is not the whole story:

```
| current : speed | speed loop | phase margin | overshoot of a 1 rad/s step | peak | error sign changes | settling | peak current |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 : 1 | 1000 Hz | 23.5 deg | 218.84% | 3.19x | 68 | 11.25 ms | 12.06 A |
| 2 : 1 | 500 Hz | 49.1 deg | 67.01% | 1.67x | 12 | 3.80 ms | 3.53 A |
| 3 : 1 | 333 Hz | 60.9 deg | 24.25% | 1.24x | 8 | 2.90 ms | 2.35 A |
| 5 : 1 | 200 Hz | 71.8 deg | 4.46% | 1.04x | 4 | 2.50 ms | 1.41 A |
| 10 : 1 | 100 Hz | 80.7 deg | 0.00% | 1.00x | 0 | 4.70 ms | 0.71 A |
| 20 : 1 | 50 Hz | 85.3 deg | 0.00% | 1.00x | 0 | 11.15 ms | 0.35 A |
```

At parity the loop rings: 219% overshoot, a peak at 3.19 times the step, 68 sign changes of the error
before it settles in 11 ms. At 2:1 it still overshoots 67%, at 3:1 24%, at 5:1 4.5%, and at 10:1 it
does not overshoot at all. That response is a property of the loop and not of the step size: the same
run at a hundredth of the reference gives the same 218.84% and the same 68 sign changes with a peak
current of 0.12 A, which is nowhere near the limit, so nothing in it is clipping. The paragraph above
said the penalty for a close ratio is margin you are spending rather than behaviour you can see. It is
not: the behaviour is there, at 1.5 kHz, which is where the clocked inner loop peaks, and the
hundred-radian step hid it behind the current limit.

So the ten-to-one rule buys the absence of that ring rather than a number in a margin column, and it
buys it at about 5:1 rather than at 2:1. The load rejection the paragraph above measures is the other
side of the same trade and is unchanged.

What this does not do. The margin column is still a continuous speed loop around a sampled inner one,
so it is a hybrid and its number is the first-order model's, unchanged; the speed loop's own sampling
would cost more margin at a close ratio, not less, so the honest reading of the margin column at 1:1
is that it is optimistic. The ring is measured, not predicted by that column.

## Design table

| motor | R (mOhm) | L (uH) | ke | Vdc | bw | Kp | Ki | PM ideal | PM with delay | rise | overshoot | max bw under 10% |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 2207 drone motor | 120 | 45 | 0.0058 | 17 | 1000 Hz | 0.2827 | 754.0 | 90.0 deg | 54.0 deg | 100 us | 31.5% | 700 Hz |
| 5065 hub motor | 50 | 120 | 0.0200 | 48 | 800 Hz | 0.6032 | 251.3 | 90.0 deg | 61.2 deg | 150 us | 14.8% | 700 Hz |
| small servo motor | 800 | 250 | 0.0120 | 12 | 500 Hz | 0.7854 | 2513.3 | 90.0 deg | 72.0 deg | 350 us | 0.0% | 1650 Hz (voltage limited) |

That table is a claim about 36 numbers, so a test reads it back out of this file and recomputes every one of them from the code, at the precision printed here. A hand-edited number fails the suite instead of ageing quietly.

The servo row carries a warning on purpose. Its 1650 Hz figure is not a better loop: at that bandwidth the step spends the whole transient against the voltage limit, and a pinned voltage hides overshoot. The tool records that (`voltage_limited` in `results/design.json`) instead of letting the number look like a win.

Full table with speed-loop numbers: `results/design.md`.

## Method

Per axis, the winding is `1/(L s + R)` and the PI controller is `Kp + Ki/s`. Choosing `Kp = L*wc` and `Ki = R*wc` cancels the electrical pole and leaves a first-order closed loop of bandwidth `wc`, which is where the 90 degree margin comes from:

```
L(s) = (Kp + Ki/s) / (L s + R)      with  Kp = L wc,  Ki = R wc
     = wc / s                       ideal, infinite gain margin, 90 deg phase margin
```

A real digital loop breaks that. The voltage is computed in one control period and applied about 1.5 to 2 periods later, so the model gains a term `exp(-s*Td)` with `Td = 2/20 kHz = 100 us`. At 1 kHz that is 36 degrees of extra lag, and it grows with frequency. The voltage limit adds a nonlinearity on top, and the anti-windup is what keeps the integrator from fighting it.

The speed loop closes around the current loop, which is treated as a first-order lag of its design bandwidth. Ten times slower keeps the two loops far enough apart that the inner loop is effectively instantaneous from the outer loop's point of view.

## What the missing d axis costs

The design is one axis, and the Limits section says so. That deserves a number rather than an
adjective. `focsim/coupling.py` simulates both axes with the cross terms in
(`L did/dt = vd - R id + we L iq` and its q-axis twin), while the controller is still the same
q-axis PI with nothing holding the d axis. At steady state the d axis settles at `we L iq / R`, so
it fills up with speed:

```bash
python3 -m focsim sensing --noise 0.3
python3 -m focsim sensing --duty-sweep
python3 -m focsim sensing --ripple-sweep
python3 -m focsim coupling --motor 5065-hub
```

```
5065 hub motor (small vehicle), 1000 Hz loop, 5.0 A reference, back-EMF fed forward in both cases.
The bus runs out at 1264 Hz electrical, so the sweep stops there: above it the inverter saturates
and the numbers stop meaning anything.

| electrical frequency | d-axis current, no decoupling | analytic we*L*iq/R | q-axis shortfall | d-axis current, decoupled | bus |
| --- | --- | --- | --- | --- | --- |
| 0 Hz | 0.00 A | 0.00 A | 0.00 A | 0.00 A | ok |
| 316 Hz | 23.11 A | 23.83 A | 0.11 A | 0.00 A | ok |
| 632 Hz | 34.00 A | 47.66 A | 1.42 A | 0.00 A | limited |
| 948 Hz | 14.88 A | 71.49 A | 3.96 A | 0.00 A | limited |
| 1264 Hz | 5.25 A | 95.33 A | 4.72 A | 0.00 A | limited |
```

Three things are worth reading off that table. At 316 Hz the simulation lands within 3% of the
analytic `we L iq / R`, 23.1 A against 23.8 A, which is the check that the coupled model is the model
it claims to be; the 3% is the q-axis shortfall, because the d axis has already taken most of the
voltage. That is the second thing, and it is the one worth the section: from 632 Hz on every row is
`limited`, and the d axis is what does it. 34 A of id produces no torque and costs `we L id` volts,
16 V of this 27.7 V bus at that speed, so the drive saturates while holding a current that does
nothing. The current limit is spent on the wrong axis and the reference was 5 A. At the ceiling the d
current falls to 5.25 A: the q axis has collapsed, so there is nothing left to fill the d axis either.

The last column is the fix. The usual feedforward `vd = -we L iq` with a d-axis PI holds id at zero
across the whole reachable range, which is why the decoupled runs stay at 0.00 A while the others
saturate. Both axes freeze their integrator when the command is clamped at the bus - conditional
integration, the rule `focsim/sim.py` already used - so a run above the ceiling, where the d command
sits at the rail, does not wind up.

### What a d reference buys, and whether the loop can hold it

Every run above asks the d axis for zero, and the section before this one asks it for something
else: at the ceiling, field weakening needs 8.66 A of d current. That is the same drive at the same
speed, so the two questions meet: can the loop hold a reference other than zero, and what does it
buy? `--d-ref` asks the decoupled d-axis PI for a current, reports what it settles at, whether the
q axis still holds its own reference, and the peak voltage the run asked for.

```bash
python3 -m focsim coupling --motor 5065-hub --d-ref 0 -4.45 -8.66
```

```
| electrical frequency | d ref +0.00 A: settled | q error | peak V | d ref -4.45 A: settled | q error | peak V | d ref -8.66 A: settled | q error | peak V |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 632 Hz (0.50x) | -0.00 A | +0.00 A | 15.2 | -4.45 A | +0.00 A | 15.2 | -8.66 A | +0.00 A | 15.2 |
| 948 Hz (0.75x) | -0.00 A | +0.00 A | 20.9 | -4.45 A | +0.00 A | 20.9 | -8.66 A | +0.00 A | 20.9 |
| 1264 Hz (1.00x) | -0.00 A | +0.00 A | 26.5 | -4.45 A | +0.00 A | 26.5 | -8.66 A | +0.00 A | 26.5 |
| 1454 Hz (1.15x) | -0.00 A | +0.00 A | 27.7 (rail) | -4.45 A | +0.00 A | 27.7 (rail) | -8.66 A | +0.00 A | 27.7 (rail) |
| 1644 Hz (1.30x) | -0.54 A, lost | +27.39 A, lost | 27.7 (rail) | -4.45 A | +0.00 A | 27.7 (rail) | -8.66 A | +0.00 A | 27.7 (rail) |

| d reference | total current | holds to | of the id=0 ceiling |
| --- | --- | --- | --- |
| +0.00 A | 5.0 A | 1531 Hz | 1.21x (+0%) |
| -4.45 A | 6.7 A | 1883 Hz | 1.49x (+23%) |
| -8.66 A | 10.0 A | 2407 Hz | 1.90x (+57%) |
```

The 1264 Hz ceiling in the table above is a ceiling for a drive holding the d axis at zero, and it
is not even where the loop stops: it holds to 1531 Hz, 1.21x, because clamping each axis on its own
lets the loop use up to sqrt(2) of the bus. Each amp of d current buys speed beyond that. 4.45 A
reaches 1883 Hz and 8.66 A reaches 2407 Hz, 1.90x the id=0 ceiling, at 10.0 A of total current,
which is exactly the rating the field-weakening section assumes. The two sections agree about the
same operating point: the d current that section says the ceiling needs is the d current that takes
this drive to nearly twice it.

What this cannot say: the reference is a constant for the whole run, not a law that moves with the
error, so nothing here says a field-weakening loop that decides its own d reference settles at these
numbers. The model has no saturation and no flux dependence in the torque, so a negative d current
costs nothing here, where on a real machine it costs torque per amp. And the reach is the point where
a reference stops being held to within 0.5 A, which is not the same as the point where the torque
runs out.

### Which limit the inverter applies

One convention in this repository was never written down. The steady-state sections solve
`vd^2 + vq^2 <= vmax^2`; `coupling.simulate` clamps `vd` and `vq` separately at vmax, which allows a
magnitude up to sqrt(2) times the bus. Both are models of an inverter and only the first matches the
constraint the rest of the file uses, so the difference is worth a number rather than a footnote.
`--clamp-effect` runs the same experiment both ways, with the d axis held at zero so the clamp is the
only thing that differs:

```bash
python3 -m focsim coupling --clamp-effect --motor 5065-hub
```

```
| electrical frequency | q error, per-axis clamp | q error, vector clamp |
| --- | --- | --- |
| 1011 Hz (0.8x) | +0.00 A | +0.00 A |
| 1264 Hz (1.0x) | +0.00 A | +0.00 A |
| 1391 Hz (1.1x) | +0.00 A | +0.00 A |
| 1517 Hz (1.2x) | +0.00 A | +1.45 A, lost |
| 1644 Hz (1.3x) | +27.39 A, lost | +26.67 A, lost |

The vector limit is met at 1264 Hz. Clamping each axis on its own holds the reference to
1531 Hz (121% of it) and clamping the vector holds it to 1505 Hz, so the per-axis convention
is worth 2% more speed than the equations allow - the bridge is being asked for up to
sqrt(2) times the bus it has.
```
| electrical frequency | q error, per-axis clamp | q error, vector clamp |
| --- | --- | --- |
| 1011 Hz (0.8x) | +0.00 A | +0.00 A |
| 1264 Hz (1.0x) | +0.00 A | +0.00 A |
| 1391 Hz (1.1x) | +0.00 A | +0.00 A |
| 1517 Hz (1.2x) | +0.00 A | +2.65 A, lost |
| 1644 Hz (1.3x) | +27.39 A, lost | +8.37 A, lost |

The vector limit is met at 1264 Hz. Clamping each axis on its own holds the reference to
1531 Hz (121% of it) and clamping the vector holds it to 1503 Hz, so the per-axis convention
is worth 2% more speed than the equations allow - the bridge is being asked for up to
sqrt(2) times the bus it has.
```

The clamp convention is worth 2%: 1531 Hz per axis against 1503 Hz for the vector. That is smaller
than the gap between either of them and the 1264 Hz this section calls the limit, and the rest of
that gap is not the clamp at all. `max_electrical_hz` adds the two voltage terms linearly -
`we L iq` for the d axis plus `R iq + ke wm` for the q axis - when the bus constrains their
magnitude, so the exact root is higher: 1497 Hz, which is the number the field-weakening section
starts from. So the simulation is not cheating its way past the bus; it is being compared against the
linear estimate, and the two conventions differ by a couple of percent on top of that.

### The same question for the whole speed loop

That section closes the current loop at a fixed speed. The speed cascade in `focsim/sim.py` had the
same gap, so it now carries the d axis and the cross terms too, behind a flag:

```bash
python3 -m focsim coupling --speed --limit 4.0 --load 0.02
```

```
2207 drone motor (drivetrain-scale), speed reference 300 rad/s (334 Hz electrical), current limit 4.0 A, load step 0.020 N m:

| how the cascade is run | settles at | error | iq | id | |i| | copper loss |
| --- | --- | --- | --- | --- | --- | --- |
| single axis (this package's sim) | 284.3 rad/s | 5.2% | 3.48 A | 0.00 A | 3.48 A | 1.45 W |
| two axes, no d controller | 253.0 rad/s | 15.7% | 3.33 A | 2.21 A | 4.00 A | 1.92 W |
| two axes, d PI and feedforward | 284.3 rad/s | 5.2% | 3.48 A | 0.00 A | 3.48 A | 1.45 W |
```

The first and third rows agree, which is the check that the two-axis plant is wired up correctly:
with `id` held at zero the q axis is the only axis doing anything, so the two models must produce the
same run, and they do. The middle row is what the rest of this package could not see. Same design,
same gains, 11% slower at this operating point, and drawing 15% more current to get there, because
2.21 A of a 4.0 A budget is going into a component that produces no torque. The copper loss rises
with it, which is the part of the cost that turns into heat rather than into a worse number on a
plot.

That is one operating point, and the obvious next question is whether your own is affected. It turns
on one number - how much of the current budget the d axis is taking - so the same comparison is swept
across the limit:

```bash
python3 -m focsim coupling --sweep-limits --load 0.02
```

```
| current limit | single axis | no d control | shortfall | id | |i| | copper loss |
| --- | --- | --- | --- | --- | --- | --- |
| 3.0 A | 208.9 rad/s | 146.4 rad/s | 29.9% | 1.08 A | 3.01 A | 1.08 W |
| 3.6 A | 284.3 rad/s | 212.7 rad/s | 25.2% | 1.76 A | 3.60 A | 1.56 W |
| 4.0 A | 284.3 rad/s | 253.0 rad/s | 11.0% | 2.21 A | 4.00 A | 1.92 W |
| 5.0 A | 284.3 rad/s | 284.3 rad/s | 0.0% | 2.59 A | 4.34 A | 2.26 W |
| 6.0 A | 284.3 rad/s | 284.3 rad/s | 0.0% | 2.59 A | 4.34 A | 2.26 W |
| 8.0 A | 284.3 rad/s | 284.3 rad/s | 0.0% | 2.59 A | 4.34 A | 2.26 W |
```

The shortfall is worst at the tightest limit - 30% at 3.0 A, where the d axis takes 1.08 A of a 3.0 A
budget - and it disappears at 5.0 A, above which the q axis still gets everything it asks for and the
missing d axis is a thermal problem rather than a control problem. Copper loss rises even where the
speed does not: at 5.0 A the two-axis run burns 2.26 W where the single-axis model says 1.45 W, for
the same speed. So the single-axis default is honest at a loose current limit and optimistic at a
tight one, which is where a small drive spends its time.

`two_axis` and `d_control` default to the single-axis model, so every result committed before this
existed is unchanged: switching the default is a separate change that has to regenerate the cascade,
windup and speed-step files and re-read their numbers.


## What the encoder's own resolution costs

The sensing model is three knobs and all three are pure: the position is exact before noise, a filter
and a delay are put on it. A real encoder reports position in counts, so a speed estimate is a
difference of two rounded numbers, and its own floor is `2 pi / (counts * period * sqrt(6))`,
independent of speed - which means it is the low-speed end that suffers.

```bash
python3 -m focsim encoder --motor servo-small
```
```
| encoder | sample period | speed estimate floor | counts per sample at 10 / 1000 rad/s | torque ripple of a 100 Hz design |
| --- | ---: | ---: | ---: | ---: |
| 1024 counts/rev | 1 ms | 2.50 rad/s | 1.6 / 163 | 43.7 x rated |
| 1024 counts/rev | 5 ms | 0.50 rad/s | 8.1 / 815 | 8.7 x rated |
| 4096 counts/rev | 1 ms | 0.63 rad/s | 6.5 / 652 | 10.9 x rated |
| 4096 counts/rev | 5 ms | 0.13 rad/s | 32.6 / 3259 | 2.2 x rated |
| 16384 counts/rev | 1 ms | 0.16 rad/s | 26.1 / 2608 | 2.7 x rated |
| 16384 counts/rev | 5 ms | 0.03 rad/s | 130.4 / 13038 | 0.5 x rated |
```

The last column is the one that decides anything. A speed PI's proportional gain is `J ws / kt`, so
whatever noise is on the estimate arrives at the torque command multiplied by it: a 100 Hz design on
this motor has `Kp` of 1.05 N m per rad/s against a rated torque of 0.060 N m, and a 4096-count
encoder sampled every millisecond leaves 0.63 rad/s of estimate floor, which is 11 times the rated
torque of ripple. That is not a tuning problem, it is the estimator: at 6.5 counts per sample the
loop is reading a number whose resolution is comparable to the correction it is trying to make. The
fixes are all outside this package - interpolate the encoder, average over more samples (which costs
lag: 16 samples cut the floor by four and add 16 ms), or observe the speed from the current loop's
own model.

Even a 14-bit absolute encoder at 1 ms is 2.7 times rated, and only 16384 counts at a 5 ms period
gets under it. Real servo drives do run 100 Hz speed loops with encoders of this size, and this is
why they do not do it by differencing counts: the interpolation and the observer are load-bearing,
and this package's sensing model has neither. That is the omission the Limits entry names, priced.

## Your own motor

The three example motors exist so the tool can be run and checked. For a motor you have
parameters for, `tune` designs the loop from the values you give it and reports the decision
rather than a table:

```bash
python3 -m focsim tune --resistance-mohm 120 --inductance-uh 45 --ke 0.00584 \
    --inertia 5e-6 --vdc 16.8 --label "2207 drone motor"
```

```
motor            2207 drone motor
bus              16.8 V DC, so the linear limit is 9.70 V
delay            100 us (2 control periods at 20 kHz)

recommended      700 Hz current loop, the fastest that stays under 10% overshoot
gains            Kp = 0.19792 V/A    Ki = 527.8 V/(A s)
phase margin     64.8 deg with the delay (90.0 deg without)
gain margin      11.1 dB
simulated step   5.0 A: rise 200 us, overshoot 8.1%, settle 650 us
voltage          peak 1.39 V of 9.70 V available
```

It asks for the overshoot you can live with, not for a bandwidth, because the bandwidth is the
answer and the overshoot is the constraint. `--overshoot`, `--current`, `--max-bandwidth` and
`--json` change the question or the output format. The same motor through the built-in example
set gives the same 700 Hz, which is what the tests check: the command line path builds the same
motor dict, it is not a second model.

When nothing meets the target the command says so instead of returning the closest attempt, and
when the step runs into the bus it prints the peak voltage against the limit.

## How long a field-weakening point can be held, and what stops it first

The Limits say field weakening is steady state: no thermal limit on holding `id` continuously. The two
pieces that answer it are both in the package - the `id` the voltage rail demands at each speed, and the
winding's own rise at the resulting current - so `winding.field_weakening_hold` composes them. On the
small servo at its 5 A rating:

```bash
python3 -c "from focsim import motor, winding; print(winding.field_weakening_markdown(winding.field_weakening_hold(motor.get('servo-small'))))"
```
```
| electrical speed | id | total current | voltage used | can it be held | bound by |
| ---: | ---: | ---: | ---: | ---: | --- |
| 0 Hz | +0.00 A | 5.00 A | 58% | 150 s | the winding |
| 50 Hz | -0.11 A | 5.00 A | 72% | 150 s | the winding |
| 100 Hz | -0.45 A | 5.02 A | 86% | 148 s | the winding |
| 150 Hz | -0.96 A | 5.09 A | 99% | 142 s | the winding |
| 200 Hz | -1.60 A | 5.25 A | 113% | no | the rail |
| 300 Hz | -3.09 A | 5.88 A | 137% | no | the rail |
```

The `id` that field weakening needs is small until the rail is nearly gone - 0.45 A at 100 Hz, 0.96 at
150 - so it adds almost nothing to the total current and the hold time barely moves, 150 s to 142 s
across the whole usable range. Then at 200 Hz the rail is at 113% and the point does not exist at all.
So on this motor a thermal limit on holding `id` never binds: the voltage stops the operating point
existing long before the winding stops it being held. That is the answer the Limits entry was missing,
and it is the opposite of what the entry implies.

What does bind, at any speed, is the rating itself. At 5 A this winding settles at 255 C, so the current
it can hold for ever at 120 C is 3.77 A, not 5 - the 150 s in the first row is the whole life of that
operating point. The other two example motors have room by comparison: 30.2 A to reach 120 C for the
5065 hub and 12.8 A for the 2207, both far above the 5 A they are asked for. So the thermal limit is a
property of the servo's own assumed constants, and it says the small servo's stated rating is a
short-term one.

## What the switches cost when the loop runs out of volts

The Limits say the switches are ideal apart from the dead time and the diode drop. A real MOSFET is a
resistance in the path, and with volts to spare a PI loop absorbs that the way it absorbs the dead
time - the integrator winds up and the current arrives anyway. At the rail it cannot: the leg is on
for the whole period, so the current settles at `vmax / (R + rds)` and the shortfall against ideal
switches is `vmax * rds / (R (R + rds))`. `switching.rds_case` measures both, on the small servo with
a 4 V rail against an 0.8 ohm winding, so the rail is the thing being pressed:

```bash
python3 -c "from focsim import motor, switching; print(switching.rds_markdown(switching.rds_case(motor.get('servo-small'))))"
```
```
| switch resistance | settled current | shortfall against ideal switches | closed form |
| ---: | ---: | ---: | ---: |
| 0 mOhm | 4.850 A | 0 mA | 0 mA |
| 20 mOhm | 4.733 A | 117 mA | 122 mA |
| 50 mOhm | 4.569 A | 281 mA | 294 mA |
```

The closed form and the run agree to within 5% at both values, and the shape is the one that matters:
at the rail the drop is not the switch's own `I R` - it is amplified by the winding. A 20 mOhm device
costs 117 mA on a 5 A reference, which is 2.3% of the current and 2.4% of the torque, and it costs it
only where the loop has no headroom left. That is the same story the dead time told: a converter
non-ideality is invisible until the design is pressed, and then it is the last few percent that
decide the current.

## What the bridge itself loses, and the frequency where switching overtakes conduction

The Limits have said since the first version that switching loss, gate drive, reverse recovery and the
switches' capacitance are absent. Everything else in this package prices the motor and the loop; none
of it said what fraction of the power the inverter eats, or which of its two losses dominates at the
switching frequency a design picks. `focsim/losses.py` is that arithmetic, both losses closed form.

Conduction is exact for an ideal modulation: one device carries a phase current at any instant, so
three phases lose `3 rds i_rms^2` - with the ripple in, `3 rds (i_rms^2 + var)`, which is the
correction the next paragraph is about. Switching is a model, and it is stated as one - each of the six
devices makes one transition per period, the energy of a transition scales with the volts it
commutates and the amps it carries, `E = E_ref (vdc/v_ref)(|i|/i_ref)`, and a sinusoidal current
spends its time at `(2/pi) i_peak`, so the bridge loses `6 fsw k vdc (2/pi) i_peak` with
`k = E_ref/(v_ref i_ref)`. The device is assumed: 20 mOhm on-resistance and 60 uJ of turn-on plus
turn-off at 400 V and 10 A. The dead interval's diode drop is counted separately, since it is the one
loss that belongs to the dead time rather than to the switching.

```bash
python3 -m focsim losses --motor 5065-hub --current 5        # writes results/losses.json
```
```
| Switching (kHz) | Conduction (W) | Switching (W) | Diode (W) | Bridge (W) | Copper (W) | Efficiency |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 5 | 2.27 | 0.10 | 0.074 | 2.44 | 3.75 | 97.6% |
| 10 | 1.69 | 0.19 | 0.148 | 2.04 | 3.75 | 97.7% |
| 20 | 1.55 | 0.39 | 0.297 | 2.23 | 3.75 | 97.7% |
| 40 | 1.51 | 0.78 | 0.594 | 2.88 | 3.75 | 97.4% |
| 80 | 1.50 | 1.56 | 1.188 | 4.25 | 3.75 | 96.9% |
```

So at 20 kHz on the 5065 at 5 A rms the bridge loses 2.23 W, 69% of it conduction, and
the drive is 97.7% efficient at that point. The conduction column is not flat any more, and that is
the ripple: it falls as the switching frequency rises, so the loss that resistance pays has a floor
the mean-current model does not have. The number a switching-frequency
choice is actually trading against is the crossing, and it moves with load:

```
| Current (A rms) | Conduction at 20 kHz (W) | Switching at 20 kHz (W) | Crossover (kHz) | Which dominates at 20 kHz |
| ---: | ---: | ---: | ---: | :--- |
| 0.5 | 0.063 | 0.039 | 24 | conduction |
| 1.0 | 0.108 | 0.078 | 24 | conduction |
| 2.0 | 0.288 | 0.156 | 33 | conduction |
| 5.0 | 1.548 | 0.389 | 77 | conduction |
| 10.0 | 6.048 | 0.778 | 154 | conduction |
```

Conduction goes as the current squared and switching as the current, so the shape this table used to
have was a bridge that is conduction-dominated at full load and switching-dominated at light load -
the crossing at 77 kHz at 5 A rms and 15 kHz at 1 A, and a 20 kHz drive paying for transitions below
about 2 A. With the ripple in, that light-load region does not exist on this motor: the current inside
a period is a triangle of `vdc d(1-d)/(L fsw)`, which at 48 V and 120 uH and 20 kHz is 5 A peak to
peak, and the loss goes as the square of the total rms, so the bridge pays `3 rds (i_rms^2 + var)`
whatever the load is doing. The cycle-averaged variance is 0.802 A^2 here - 2.083 A^2 at zero
back-EMF, where the duty is 0.5 everywhere, and less than that because this operating point spends
most of the fundamental away from 0.5. Against a mean-current model that is +3.2% of the conduction
loss at 5 A rms, +80% at 1 A, +321% at 0.5 A and +890% at 0.3 A, and it lifts the light-load crossing
from 15 kHz to 24 kHz. So the crossing stays above 20 kHz at every current in the table, and a 20 kHz
drive is resistance-dominated at idle as well as at rated current.

### The ripple peaks, which the switching term was not charged for

Everything above prices the switching loss at the current the motor draws, `(2/pi) i_peak`, and the
Limits have said so since the module was written: the term "still uses the current the motor draws
rather than the ripple peaks it charges at". That matters more than it sounds, because the two terms
were just used to decide something. A device turns off carrying `i + delta/2` and turns on carrying
`i - delta/2`, where `delta` is the period's own peak-to-peak ripple, so the pair averages to `|i|`
only while the ripple is small against the current. At the light loads where the paragraph above says
the crossing stays above 20 kHz, it is not small at all: the ripple here is 5 A peak to peak, and a
0.2 A reference sits inside it.

`switching_current_average` integrates the commutation current over the fundamental with that ripple
in it, and `switching_loss` takes the result through `i_avg_a`. On this drive at 20 kHz:

```bash
python3 -c "from focsim import losses, motor; print(losses.switching_ripple_markdown(losses.switching_ripple_sweep(motor.get('5065-hub'))))"
```
```
| Current (A rms) | Switching, mean current (W) | Switching, ripple peaks (W) | Ratio | Conduction (W) | Crossover (kHz) | With ripple peaks (kHz) | Dominates at 20 kHz |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| 0.2 | 0.0156 | 0.1139 | 7.32x | 0.0505 | 30.2 | 13.2 | ripple peaks only |
| 0.5 | 0.0389 | 0.1228 | 3.16x | 0.0631 | 24.4 | 13.7 | ripple peaks only |
| 1.0 | 0.0778 | 0.1448 | 1.86x | 0.1081 | 24.0 | 16.0 | ripple peaks only |
| 5.0 | 0.3889 | 0.4118 | 1.06x | 1.5481 | 77.3 | 77.0 | neither |
```

The mean-current model understates the switching term by 7.3x at 0.2 A rms, 3.2x at 0.5 A and 1.9x at
1 A, and by 6 percent at 5 A, where the current is finally large against its own ripple. The
commutation current at 0.2 A is 1.32 A, not the 0.18 A the fundamental spends its time at, because
the ripple is what the device is switching.

That changes the answer to the question the section above asked. With the ripple peaks in, the
switching term exceeds the conduction term at 20 kHz at 0.2, 0.5 and 1 A rms - the light-load region
that the paragraph above said "does not exist on this motor" is there, and it is the mean-current
model that made it disappear. The crossing falls from 30.2 to 13.2 kHz at 0.2 A, from 24.4 to 13.7 at
0.5 A and from 24.0 to 16.0 at 1 A, and it is unmoved at 5 A (77.3 against 77.0 kHz), which is the
control: where the load is large against the ripple the two models have to agree, and they do.

So the honest version of the paragraph above is that the *conduction* term has had its ripple since
the module was written and the *switching* term has not, and a conclusion drawn by comparing a
ripple-corrected term with an uncorrected one is a conclusion about the model rather than about the
drive. The defaults are unchanged - the mean-current term is still what every other table here uses,
because it is what the published numbers were computed with - and the ripple-peak term is one
argument away.

### The device at its own temperature

Every number above is a room-temperature number, and a bridge that is losing 2.2 W is not at room
temperature. The device's own dissipation is what heats it, so the on-resistance the loss is computed
from should be the resistance at the junction temperature the loss produces. `drive`, `crossover_fsw`
and the sweep now take `t_junction_c`, and the device moves with it the way a silicon MOSFET and a
silicon diode do: the on-resistance rises about 0.4%/K and the diode drop falls about 2 mV/K. Both
coefficients belong to the same assumed device as the 20 mOhm and the 60 uJ - they are typical
silicon numbers, not a part number, and the package says so where they are defined.

```bash
python3 -m focsim losses --motor 5065-hub --current 5
```
```
| Junction (C) | Rds(on) (mOhm) | Diode drop (V) | Conduction (W) | Switching (W) | Diode (W) | Bridge (W) | Efficiency | Crossing (kHz) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 25 | 20.0 | 0.700 | 1.55 | 0.39 | 0.297 | 2.23 | 97.66% | 77.3 |
| 75 | 24.0 | 0.600 | 1.86 | 0.39 | 0.255 | 2.50 | 97.56% | 92.7 |
| 125 | 28.0 | 0.500 | 2.17 | 0.39 | 0.212 | 2.77 | 97.46% | 108.1 |
```

The bridge loses 24% more at 125 C than at 25 C for the same current, and the whole drive's
efficiency falls 0.2 of a point - small against the copper, which is where the rest of the heat is.
The split moves as well: conduction goes from 69% of the bridge loss to 78%, the diode drop takes
back a third of its own loss, and the crossing where switching overtakes conduction moves from 77 kHz
to 108 kHz. That last number is the one a switching-frequency choice is made against, and it moves
exactly as the on-resistance does, because the crossing is a ratio of the two losses and only the
conduction side has a temperature. A drive that sat just under the crossing at 25 C sits further
under it when hot, which is the reassuring direction - and the same arithmetic says a device with
twice the on-resistance would cross at twice the frequency.

The loop closes now, with one assumed number. `losses.bridge_thermal` solves `T = ambient + Rth P(T)`
for the bridge's own thermal resistance, which is a parameter you supply the way you supply the
motor's - there is no package model here to derive it from:

```
| bridge Rth | junction temperature | inverter loss | rise over 25 C |
| ---: | ---: | ---: | ---: |
| 1 K/W | 27.2 C | 2.246 W | +0.5% |
| 2 K/W | 29.5 C | 2.258 W | +1.1% |
| 5 K/W | 36.5 C | 2.295 W | +2.7% |
| 10 K/W | 48.6 C | 2.360 W | +5.6% |
```

At 5 A rms the bridge settles at 27 C through a 1 K/W path and 49 C through a poor 10 K/W one, and
the loss rises by half a percent and five and a half percent respectively. That corrects the sentence
this section used to carry: it said a bridge at 2.8 W in a small package is comfortably over 100 C,
and on this drive it is not. Reaching 100 C at 2.8 W takes about 27 K/W, which is a bridge with no
heatsink at all. So 125 C in the table above is a bound you set, not a temperature this operating
point reaches - and what the crossing does is move with the temperature you are willing to run at,
not with one the drive finds for itself.

One thing this does not do: the switching term still charges the current at its mean over a period
rather than at the ripple peaks it actually commutates. The other half of that sentence is now
measured instead of asserted. A real device's transition energy rises with junction temperature, and
this model had no coefficient for it while the conduction term did - an asymmetry that was a choice
and not a measurement. `e_tempco_per_k` is that coefficient, and it is swept rather than picked,
because the die is a device nobody here has a curve for:

```bash
python3 -c "from focsim import losses, motor; print(losses.bridge_thermal_tempco_markdown(losses.bridge_thermal_tempco_sweep(motor.get('5065-hub'))))"
```
```
| switching-energy tempco | bridge Rth | junction temperature | inverter loss | rise over 25 C |
| ---: | ---: | ---: | ---: | ---: |
| 0.00 %/K | 1 K/W | 27.2 C | 2.246 W | +0.5% |
| 0.00 %/K | 10 K/W | 48.6 C | 2.360 W | +5.6% |
| 0.10 %/K | 1 K/W | 27.2 C | 2.247 W | +0.6% |
| 0.10 %/K | 10 K/W | 48.7 C | 2.370 W | +6.1% |
| 0.20 %/K | 1 K/W | 27.2 C | 2.248 W | +0.6% |
| 0.20 %/K | 10 K/W | 48.8 C | 2.380 W | +6.5% |
| 0.50 %/K | 1 K/W | 27.3 C | 2.250 W | +0.7% |
| 0.50 %/K | 10 K/W | 49.1 C | 2.410 W | +7.9% |
```

The omission is worth half a kelvin, and that is the answer rather than a caveat. At 5 A rms on the
5065 through the worst 10 K/W path, a coefficient of 0.5%/K - at the top of what a silicon device
does - moves the settled junction from 48.6 to 49.1 C and the loss from 2.360 to 2.410 W, and through
a 1 K/W path it moves it by a tenth of a kelvin. Two other operating points say the same thing from
the other side: 1 A at 20 kHz moves by 0.0 C and 1 A at 60 kHz by 0.0 C, because the total bridge loss
there is under half a watt and the junction barely leaves ambient whatever its temperature
coefficient is. So the switching term's missing temperature is not where this model's thermal answer
is decided - the on-resistance is, and that coefficient was already in.

The reference energy is still an assumed device; `--rds-on`-style knobs are not exposed on the CLI
because the point of the table is the crossing, which moves with the device parameters rather than
staying put.

## Interpolation, which buys the low end and sells the top

The Limits say an encoder's interpolation is absent, and it is the other answer to the floor above -
the opposite trade rather than a better one. Instead of counting how many counts went by in a sample
period, timestamp the edges and measure how long one count took. The position quantisation becomes a
time quantisation:

```
dt = 2 pi / (counts w)          one count, in seconds
sigma_w = w^2 counts / (2 pi f_c sqrt(6))
```

The `sqrt(6)` is the one the differenced estimate already carries - two timestamps, each with a
uniform half-tick error, differenced - so the two floors differ only in what is being quantised, and
the new one carries the square of the speed where the old one is flat. That square is the whole
story: interpolation is a low-speed instrument.

```bash
python3 -m focsim interpolate
```
```
| speed | differenced floor, 1 ms | differenced floor, 5 ms | interpolated floor | its update rate |
| ---: | ---: | ---: | ---: | ---: |
| 1 rad/s | 0.626 rad/s | 0.125 rad/s | 0.00001 rad/s | 0.7 kHz |
| 10 rad/s | 0.626 rad/s | 0.125 rad/s | 0.00053 rad/s | 6.5 kHz |
| 100 rad/s | 0.626 rad/s | 0.125 rad/s | 0.05323 rad/s | 65.2 kHz |
| 343 rad/s | 0.626 rad/s | 0.125 rad/s | 0.62621 rad/s | 223.6 kHz |
| 1000 rad/s | 0.626 rad/s | 0.125 rad/s | 5.32273 rad/s | 651.9 kHz |

At 4096 counts/rev and a 50 MHz clock one count lasts 76,699 ticks at 1 rad/s and 77 at 1000, so the
interpolated floor goes from 0.00001 rad/s at the crawl to 5.32 at the hub motor while the
differenced floor sits at 0.626 whatever the speed. The two cross at 343 rad/s, which is where one
count is 224 clock ticks - the crossover is the clock's resolution against the sample period's, and
nothing else. Below it interpolation is what lets a 100 Hz design exist at a crawl, which the
differenced estimate cannot; above it the plain difference is the better estimator and interpolation
is a regression.
```

At 4096 counts and a 50 MHz capture clock the two cross at 343 rad/s, and the crossover is nothing but
one count against one sample period: 224 clock ticks in a millisecond. Below it the interpolated floor
is five orders of magnitude under the differenced one at a crawl, and a 100 Hz design that the
differenced estimate could not feed at all becomes ordinary. Above it the plain difference is the
better estimator and interpolation is a regression, five times worse at 1000 rad/s.

The price is in the last column. An interpolated estimate is only as fresh as the last edge, so its
update rate is the edge rate, which falls with the speed: 652 Hz at 1 rad/s and 65 Hz at a tenth of
that, where a 100 Hz loop would be reading a speed older than its own period. So the honest statement
is a window and not a winner - interpolation is what a crawl needs, the difference is what a hub motor
wants, and between them is a speed where neither is comfortable.

What is not modelled is the capture timer's own jitter, the edge detection's threshold crossing (which
moves with speed and with the encoder's own rise time), and the fact that an interpolated estimate is
not evenly sampled at all, which changes what a discrete loop's own analysis means. The clock is
supplied, like every other device parameter here.

## An observer instead of a difference, and the bandwidth it can be run at

The encoder section measures what the differenced estimate costs, and the Limits say a real observer's
own dynamics are absent. An observer throws away nothing the model knows: it carries a position and a
speed state and corrects both from the position error, with both poles at a chosen bandwidth.

```bash
python3 -m focsim observer
```
```
| observer bandwidth | speed noise | speed lag | differenced estimate noise |
| ---: | ---: | ---: | ---: |
| 20 Hz | 0.015 rad/s | 0.0000 rad/s | 0.63 rad/s |
| 50 Hz | 0.071 rad/s | 0.0002 rad/s | 0.63 rad/s |
| 100 Hz | 0.274 rad/s | -0.0002 rad/s | 0.63 rad/s |
| 200 Hz | 1.921 rad/s | -0.0015 rad/s | 0.63 rad/s |
```

On a 4096-count encoder at a 1 ms period the observer at 20 Hz gives 0.015 rad/s of speed noise against
the differenced estimate's 0.63, a factor of forty, and it still gives 0.274 at 100 Hz where the
difference has not improved at all. By 200 Hz it is noisier than the difference, so the useful band is
below about 150 Hz: the difference estimator has no knob at all, and this one trades noise against lag
along a curve the designer chooses, which is worth having as long as the choice is made inside the band.

The lag column is what that costs, and it is smaller than expected at these bandwidths - a few
milliradians per second at 200 Hz - because the shaft is running at constant speed in this test. What
the column does not show is the stability edge: the bandwidths stop at 200 Hz because at 300 the noise
has run away and the estimate is useless, and at 400 it is numerically nonsense. A double-pole observer
on a 1 ms sample is stable only while `w_o T` is small, and this implementation's edge is between 200
and 300 Hz, which is 1.3 to 1.9 in `w_o T`. Anyone using it needs that edge measured on their own
sample rate before they trust a number out of it.

## The margin the loop actually has, which is not the analytic one

`loops.margins` evaluates a continuous transfer function, so the phase margin it reports belongs to a
loop nobody builds: a real current loop samples, holds the voltage over the period, and applies it a
sample late. `current_loop_z` discretises the plant exactly for a zero-order hold - `G(z) =
(1/R)(1-a)/(z-a)` with `a = exp(-T R/L)` - puts the PI in velocity form with one sample of delay, and
evaluates the open loop at `z = exp(s T)`, so the same `margins` code reads both.

Three designs on the small servo motor, each beside the same design clocked at three switching
frequencies:

```
| design | sampling | sampling ratio | sampled phase margin | crossover |
| ---: | ---: | ---: | ---: | ---: |
| 100 Hz (continuous 90 deg) | 1000 Hz | 10x | 39.5 deg | 110 Hz |
| 100 Hz (continuous 90 deg) | 2000 Hz | 20x | 68.3 deg | 104 Hz |
| 100 Hz (continuous 90 deg) | 20000 Hz | 200x | 88.1 deg | 100 Hz |

| design | sampling | sampling ratio | sampled phase margin | crossover |
| ---: | ---: | ---: | ---: | ---: |
| 200 Hz (continuous 90 deg) | 1000 Hz | 5x | -92.5 deg | 352 Hz |
| 200 Hz (continuous 90 deg) | 2000 Hz | 10x | 37.6 deg | 234 Hz |
| 200 Hz (continuous 90 deg) | 20000 Hz | 100x | 86.1 deg | 202 Hz |

| design | sampling | sampling ratio | sampled phase margin | crossover |
| ---: | ---: | ---: | ---: | ---: |
| 700 Hz (continuous 90 deg) | 1000 Hz | 1x | none | - |
| 700 Hz (continuous 90 deg) | 2000 Hz | 3x | none | - |
| 700 Hz (continuous 90 deg) | 20000 Hz | 29x | 72.0 deg | 739 Hz |
```

The continuous answer is 90 degrees for all three, and it is the same answer at every sampling rate,
because it does not know the rate exists. The sampled answer depends on the ratio of the switching
frequency to the design bandwidth, and it is brutal at small ratios: a 200 Hz design clocked at 1 kHz
has no margin at all, and a 700 Hz design needs 29x before it has any. The crossover moves too - the
200 Hz design crosses at 352 Hz when clocked at 1 kHz against 202 Hz in the continuous model, which is
what a loop that is losing phase does.

The simulation agrees, which is the check that matters: on the same step, the 200 Hz design clocked
at 1 kHz overshoots by a factor of twenty-five and the 700 Hz one does not settle at all, while at
20 kHz the same designs overshoot 0 and 7.9 percent. So the practical rule this repository was
implicitly using - a control period of tens of microseconds - is not a convenience, it is what makes
the analytic margin mean anything.

## What the sensor costs

Every number above comes from a clean current measurement. A real drive reads the current through
a shunt or an observer, and that reading has noise on it. The controller cannot tell noise from
signal, so the current ripples, and the usual answer is a low-pass filter on the feedback. The
filter is not free: it adds phase inside the loop, and the phase margin is already spent on the
transport delay.

```bash
python3 -m focsim sensing --noise 0.3
```

```
Sense noise 0.30 A rms (assumed), 2207-drone at 700 Hz, two control periods of delay.

| feedback filter | phase margin | overshoot | current ripple |
| --- | --- | --- | --- |
| none | 64.8 deg | 10.1% | 0.134 A |
| 5000 Hz | 57.1 deg | 15.2% | 0.132 A |
| 3000 Hz | 52.6 deg | 22.3% | 0.130 A |
| 2000 Hz | 47.7 deg | 30.5% | 0.126 A |
| 1000 Hz | 37.4 deg | 51.8% | 0.102 A |
| 500 Hz | 27.3 deg | 83.3% | 0.076 A |
```

Both columns, or the table lies. A 500 Hz filter cuts the ripple by 43% and costs 37 degrees of
margin, taking the overshoot from 10% to 83%: the drive that looks quietest on the scope is the one
about to ring. The cheap filter is worse than nothing, too. At 5 kHz the ripple barely moves
(0.134 to 0.132 A) and 8 degrees of margin are already gone: most of the noise power sits below
5 kHz, where that filter does nothing at all.

<p align="center">
  <img src="results/sensing.png" alt="current ripple falling slowly as the feedback filter slows, against phase margin and overshoot: at 500 Hz the ripple is 0.076 A rms and the overshoot 83%" width="860">
</p>

<p align="center">
  <sub>One design, 700 Hz, with 0.30 A rms of sense noise. Ripple on the left axis, margin and
  overshoot on the right. The filter only starts buying ripple once it has already spent most of
  the margin.</sub>
</p>

The noise level is **assumed**, not measured: 0.30 A rms, roughly 3% of a 10 A range. Change it with
`--noise` and the ripple column scales with it while the margin column does not, which is the useful
part of the split: noise sets the ripple, the filter corner sets the margin, and they are the same
knob.

That last sentence is a claim about scaling, so it is worth checking rather than asserting. The sweep
below runs the same design at five assumed noise levels, a decade apart, with an independent noise
draw in each row:

```bash
python3 -m focsim sensing --noise-sweep
```

```
Sense noise assumed at 0.1, 0.2, 0.3, 0.6, 1.0 A rms, 2207-drone at 700 Hz, 20000 Hz switching, two
control periods of delay. The design is the same in every row and each row is a different noise
draw, so the ratio column is the one to read: it is what a wrong guess about the noise level would
and would not move.

| noise (A rms) | none | 2000 Hz | 1000 Hz | ripple / noise | order |
| --- | --- | --- | --- | --- | --- |
| 0.1 | 0.037 A | 0.036 A | 0.035 A | 0.367 | 1000 < 2000 < none |
| 0.2 | 0.093 A | 0.086 A | 0.079 A | 0.464 | 1000 < 2000 < none |
| 0.3 | 0.134 A | 0.127 A | 0.120 A | 0.448 | 1000 < 2000 < none |
| 0.6 | 0.227 A | 0.200 A | 0.170 A | 0.379 | 1000 < 2000 < none |
| 1.0 | 0.508 A | 0.492 A | 0.440 A | 0.508 | 1000 < 2000 < none |
```

The ranking holds and the arithmetic does not. Every row puts the 1 kHz filter first and no filter
last, on both motors, at every level, so a wrong guess about the noise level does not change the
advice this section gives. What it does change is the size of the effect: the ripple-to-noise ratio
runs from 0.367 to 0.508 across the sweep, a spread of about 40%, so at 1.0 A rms the unfiltered
current ripples at 0.51 A and not the 0.44 A a linear reading of the 0.3 A row would predict. The
spread is sampling, not physics: the ripple is an rms over the tail of the run, and the noise draw is
what it is. The cascade section asks the same question with the speed loop wrapped around the current
loop and answers it at two levels rather than five; this sweep is the inner loop on its own, and the
two agree that the level moves the size of the ripple and not the order of the filters.

What the table cannot say is anything about a sensor that is not Gaussian and white. It holds the
plant, the bandwidth, the filter corners and the switching frequency fixed, and every row differs
only in the noise level and the draw. A sensor whose noise is dominated by switching spikes at a
particular phase would rank the filters differently, and nothing here measures that. It also cannot
be read at the 6 ms window the rest of this section uses: at 6 ms the order of the filters changes
with the draw, which is why this sweep runs 30 ms, and why the single-level table above is quoted to
three decimals only for its two ends.

### A current reading that arrives late

Noise is one way the measurement lies. The other is age: a shunt sampled early in the control period
and converted afterwards, or an observer that reconstructs the current from previous samples, hands
the loop a number that is already old. That is a different defect from the two control periods of
voltage delay every row above already carries, and it costs phase in the same currency.

```bash
python3 -m focsim sensing --motor 2207-drone --feedback-delay-sweep
```

```
A current measurement that is late by n control periods, 2207-drone at 700 Hz, 50.0 us per period. Two periods of voltage delay are in every row, so the total is n+2.

| measurement delay | total loop delay | phase margin | overshoot | settling |
| --- | --- | --- | --- | --- |
| 0 periods (0 us) | 2 periods | 64.8 deg | 8.1% | 0.65 ms |
| 1 period (50 us) | 3 periods | 52.2 deg | 29.3% | 1.50 ms |
| 2 periods (100 us) | 4 periods | 39.6 deg | 51.8% | 2.75 ms |
| 3 periods (150 us) | 5 periods | 27.0 deg | 74.2% | 6.55 ms |
| 4 periods (200 us) | 6 periods | 14.4 deg | 96.5% | not within 12 ms |
```

One extra period is enough to matter. The 700 Hz design has 64.8 degrees of margin and 8.1% of
overshoot with a current reading taken on time; make that reading 50 us old and it has 52.2 degrees
and 29.3%, for no other change. By three periods it is at 27 degrees, and at four it never settles
inside a 12 ms window. The analytic column is not fitted to the simulation: it is the loop margin
computed with the total delay, because a delay in the measurement path and the same delay in the
voltage path put identical phase into the loop gain. The simulated overshoot is the check on it, and
the two columns move together.

This is why a 20 kHz loop at a 700 Hz bandwidth is not as conservative as 30:1 suggests. The delay
budget is what gets spent, and the sensor is one of the places it goes.

### The same delay, with the speed loop wrapped around it

The current loop's own table is the worst case for that loop alone. In the cascade the inner loop is
running ten times faster than the outer one, and a delay costs phase margin, which is what a
disturbance has to spend. So the same stale reading, measured where the drive actually lives: a
speed step to 300 rad/s with a load torque applied at 150 ms.

```bash
python3 -m focsim cascade --motor 2207-drone --current-delay-sweep
```

```
| current-measurement delay | rise to 90% | dip on the load step | final speed |
| --- | --- | --- | --- |
| 0 periods (0 us) | 23.6 ms | 2.1% | 293.7 rad/s |
| 1 period (50 us) | 23.5 ms | 2.1% | 293.7 rad/s |
| 2 periods (100 us) | 23.4 ms | 2.1% | 293.7 rad/s |
| 3 periods (150 us) | 59.5 ms | 9.3% | 273.5 rad/s |
| 4 periods (200 us) | never | 90.6% | 38.4 rad/s |

Current loop 1000 Hz, speed loop 100 Hz, 50 us per control period, with a load step at 150 ms. Up to 2 periods (100 us) of stale current changes nothing that shows: rise time and load dip are the same as a fresh reading. At 3 periods (150 us) the loop has lost enough phase that the rise time goes to 59.5 ms and the load dip to 9.3%. The ten-to-one bandwidth rule is what buys that tolerance, which is why the current loop's own table degrades sooner than this one.
```

Up to two control periods the cascade cannot tell. At three the rise time goes from 23.6 ms to
59.5 ms and the load dip from 2.1% to 9.3%, and at four the loop never gets there: it settles at
38 rad/s against a 300 rad/s reference. That is a cliff rather than a slope, which is what a phase
margin near the limit looks like from the outside. The ten-to-one bandwidth ratio is what buys the
tolerance, and it is why the current loop's own table degrades two periods earlier than this one.

### The same sensing, seen from the speed loop

`sensing` prices the noise on the current loop alone. The speed loop is wrapped around it, so the
same 0.30 A rms of sense noise reaches it as current the drive did not ask for, and the filter that
tames the inner loop is a phase cost the cascade has less of.

```bash
python3 -m focsim cascade --motor 2207-drone --noise-sweep
```

```
| sense noise | feedback filter | speed ripple | current ripple | dip on the load step |
| --- | --- | --- | --- | --- |
| 0.00 A rms | none | 0.000 rad/s | 0.000 A | 2.1% |
| 0.30 A rms | none | 0.072 rad/s | 0.199 A | 2.2% |
| 0.30 A rms | 2000 Hz | 0.074 rad/s | 0.194 A | 2.2% |
| 0.30 A rms | 1000 Hz | 0.078 rad/s | 0.205 A | 2.2% |

Current loop 1000 Hz, speed loop 100 Hz, noise and filter as listed. The noise is assumed, the same 0.30 A rms the sensing section uses. It reaches both loops: current ripple 0.199 A and speed ripple 0.072 rad/s against a clean 0.000 and 0.000. The filter that is worth having on the current loop alone buys almost nothing here - 0.194 A at 2 kHz - and the dip on the load step does not move (2.1% clean, 2.2% with noise). At a ten-to-one ratio the outer loop is too slow to see the noise the inner loop rejects, which is the same reason this cascade tolerates a stale current reading that the current loop alone would not.
```

The noise is visible in both loops and the filter is not what fixes it: at a 10:1 ratio the outer
loop is too slow to see what the inner loop rejects, so the load dip does not move (2.1% clean, 2.2%
with noise) and the filter buys 0.005 A of ripple at 2 kHz. That is the same reason this cascade
tolerates two control periods of stale current that the current loop alone would not.

### The same question for the speed loop

The current loop models two control periods of transport delay. The speed loop modelled none, which
is the same omission one level up: an encoder or an observer hands the outer loop a number from
several loop periods ago, and the loop cannot tell. `cascade --delay-sweep` measures what that costs,
against the outer loop's own bandwidth.

```bash
python3 -m focsim cascade --delay-sweep --delay-ms 2.0
```

```
| speed bandwidth | overshoot, clean | overshoot, 2.0 ms stale | cost |
| --- | --- | --- | --- |
| 40 Hz | -0.1% | 1.6% | +1.7 points |
| 80 Hz | -0.0% | 5.2% | +5.3 points |
| 160 Hz | -0.0% | 7.2% | +7.2 points |
| 320 Hz | 0.5% | 8.2% | +7.7 points |
```

Two milliseconds is four speed-loop periods, and at the 40 Hz the ten-to-one rule asks for it is
nearly free: 1.7 points of overshoot. Push the outer loop to 320 Hz, which the ratio table above
shows costs margin on its own, and the same delay adds 7.7 points on top. A fixed delay is a larger
share of a shorter period, so the two costs compound rather than adding up independently. That is the
argument for the ten-to-one rule stated in time rather than in degrees: at 40 Hz the loop has 25 ms
between decisions and does not care about 2; at 320 Hz it has 3 ms and does.

### What a finite duty resolution costs

Every loop above is designed with a continuous voltage: the PI asks for 3.47 V and the winding gets
3.47 V. A bridge cannot do that. It writes an integer duty count, so the voltage it applies is a
multiple of `2*vmax/2**bits` and the error the PI is trying to null is invisible to it until the
error is worth one step. `sensing --duty-sweep` measures the two ways that shows up, ripple around
the reference and a steady offset from it:

```bash
python3 -m focsim sensing --duty-sweep
```

```
| duty resolution | voltage step | current ripple | offset from the reference | overshoot | 10-90% rise |
| --- | --- | --- | --- | --- | --- |
| continuous | - | 0.0000 A | -0.0 mA | 8.1% | 200 us |
| 12 bits | 4.7 mV | 0.0044 A | -0.6 mA | 8.1% | 200 us |
| 10 bits | 18.9 mV | 0.0155 A | +0.5 mA | 8.1% | 200 us |
| 8 bits | 75.8 mV | 0.0592 A | +6.8 mA | 8.3% | 200 us |
| 6 bits | 303.1 mV | 0.0016 A | +50.3 mA | 9.3% | 200 us |

Current loop 700 Hz holding 5.0 A, driven by a bridge whose duty is an integer count. The ripple is small in absolute terms and it grows as the step grows - 0.0044 A at 12 bits, 0.0592 A at 8 - but the number that matters is the offset: +6.8 mA at 8 bits and +50.3 mA at 6, where the loop stops dithering and settles a whole step off the reference. The continuous column is the model the rest of this repo uses, and the only one with no offset at all. What the resolution barely touches is the dynamics: the overshoot goes from 8.1% continuous to 9.3% at 6 bits, and the 10-90% rise stays at 200 us across every column, because the loop is still the same loop. The bridge resolution costs accuracy, not speed.

```

Read the last row again: at 6 bits the ripple *falls* to 0.0016 A while the offset grows to 1% of
the reference, because the loop has stopped dithering around it and settled into a slow oscillation
one step wide. A coarse bridge does not show up as a noisy trace, it shows up as a current that is
quietly not the one you asked for, which is the harder version to notice on a scope.

The two right-hand columns are there to close the obvious worry, which is that a coarse duty would
also slow the loop down. It does not: the 10-90% rise is 200 us in every row, and the overshoot only
creeps from 8.1% to 9.3% at six bits. A bridge with poor resolution costs steady accuracy, and a
loop designed against a continuous voltage still has the dynamics it was designed for.

Six bits is deliberately worse than anything on a modern drive; 10 to 12 bits is where a small
inverter sits, and there the offset is under 1 mA on this plant. What the table is for is knowing
which end of that range your loop is on before blaming the tuning for an offset the bridge owns.

### The ripple inside a switching period

Everything above is an average-value model: it computes one voltage per control period and applies
it for the whole period. A bridge does not do that. It switches, and while the duty is on the current
rises and while it is off the current falls, so the winding carries a sawtooth the model never shows.
That sawtooth is what a shunt samples, and its size is `vdc * D * (1 - D) * Ts / L` peak to peak,
largest at 50% duty.

```bash
python3 -m focsim sensing --ripple-sweep
```

```
| switching frequency | 2 A | 5 A | 30 A |
| --- | --- | --- | --- |
| 10 kHz | 9.33 A (466%) | 9.29 A (186%) | 7.62 A (25%) |
| 20 kHz | 4.66 A (233%) | 4.64 A (93%) | 3.81 A (13%) |
| 40 kHz | 2.33 A (117%) | 2.32 A (46%) | 1.90 A (6%) |

Peak-to-peak current ripple inside one switching period, from `vdc * D * (1 - D) * Ts / L`, with the duty the winding needs at that current. The bracket is the ripple as a fraction of the current asked for. The average-value model this repo runs leaves all of this out, and the worst cell is the light one: at 10 kHz holding 2 A this winding ripples 9.33 A peak to peak, 466% of the reference, which is more than the current itself. It falls as the current rises, because the duty moves away from 0.5 and the fraction is divided by a bigger number: the ripple is a property of the bus, the winding and the rate, not of the load. Compare it with the duty-resolution offset above, which is milliamps: on this winding the ripple is what a shunt sees, and the resolution is not.
```

Read the light-load column twice: at 20 kHz holding 5 A this winding ripples 4.64 A peak to peak,
93% of the reference, and at 2 A the sawtooth is more than twice the current itself, so the loop is
regulating a signal that crosses zero every period. Put beside the duty-resolution table above, that ordering is the point: the resolution's offset is
milliamps, the ripple is amps. On this winding the ripple is what a shunt sees, and the resolution
is a rounding error on top of it. It is also why the light-load current loop is the hard one: at 2 A
the sawtooth is larger than the mean current, so the loop is regulating a signal that crosses zero
every period.

### What a wrong bus voltage does to the fit

The fit divides the current rise by the voltage the drive believes it applied. If the real bus is
higher than the number in the recording, the winding saw more volts than the fit credits it with,
and the extra current has to be explained by something: the resistance comes back low. The Limits
said so in one line; `autotune --bus-error-sweep` measures it.

```bash
python3 -m focsim autotune --bus-error-sweep
```

```
| bus error | R read back | R error | L read back | L error |
| --- | --- | --- | --- | --- |
| +0% | 0.1201 ohm (true 0.1200) | +0.0% | 45.0 uH (true 45.0) | +0.1% |
| +2% | 0.1177 ohm (true 0.1200) | -1.9% | 44.2 uH (true 45.0) | -1.9% |
| +5% | 0.1143 ohm (true 0.1200) | -4.7% | 42.9 uH (true 45.0) | -4.7% |
| +10% | 0.1091 ohm (true 0.1200) | -9.0% | 40.9 uH (true 45.0) | -9.0% |

The same recording, with the voltage it is told about scaled by the error in the first column. Resistance comes back -4.7% at a 5% bus error and -9.0% at 10%, and the inductance comes back by the same fraction - -4.7% at 5% - because the time constant is read off the shape of the rise while the voltage only sets its scale: L = tau * R, so a wrong volt is a wrong ohm and a wrong microhenry together. That is why this one is easy to miss: the fit still looks self-consistent, and both parameters are simply scaled. The Limits said a bus 5% high reads as 4.8% low resistance; measured here it is 4.7%. A drive that measures its own bus, or a recording that carries the measured one, has none of this.

```

That both parameters move together is the useful part. A scaled fit does not look wrong: the curve
goes through the recording, the residuals are small, and the only symptom is that the resistance and
the inductance are both 5% off in the same direction. It shows up later, as a current loop designed
for a winding that does not exist.

### What the switching cycle does that the average model cannot

Every model above applies the voltage the PI asked for. A leg cannot: it is on for a fraction of the
period, and around every transition both switches are off for the dead time, during which the current
freewheels through a diode and the leg sits at the rail the current is flowing away from. At the
average-value level that is a constant voltage error, and the Limits section says the integrator
absorbs it - which was an argument, not a measurement. `focsim switching` integrates the period
itself at a fine step and puts the dead time where it belongs, with the diode's own forward drop in
the interval where a diode is what carries the current, and with the two things that decide whether a
small reference can be held at all - where in the period the current is measured, how long the
amplifier's blanking window keeps it from being measured, the diode stopping the current at zero
instead of letting it reverse, and a sense filter inside the loop:

```bash
python3 -m focsim losses              # what the bridge costs, and where switching overtakes conduction
python3 -m focsim switching --motor servo-small
```

```
| reference | settles without dead time | with 1.0 us | change | ripple |
| --- | --- | --- | --- | --- |
| 5.00 A | 4.996 A | 4.996 A | 0 mA | 0.48 A |
| 1.00 A | 0.992 A | 0.992 A | 0 mA | 0.71 A |
| 0.20 A | 0.192 A | 0.180 A | -13 mA | 0.71 A |
| 0.05 A | 0.041 A | 0.031 A | -10 mA | 0.71 A |

| speed | back-EMF | duty | settles without dead time | with 1.0 us | change | ripple |
| --- | --- | --- | --- | --- | --- | --- |
| 0 rpm | 0.00 V | 0.79 | 4.996 A | 4.996 A | 0 mA | 0.48 A |
| 1910 rpm | 2.40 V | 0.96 | 4.999 A | 4.999 A | 0 mA | 0.13 A |
| 3820 rpm | 4.80 V | 1.14 | 2.660 A | 2.400 A | -260 mA | 0.04 A |
| 4584 rpm | 5.76 V | 1.20 | 1.460 A | 1.200 A | -260 mA | 0.04 A |

First table: 700 Hz current loop at standstill, 1.0 us of dead time worth 0.28 V against
13.86 V of rail. It moves the settled current by 0 mA at the rating and -10 mA at 0.05 A -
nothing - because the loop has volts to spare and the integrator absorbs a constant voltage
error within a few periods. That is what the average-value model said it would do, and at
this operating point it was right. What the small references show is not dead time at all:
the switching ripple is 0.71 A peak to peak, so a 0.20 A reference is inside its own ripple
and the loop cannot hold it, whatever the dead time is doing.

Second table: the same 5.0 A reference at speed. Up to 1910 rpm the loop still has headroom
and the dead time is absorbed as before (+0 mA). From 3820 rpm the voltage the reference
needs is past the rail - duty would have to be 1.14 - so the command sits at the limit, the
integrator can no longer absorb anything, and the same dead time shows up directly: 2.400 A
against 2.660 A, -260 mA, at 4584 rpm. The dead time did not change; what changed is whether
the loop had the volts to compensate it.

| reference | speed | ideal bridge | with a 0.7 V diode drop | change |
| --- | --- | --- | --- | --- |
| 5.00 A | standstill | 4.996 A | 4.996 A | 0 mA |
| 1.00 A | standstill | 0.992 A | 0.993 A | +1 mA |
| 0.20 A | standstill | 0.180 A | 0.179 A | 0 mA |
| 0.05 A | standstill | 0.031 A | 0.030 A | -1 mA |
| 5.00 A | 1910 rpm | 4.999 A | 4.999 A | 0 mA |
| 5.00 A | 3820 rpm | 2.400 A | 2.387 A | -13 mA |
| 5.00 A | 4584 rpm | 1.200 A | 1.187 A | -13 mA |

Third table: the diode drop, which the model did not have. A real leg sits a diode drop past
the rail while a diode carries it; here that is 0.7 V. It is worth 0 mA at 5.00 A and -1 mA
at 0.05 A, and -13 mA at the rail - small everywhere, because the drop only acts during the
dead interval, which is 1.0 us of a 50 us period. So the device is not what limits this loop
either: with headroom the integrator absorbs it like the dead time, and at the rail it is a
tenth of what the dead time costs there.

| reference | phase 0.00 | phase 0.25 | phase 0.50 | phase 0.75 | phase 1.00 |
| --- | --- | --- | --- | --- | --- |
| 5.00 A | 5.224 A | 5.110 A | 4.996 A | 4.880 A | 4.763 A |
| 1.00 A | 1.339 A | 1.162 A | 0.992 A | 0.824 A | 0.656 A |
| 0.20 A | 0.545 A | 0.364 A | 0.180 A | 0.016 A | -0.147 A |
| 0.05 A | 0.396 A | 0.201 A | 0.031 A | -0.137 A | -0.297 A |

Fourth table: where in the on-time the current is measured, which the loop cannot see. The
ripple is a triangle, so its mean is at the middle of the on interval and a sample there is
the honest one: 4.996 A for a 5.00 A reference, -4 mA. Sample at the start of the on
interval - where a drive that reads the counter zero lands - and the same loop settles at
5.224 A, +224 mA; at the end, 4.763 A, -237 mA. The bias is about half the ripple and it
changes sign, so it is not a gain error a tuning exercise could remove. At 0.05 A the two
ends of the interval are 0.396 A and -0.297 A, which is the whole reference and then some:
the measurement instant decides whether that reference is held at all.

| reference | current free to reverse | diode stops it at zero | change |
| --- | --- | --- | --- |
| 5.00 A | 4.996 A | 4.996 A | 0 mA |
| 1.00 A | 0.992 A | 0.992 A | 0 mA |
| 0.20 A | 0.180 A | 0.180 A | -1 mA |
| 0.05 A | 0.031 A | 0.031 A | 0 mA |

Fifth table: the diode's one-way conduction. While both switches are off the current
freewheels until it reaches zero and then stops, because the diode carrying it cannot
conduct the other way. It is worth +0 mA at 5.00 A and no more than -1 mA anywhere in the
sweep: the freewheel window is 1.0 us of a 50 us period, and a current that crosses zero
inside it has the rest of the on-time to be driven back. So the device is not the reason a
small reference cannot be held either; the measurement instant and the ripple are.

| reference | sample at | 0 us blanking | 1 us blanking | 2 us blanking | 5 us blanking |
| --- | --- | --- | --- | --- | --- |
| 5.00 A | start of on | 5.224 A | 5.213 A * | 5.202 A * | 5.165 A * |
| 5.00 A | middle of on | 4.996 A | 4.996 A | 4.996 A | 4.996 A |
| 0.05 A | start of on | 0.396 A | 0.367 A * | 0.320 A * | 0.229 A * |
| 0.05 A | middle of on | 0.031 A | 0.031 A | 0.031 A | 0.031 A |

Sixth table: the blanking window, which is why a drive does not sample at the edge. Sampling
at the start of the on interval settles 5.224 A for a 5.00 A reference with no blanking and
5.165 A with 5 us of it - the blanking pushes the sample up the ramp and recovers part of
the bias, but it cannot reach the middle of a 24.5 us on interval. The centre-aligned sample
does not move at all across the same range (4.996 A), because the blanking never reaches it.
So the blanking is not a cost on top of the sampling choice; it is the reason the choice is
the middle.

| loop bandwidth | tau 0 us | tau 20 us | tau 50 us | tau 100 us | tau 200 us |
| --- | --- | --- | --- | --- | --- |
| 700 Hz | 0.48 A | 0.48 A | 0.46 A | 0.49 A | 0.50 A |
| 1500 Hz | 0.48 A | 0.48 A | 0.46 A | 0.49 A | 0.53 A |
| 3000 Hz | 0.48 A | 0.50 A | 1.42 A | 2.35 A | 3.00 A |

Seventh table: a first-order filter on the current the loop sees, which the average-value
design does not have. The cells are the peak-to-peak ripple at a 5.00 A reference, and the
settled mean stays within 99 mA of the reference in every cell. At 700 Hz the filter is
invisible - 0.48 A of ripple with none and 0.50 A with 200 us - because the loop is slow
enough that the lag is nothing at its crossover. At 3000 Hz the same 200 us lag turns 0.48 A
into 3.00 A: a filter inside the loop is phase margin, and a design done on the average-
value plant cannot see it. So the bandwidth a design table quotes is the bandwidth available
without a filter, and the filter is what decides how much of it survives.
```

## Field weakening above base speed

The coupling section found the speed at which the bus runs out. Past that point the drive is
voltage-limited and iq cannot follow its reference any more, unless the d axis gives something up:
a negative id pushes flux out of the machine, lowers the back-EMF at the same speed, and buys
speed. It is not free, because id comes out of the same current circle as iq.

```bash
python3 -m focsim fieldweakening --motor 5065-hub --current 5 --imax 10
```

```
5065-hub: iq 5.0 A, 10.0 A of current headroom, bus 27.7 V.

| electrical speed | mechanical speed | id needed | bus used | fits |
| --- | --- | --- | --- | --- |
| 1497 Hz | 12835 rpm | -8.66 A | 66% | yes |
| 1730 Hz | 14829 rpm | -8.66 A | 76% | yes |
| 1963 Hz | 16823 rpm | -8.66 A | 87% | yes |
| 2195 Hz | 18816 rpm | -8.66 A | 97% | yes |
| 2288 Hz | 19614 rpm | -8.66 A | 101% | no |

Base speed 1497 Hz (12835 rpm), field-weakened ceiling 2273 Hz (19481 rpm): +51.8%, at an id of
-8.66 A.
```

<p align="center">
  <img src="results/fieldweakening.png" alt="left: the current circle and the voltage ellipses at 1497 and 2273 Hz, with the same iq reached at id = -8.7 A; right: base speed against field-weakened speed for the three example motors, +64.9, +51.8 and +1.6 percent" width="900">
</p>

<p align="center">
  <sub>Left: at base speed the iq = 5 A point sits inside the voltage limit with id = 0. At 2273 Hz
  the limit has moved left and the same iq only fits at id = -8.7 A. Right: what that is worth on
  the three example motors, from 10 A of headroom.</sub>
</p>

The gain is 52% here, 65% on the drone motor and 1.6% on the servo, and what it turns on is one
ratio: `L*id*p/ke`, the fraction of the magnet flux the d-axis current cancels. On this motor an id
of -8.66 A cancels about a third of it, so the voltage that held 1497 Hz holds 2273 Hz. The
high-resistance servo has almost nothing to cancel, because its ke is large next to its inductance,
so its current headroom goes on holding iq instead: it gets 1.6% and its id never passes 1 A.

**Correction.** Earlier versions of this section reported +5.4, +6.0 and +0.1 percent, under a
headline that field weakening was worth "about 6%, not the factor of two a textbook chapter
suggests". Those numbers came from a unit error. `ke` is V per *mechanical* rad/s, which is what
`motor.py` documents and what the simulations use, and this module and the coupling sweep were
multiplying it by the *electrical* frequency. That overstates the back-EMF by the pole-pair count, so
the base speed came out seven times too low on all three example motors and the gain was measured
from the wrong operating point. The textbook reading was right and this repository was wrong. It was
found by a torque sweep returning zero torque everywhere above base speed, which is not a physical
answer; `test_the_two_ke_conventions_agree` now pins the steady-state modules to the mechanical
convention so it cannot drift back.

Two smaller things this pins down. The base speed here is the exact root of
`(we L iq)^2 + (R iq + ke we / p)^2 = vmax^2`, which is 1497 Hz; adding the two voltage terms instead
of squaring them, as the coupling sweep does, gives 1264 Hz. The linear version is the conservative
one, and it is now checked against the exact root in the test file. And the ceiling is a
one-dimensional search, because for a fixed speed the voltage magnitude is a quadratic in id with a
closed-form minimum, so the best id is computed rather than stepped.

Saturation is the reason that 52% is optimistic. Every number above treats L as a constant, so the
flux the d axis cancels grows with id and stops only at the current circle; in a real winding the
iron saturates, L falls as the current rises, and each further amp of id cancels less than the one
before. The module takes a knee: `i_sat_a` is the current at which the inductance has halved, with
`L = L0 / (1 + |i| / i_sat)`, so the flux the winding carries approaches `L0 * i_sat` instead of
growing without bound. `--i-sat` sets one knee on the same command; the sweep below is the honest
way to read it. `--sat-sweep` asks the same question at several knees and prints the
constant-L machine as its first row:

```bash
python3 -m focsim fieldweakening --motor 5065-hub --current 5 --imax 10 --sat-sweep
```

```
5065-hub: iq 5.0 A, 10.0 A of current headroom, inductance halving at each `i_sat`.

| L halves at | base speed | ceiling | gain | id at ceiling | flux cancelled | flux ceiling |
| --- | --- | --- | --- | --- | --- | --- |
| never | 1497 Hz | 2273 Hz | +51.8% | -8.66 A | 1.04 mWb | none |
| 40 A | 1504 Hz | 2092 Hz | +39.1% | -8.66 A | 0.83 mWb | 4.80 mWb |
| 20 A | 1509 Hz | 1980 Hz | +31.2% | -8.66 A | 0.69 mWb | 2.40 mWb |
| 10 A | 1515 Hz | 1851 Hz | +22.2% | -8.66 A | 0.52 mWb | 1.20 mWb |
| 5 A | 1522 Hz | 1733 Hz | +13.9% | -8.66 A | 0.35 mWb | 0.60 mWb |
```

The gain falls with the knee; the id does not move. At every knee the best id is still the floor of
the current circle, -8.66 A, because weakening is still the only thing that buys speed above base
speed and it is still worth using all of it. What changes is what each amp buys: on this motor a
knee at 10 A, a current the drive already runs at, takes the gain from 52% to 22%, and at 5 A it is
14%. The drone motor loses the same share of a bigger number, 65% to 27% at 10 A, and the servo,
which had 1.6% to begin with, is down to 0.8%.

Two things the table makes explicit. The base speed moves the other way, up 1% to 2%, because a
saturating winding has less reactance drop at iq to overcome before the back-EMF fills the bus, so
the ceiling is measured from a slightly higher floor. And the last column is the flux the d axis
could ever cancel, `L0 * i_sat`, not the flux it does cancel: at these knees the current circle
binds first, so that bound is approached only when the peak current is far above the knee. The knee
itself is a model and not a measurement - nothing here knows where a real winding saturates, which
is why the table sweeps it rather than quoting one value.

### What a controller does with that ceiling

Everything above is the voltage equation, and an equation holds the id it asks for. A drive has to:
the d-axis current is a loop like any other, and at the top of the range the bus is nearly spent, so
the question is what a PI can actually hold there. `--sim-hold` takes the solver's operating point,
hands the id the drive needs - the smallest one that fits, not the one that minimises voltage - to
the d axis, and asks the same car whether both references come back:

```bash
python3 -m focsim fieldweakening --motor 5065-hub --sim-hold
```

```
| electrical frequency | id the drive needs | id error | q error | settled after | voltage used | current used |
| --- | --- | --- | --- | --- | --- | --- |
| 1364 Hz (60% of the ceiling) | +0.00 A | +0.00 A | +0.00 A | 0.5 ms | 61% | 5.0 A (50%) |
| 1818 Hz (80% of the ceiling) | -4.45 A | +0.00 A | +0.00 A | 2.1 ms | 80% | 6.7 A (67%) |
| 2045 Hz (90% of the ceiling) | -6.78 A | +0.00 A | +0.00 A | 2.3 ms | 90% | 8.4 A (84%) |
| 2273 Hz (100% of the ceiling) | -8.66 A | +0.00 A | +0.00 A | 2.5 ms | 100% | 10.0 A (100%) |

| current bandwidth | holds both to | of the solver's ceiling |
| --- | --- | --- |
| 1000 Hz | 2297 Hz | 101% |
| 2000 Hz | 2297 Hz | 101% |
| 3000 Hz | 2297 Hz | 101% |

The last column is the current circle: the ceiling is where the bus and the winding run out
at the same time, -8.7 A of it on the d axis and 5.0 A on the q, which is the whole 10 A
rating with nothing left over. So the field-weakening ceiling is not a voltage ceiling with
current to spare - it is the corner where both limits are met.

The solver puts the ceiling at 2273 Hz, 52% above the 1497 Hz base speed, and the loop holds
every one of these points to 2297 Hz - 101% of the solver's ceiling and 53% above base
speed. So field weakening is not the place this drive runs out of loop: the rows above are
all at or under the bus, and the loop tracks them with an id error of zero. The ceiling does
not move with bandwidth either (0 Hz across the three rows), because what limits it is the
equations, not the gains.
```

That is the ceiling the section above should be read against, and it is the same number: a
controller asked to hold the point holds every row of the table, to 101% of the solver's 2273 Hz,
with an id error of zero. That was not true before this cycle, and the difference is one line of
anti-windup rather than anything about field weakening.

The story is worth keeping because it is how the number moved. The first version of this run held
only 1% above base speed, and the cause was in `coupling.simulate`: when the voltage vector hits the
bus it froze both integrators, which is the textbook anti-windup and the wrong one here, because the
d axis is the field-weakening actuator and the q axis is what saturates. Freezing both meant the d
integrator could never wind up to the id that would unload the q axis, so the loop settled at the
bus limit with id short of what the equations ask for - a trap it could not integrate its way out of,
by construction. Letting the d integrator keep integrating at the limit takes the ceiling from
1590 Hz to 2297 Hz and the id error from 0.55 A to zero. A second bug came out of the same
investigation and is fixed beside it: the q axis had no `we*L*id` feedforward while the d axis had
its own cross term cancelled, worth 70 Hz of the ceiling on its own.

The current column is the other limit, and it is what makes the ceiling a corner rather than a wall:
at the solver's ceiling the drive is using 10.0 A of its 10 A rating, 8.66 A on the d axis and 5 A
on the q, so the bus and the winding run out at the same time. Field weakening is not buying voltage
with current that was spare; it is trading the last of the current circle for the last of the bus.

The settling column is the one the previous version of this block could not answer: how long the loop
takes to get there. Below base speed it is half a millisecond; at the solver's ceiling it is 2.5 ms,
so a tenth of the 20 ms run goes into reaching the point and the rest is the loop sitting on it. A
drive that took the whole run to arrive would hold the same steady state and be useless, which is why
the number belongs beside the error rather than in a footnote.

What the block cannot say is how much of this survives a real drive. It is a decoupled PI with a
fixed id reference: a controller whose id reference moves with the error, a saturating inductance or
a slower inner loop would all settle somewhere else, and the anti-windup that fixed the trap is one
choice among several. The settling time is measured on this plant with no delay in the measurement
and no filtering, so a real sensing chain would add to it. Read it as one motor at one current with
this controller, not as a limit of field weakening in general.

## Tuning from a measurement

Every section above starts from R and L. A drive does not have them: it has a nameplate, a winding
hotter than the datasheet says, and a tolerance on both. The usual way to get them is to hold the
rotor still, step the voltage on one axis, record the current, and fit the first-order rise, because
at standstill

    i(t) = (v/R) * (1 - exp(-(t - td)/tau)),  tau = L/R

so R comes from the final current and L from the time constant. `focsim/autotune.py` does that fit
without scipy: for each candidate delay and time constant the amplitude and offset are linear, so
they come out of a 2x2 least-squares solve, and only the two nonlinear parameters are searched.

```bash
python3 -m focsim autotune --noise 0.05
```

| motor | R | L | R error | L error, delay free | L error, delay fixed |
| --- | --- | --- | --- | --- | --- |
| 2207-drone | 0.120 ohm | 45 uH | 0.18% | 1.22% | 0.65% |
| 5065-hub | 0.050 ohm | 120 uH | 0.05% | 0.39% | 0.30% |
| servo-small | 0.800 ohm | 250 uH | 0.18% | 1.35% | 0.73% |

Ten seeds a point at 0.05 A rms of current-sense noise, 20 kHz sampling, two control periods of
delay. R is easy: its error is the noise on the final value, and it is under 0.4% even at 0.1 A rms.
L is the hard one, and not for the reason the noise level suggests.

<p align="center">
  <img src="results/autotune.png" alt="left: a recorded voltage step with the true plant and both fits over it, indistinguishable at that scale; right: the error in the identified L against sense noise for three motors, roughly doubling when the fit has to search for the delay instead of being told it" width="900">
</p>

The delay and the time constant trade against each other: a later delay with a shorter time constant
fits a noisy rise almost as well as the truth does, so a fit that searches for the delay spends part
of its noise budget on that trade. The drive commanded the step, so it knows the delay; hand it to
the fit and the error roughly halves. At 0.1 A rms the drone motor goes from 2.91% to 1.45% and the
servo from 4.30% to 1.22%. That is the difference between a number you can design with and one you
should not.

The loop is what the number is for. Designed from the fitted parameters and run on the true plant,
overshoot moves by at most 0.37 percentage points against the loop designed from the true ones,
across all three motors and all four noise levels, and the rise time does not move at all.

The standstill condition is load bearing, and it is worth seeing what happens without it.
`record_step` takes `we_rad_s`, the electrical frequency the machine is already running at. Off zero
the q axis is no longer the whole plant: `vd` is zero, so the d axis fills up to `we L iq / R` while
the step runs, and the q response stops being a first-order curve. The fit does not come back with a
biased R. It comes back with nothing.

```bash
python3 -m focsim autotune --we-hz 0 200 700 --motors 2207-drone
```
```
motor         we (Hz)   first-order fit          coupled fit
2207-drone          0   R 0.1200, L 44.8 uH      R 0.1200, L 45.0 uH
2207-drone        200   no usable rise           R 0.1200, L 45.0 uH
2207-drone        700   no usable rise           R 0.1200, L 45.0 uH

A step taken while the machine is turning is not a standstill step: the d axis fills while the q current rises, so the first-order fit has nothing to fit and refuses. The coupled fit integrates both axes with the back-EMF term and recovers R and L anyway, from the same recording.
```

| electrical frequency | fit |
| --- | --- |
| 0 Hz | R to 0.00%, L to 0.33% |
| 200 Hz | no fit |
| 400 Hz | no fit |
| 700 Hz | no fit |
| 1400 Hz | no fit |

The numbers behind that table are worth stating, because the failure is not subtle. On the drone motor
the step is 0.6 V and the back-EMF at 200 Hz is 7.3 V, so the current never rises at all: it reverses
and ends at -46 A. R taken from the final current there is -0.013 ohm. A fit that returned a number
would look exactly like a good one, and nothing in its output would say it was measuring back-EMF and
not resistance.

Refusing is the right failure for the first-order model, and the information is still in the
recording, just in a different model. `fit_step_coupled` integrates both axes with the back-EMF term
and fits R and L to the same trace by Gauss-Newton, taking the frequency and the flux linkage from the
recording rather than from the fit:

| electrical frequency | first-order fit | coupled fit | R error | L error |
| --- | --- | --- | --- | --- |
| 0 Hz | R 0.1200, L 44.8 uH | R 0.1200, L 45.0 uH | 0.05% | 0.19% |
| 200 Hz | no usable rise | R 0.1200, L 45.0 uH | 0.04% | 0.05% |
| 700 Hz | no usable rise | R 0.1200, L 45.0 uH | 0.02% | 0.01% |
| 1400 Hz | no usable rise | R 0.1200, L 45.0 uH | 0.02% | 0.01% |

Median of five seeds at 0.05 A rms of sense noise, against a true 0.1200 ohm and 45.0 uH. The coupled
fit is better than the standstill fit even at standstill, which is not a surprise: it is given a
richer model and the same data. What it buys is that the experiment no longer has to be done with the
rotor held still, which is the case a drive cannot always arrange.

The caveat is the one that applies to every number in this section. The recording is made by the same
coupled model that is then fitted to it, so these errors are a floor, not an accuracy claim: a real
winding at 1400 Hz has saturation, eddy currents and a temperature gradient that this model does not.

## What that fit returns when the winding saturates

The Limits say the autotune recording is synthetic and that saturation is absent from it. It is in
now, and the fit is unchanged: the recording is made with the plant `sim` integrates, where the flux is
`L0 i / (1 + (i/i_knee)^2)` and the inductance the voltage equation sees is its slope, and then the same
R-and-L fit reads it back. The question is not whether the fit works - it is what number a drive gets
when the winding it stepped is not linear.

```bash
python3 -m focsim autotune --sat-fit --motors 5065-hub
```

| knee | step, of the knee | voltage | current reached | R from the fit | against R | L from the fit | against L0 | the static L there | the incremental L there | the fit's residual |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| none | 0.25 | 0.12 V | 2.49 A | 50.0 mohm | 1.000x | 119.9 uH | 0.999x | 1.000x | 1.000x | 0.7 mA |
| none | 0.50 | 0.25 V | 4.99 A | 50.0 mohm | 1.000x | 119.9 uH | 0.999x | 1.000x | 1.000x | 0.7 mA |
| none | 0.75 | 0.38 V | 7.48 A | 50.0 mohm | 1.000x | 119.9 uH | 0.999x | 1.000x | 1.000x | 0.7 mA |
| none | 0.90 | 0.45 V | 8.98 A | 50.0 mohm | 1.000x | 119.9 uH | 1.000x | 1.000x | 1.000x | 0.7 mA |
| 10 A | 0.25 | 0.12 V | 2.50 A | 49.8 mohm | 0.995x | 113.8 uH | 0.949x | 0.941x | 0.831x | 8.9 mA |
| 10 A | 0.50 | 0.25 V | 5.00 A | 49.4 mohm | 0.988x | 96.9 uH | 0.807x | 0.800x | 0.480x | 74.1 mA |
| 10 A | 0.75 | 0.38 V | 7.50 A | 49.3 mohm | 0.986x | 75.6 uH | 0.630x | 0.640x | 0.179x | 237.7 mA |
| 10 A | 0.90 | 0.45 V | 9.00 A | 49.4 mohm | 0.987x | 63.9 uH | 0.532x | 0.553x | 0.058x | 385.7 mA |
| 20 A | 0.25 | 0.25 V | 5.00 A | 49.8 mohm | 0.995x | 113.8 uH | 0.949x | 0.941x | 0.831x | 17.9 mA |
| 20 A | 0.50 | 0.50 V | 10.00 A | 49.4 mohm | 0.988x | 96.9 uH | 0.807x | 0.800x | 0.480x | 148.2 mA |
| 20 A | 0.75 | 0.75 V | 15.00 A | 49.3 mohm | 0.986x | 75.6 uH | 0.630x | 0.640x | 0.179x | 475.4 mA |
| 20 A | 0.90 | 0.90 V | 18.00 A | 49.3 mohm | 0.987x | 63.9 uH | 0.532x | 0.552x | 0.058x | 771.0 mA |
| 40 A | 0.25 | 0.50 V | 9.99 A | 49.8 mohm | 0.995x | 113.8 uH | 0.949x | 0.941x | 0.831x | 35.8 mA |
| 40 A | 0.50 | 1.00 V | 20.00 A | 49.4 mohm | 0.988x | 96.9 uH | 0.807x | 0.800x | 0.480x | 296.2 mA |
| 40 A | 0.75 | 1.50 V | 30.00 A | 49.3 mohm | 0.986x | 75.6 uH | 0.630x | 0.640x | 0.179x | 950.8 mA |
| 40 A | 0.90 | 1.80 V | 36.00 A | 49.3 mohm | 0.987x | 63.9 uH | 0.532x | 0.552x | 0.058x | 1542.2 mA |

The control is the top block: on the linear winding the fit returns 0.999 to 1.000 of L0 and
1.000 to 1.000 of R whatever the step size is, with a residual of 0.7 mA, so a step size
that moves the answer is the saturation and not the fit. Against a knee the L it returns
falls with the step: 0.95x L0 at a quarter of a 20 A knee and 0.53x at nine tenths of it,
which is 47% low. R barely moves - it comes back within 1.5% of the truth in every row,
because the final current is what sets it and the final current is right. The two columns
before the residual are the test of what the number means, and the first explanation tried
was wrong: the fit is nowhere near the incremental inductance at the current it reached,
0.06x there against the fit's 0.53x - it lands on the static inductance at that current
instead, 0.55x against 0.53x, within a couple of percent. So an autotune that steps to nine
tenths of the knee hands back a winding whose inductance is nine times what the voltage
equation was integrating at the top of the step, and a loop designed on it is designed for
the wrong plant. The residual is the warning the fit gives you: 1542 mA against 0.7 mA on
the linear winding, and nothing in the R and L it returns tells you which case you are in.

The step is set as the voltage that would give the same fraction of the knee on a linear winding, and
every knee gives the same row shape because the plant is scale-free in the current over the knee - so
the 10 A, 20 A and 40 A blocks are the same experiment at three sizes, which is the check that the
table is not hiding a knee in the answer. The control is the linear winding at the top: same steps, and
the fit returns R and L to three figures whatever the step size is.


## Reproduce it

```bash
# 1. design the loops and print the table
python3 -m focsim design

# 2. run the experiments and write results/*.json plus results/design.md
python3 -m focsim report

# 2b. what the control rate costs the loop, at four rates
python3 -m focsim design --rate-sweep --json > results/rate_sweep.json

# 3. rebuild every figure in this README from the committed result files
python3 tools/make_figures.py

# 4. rebuild the demo page, then re-capture the picture of it
python3 tools/build_demo.py
python3 tools/make_screenshot.py   # needs headless Chrome

# 5. design for a motor you have parameters for
python3 -m focsim tune --resistance-mohm 120 --inductance-uh 45 --ke 0.00584 \
    --inertia 5e-6 --vdc 16.8

# 6. measure what the missing d axis would cost at the speeds the bus allows
python3 -m focsim coupling --motor 5065-hub
# ... and in the speed cascade, at one operating point and across the current limit
python3 -m focsim coupling --speed --limit 4.0 --load 0.02
python3 -m focsim coupling --sweep-limits --load 0.02

# 7. what a negative d-axis current buys above base speed
python3 -m focsim fieldweakening --motor 5065-hub --current 5 --imax 10

# 8. what current-sense noise costs, and what the filter that hides it costs
python3 -m focsim sensing --noise 0.3 --json > results/sensing.json
python3 -m focsim sensing --motor 2207-drone --feedback-delay-sweep   # a current reading that is late
python3 -m focsim cascade --motor 2207-drone --current-delay-sweep   # the same delay inside the speed loop
python3 -m focsim cascade --motor 2207-drone --noise-sweep   # and the sense noise, seen from the speed loop

# 9b. what the speed/current bandwidth ratio costs
python3 -m focsim cascade --motor 2207-drone --current-bandwidth 1000
python3 -m focsim cascade --motor 2207-drone --small-step   # and a step the current limit never reaches
python3 -m focsim cascade --delay-sweep --delay-ms 2.0   # what a stale speed measurement costs

# 9. identify R and L from a recorded voltage step, then design from the fit
python3 -m focsim autotune --noise 0.05 --json > results/autotune.json
python3 -m focsim autotune --bus-error-sweep   # what a wrong bus does to the fit

#    the same step taken while the machine is already turning: no fit, rather than a wrong one
python3 -m focsim autotune --we-hz 0 200 700    # first-order refuses off standstill, coupled fits

# 9b. whether the bus has the volts the loop design assumed
python3 -m focsim bus

# 9c. the switching cycle itself, and what the dead time costs where the rail is reached
python3 -m focsim switching --motor servo-small

# 10. tests, no pytest needed
python3 tests/test_focsim.py      # 439 checks, and the design and rate tables above are read back out of this file

# 11. prove the page and the package agree
python3 tools/parity_check.py
```

The check that these are the numbers the current code produces: clone the repository, run the
generator above, and require `git status` empty. Nothing here is cached, so that re-simulates
every number rather than replaying a saved file.


Step 3 reads only the files in `results/`, so the figures rebuild without re-running anything (the
sensing figure reads `results/sensing.json`, which step 7 writes). The whole pipeline takes a couple
of seconds.

Requires Python 3.10+, numpy and matplotlib. The demo needs a browser; the parity check also needs node.

### What the badge proves

`.github/workflows/ci.yml` runs in two jobs. The first runs `tests/test_focsim.py` and then
`tools/parity_check.py`, which needs node. The second does what the block above does, in the same
order, and then requires `git status` empty: every result file, every figure and `demo/index.html`
are regenerated from the code in a fresh clone and compared against what is committed. So a green
badge means the committed numbers are the numbers this code produces, not that the code runs.

The one step that is not byte-compared is the screenshot: it needs the runner's own Chrome, and the
bytes of a PNG move with the browser version. CI requires the capture to succeed and to produce a
PNG over 50 kB, and uploads the artefacts so a regenerated figure can be committed against this code.

### What the body diode's stored charge costs, and where it comes from

The loss section ended by naming three things it did not have: gate drive, the diode's reverse
recovery, and the switches' capacitance. Recovery is the one that turns out to be coupled to
something already in the model, so it is worth its own table.

```bash
python3 -m focsim losses --rr
```

```
| Switching (kHz) | Dead time (us) | Diode drop (W) | Recovery (W) | Bridge (W) | Recovery share |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 10 | 0.00 | 0.00 | 0.00 | 1.89 | 0.0% |
| 10 | 0.25 | 0.07 | 0.06 | 2.03 | 3.2% |
| 10 | 0.50 | 0.15 | 0.06 | 2.10 | 3.1% |
| 10 | 1.00 | 0.30 | 0.06 | 2.25 | 2.9% |
| 10 | 2.00 | 0.59 | 0.06 | 2.55 | 2.5% |
| 20 | 0.00 | 0.00 | 0.00 | 1.94 | 0.0% |
| 20 | 0.25 | 0.15 | 0.13 | 2.21 | 5.8% |
| 20 | 0.50 | 0.30 | 0.13 | 2.36 | 5.5% |
| 20 | 1.00 | 0.59 | 0.13 | 2.66 | 4.9% |
| 20 | 2.00 | 1.19 | 0.13 | 3.25 | 4.0% |
| 40 | 0.00 | 0.00 | 0.00 | 2.29 | 0.0% |
| 40 | 0.25 | 0.30 | 0.26 | 2.84 | 9.1% |
| 40 | 0.50 | 0.59 | 0.26 | 3.14 | 8.2% |
| 40 | 1.00 | 1.19 | 0.26 | 3.74 | 6.9% |
| 40 | 2.00 | 2.38 | 0.26 | 4.93 | 5.3% |
```

When the high-side device turns on it has to remove the charge the low-side body diode stored while
it was conducting, and that charge comes out at the bus voltage. In a synchronous bridge the body
diode only conducts while both devices are off, so the charge is set by the dead interval and not by
the load: at zero dead time there is no diode conduction and no recovery at all, and a quarter of a
microsecond is already long enough to store all of it. That is the coupling the model was missing,
and it makes dead time cost twice - the drop it puts in series, which the loss section already
prices, and the charge it leaves behind.

The drop is the larger of the two and the recovery is the one that saturates. At 20 kHz a 0.5 us dead
interval costs 0.30 W in diode drop and 0.13 W in recovery, and at 2 us it costs 1.19 W and still
0.13 W. What the recovery is worth is its share of the bridge: 5.5% at 20 kHz and 8.2% at 40 kHz,
where the drop's share falls because the frequency raises everything that is proportional to it.

The charge itself is assumed, 100 nC at 10 A, and the loss scales linearly with it; it is not folded
into the default loss tables, which remain the no-recovery case, because there is no datasheet here
to take the number from. What the table gives is the shape and the ratio, and the one structural
answer: a synchronous bridge's reverse recovery is a cost of its dead time, so the dead time and the
recovery cannot be chosen independently.

### What a hot winding costs in speed range

The adapt section prices one consequence of "no temperature in the dq model": a hot winding makes the
integral 39% slow if the gains were designed cold. That is a tuning consequence. The other one is not
about tuning at all - the same bus has to push more volts through more resistance to hold the same
current, so the speed at which the drive runs out of voltage comes down. `coupling.max_electrical_hz`
is exactly that speed, so this is the same solve with R moved.

```bash
python3 -c "from focsim import coupling; print(coupling.hot_winding_markdown(coupling.hot_winding_case()))"
```
```
| motor | winding temperature | resistance | top electrical frequency at 5 A | against cold |
| --- | ---: | ---: | ---: | ---: |
| 5065-hub | 20 C | 50.0 mOhm | 1264 Hz | 0.0% |
| 5065-hub | 60 C | 57.9 mOhm | 1262 Hz | 0.1% |
| 5065-hub | 100 C | 65.7 mOhm | 1261 Hz | 0.3% |
| 5065-hub | 140 C | 73.6 mOhm | 1259 Hz | 0.4% |
| 2207-drone | 20 C | 120.0 mOhm | 1367 Hz | 0.0% |
| 2207-drone | 60 C | 138.9 mOhm | 1353 Hz | 1.0% |
| 2207-drone | 100 C | 157.7 mOhm | 1339 Hz | 2.1% |
| 2207-drone | 140 C | 176.6 mOhm | 1325 Hz | 3.1% |
```

A winding at 140 C has 47% more resistance than at 20 C. On the drone motor the frequency at which
the drive can still hold 5 A falls 3.1%, from 1367 Hz to 1325 Hz, and the 5065 loses 0.4% over the
same range. That is a speed range rather than a tuning number: the current loop is fine at every one
of these temperatures, it simply runs out of volts sooner.

So the missing temperature costs a drive two different things, and only one of them was priced. The
second is the smaller of the two at these currents and the one a car notices. The temperature is an
input here as it is everywhere in this package - what the winding actually reaches in a run is the
`winding` module's job, and nothing couples the two.

## And as a gain, which it turns out to be better at

The limit half is priced above and the Limits say nothing feeds the estimate back into a gain. This is
that half, and it inherits the estimate's error in a different way: the drive believes a temperature,
designs `Ki = R(T_believed) wc` from it, and the plant it is plugged into has `R(T_true)`, so the loop
gain is off by the ratio of the two resistances - which is copper's own coefficient times the bias.

```bash
python3 -c "from focsim import adapt, motor; print(adapt.adapt_from_estimate_markdown(adapt.adapt_from_estimate(motor.get('5065-hub'))))"
```
```
<!-- adapt-gain:start -->
| what the estimate is wrong by | believed winding | Ki against the true design | rise | overshoot | settling |
| ---: | ---: | ---: | ---: | ---: | ---: |
| +0.0 K | 100.0 C | 1.000 | 0.200 ms | 8.1% | 0.750 ms |
| -5.1 K | 94.9 C | 0.985 | 0.200 ms | 7.9% | 0.700 ms |
| +5.1 K | 105.1 C | 1.015 | 0.200 ms | 8.3% | 0.750 ms |
<!-- adapt-gain:end -->
```

The estimate's own 5.1 K per milliohm is 1.5% of the integral gain and nothing at all in the step: the
rise is 0.200 ms in every row, the overshoot moves by four tenths of a point and the settling by
0.05 ms. So the gain half is insensitive to the error that made the limit half marginal, which is worth
knowing before deciding how good an estimator to build - the answer is that a gain schedule does not
need a good one and a hold-time limit does. The schedule itself is worth having: the cold gains settle
this winding in 1.25 ms against 0.75 ms for the ones designed at the temperature it is at, and that is
the 40% the `adapt --hot` section already prices from the other direction.

## What that estimate is worth as a limit

The Limits say nothing feeds the estimate back into a gain or a limit, and the estimate section above
stops at the display. The limit is the easier half, and it turns out to be a different quantity than
it looks. A steady-state limit does not need the estimate at all: the current that settles at the
rating is a property of the motor, and on the small servo it is 3.77 A whatever the drive believes.
What does need it is a *hold*: a winding that is still cool may carry more than its continuous current
for as long as it takes to get hot, and how long that is depends entirely on where it starts. So the
believed temperature is the start of the run, and the answer is the time to the rating from there.

```bash
python3 -m focsim headroom --motor servo-small
```
```
<!-- headroom:start -->
| current | estimate bias | believed winding | hold time granted | true hold time | overrun |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 5.0 A | +0.0 K | 40.0 C | 112.5 s | 112.5 s | +0.0 s |
| 5.0 A | -5.1 K | 34.9 C | 124.5 s | 112.5 s | +12.0 s |
| 5.0 A | +5.1 K | 45.1 C | 101.5 s | 112.5 s | -11.0 s |
| 8.0 A | +0.0 K | 40.0 C | 35.5 s | 35.5 s | +0.0 s |
| 8.0 A | -5.1 K | 34.9 C | 38.5 s | 35.5 s | +3.0 s |
| 8.0 A | +5.1 K | 45.1 C | 33.0 s | 35.5 s | -2.5 s |
| 12.0 A | +0.0 K | 40.0 C | 15.0 s | 15.0 s | +0.0 s |
| 12.0 A | -5.1 K | 34.9 C | 16.0 s | 15.0 s | +1.0 s |
| 12.0 A | +5.1 K | 45.1 C | 14.0 s | 15.0 s | -1.0 s |
<!-- headroom:end -->
```

The estimate's own error is 5.1 K per milliohm of unmodelled series resistance, and this is the one
place that error is worth something: it is 12 s of a 112.5 s hold at 5 A, 11%, and the sign is the
dangerous one - a winding believed 5 K cooler than it is gets 12 s it does not have, and the run ends
above the rating. The error shrinks with the current (8.5% at 8 A, 6.7% at 12 A) because the hold is
shorter and the same temperature error is a smaller share of it. So the estimate is a usable limit at
these numbers, with a derating margin of a few kelvin to cover the bridge resistance it cannot see,
and it is not usable as a gain: nothing here feeds it back into a bandwidth, which is what the Limits
still say.

## The winding's temperature from the drive's own voltage and current

The Limits say nothing here fits a temperature from R while the loop runs, which is what a derating
schedule would need. `thermal-estimate` is the smallest thing that does: at a settled operating point
the voltage the drive applied is `R i + ke wm`, so a regression of applied voltage on measured current
gives R, and copper's coefficient turns R into a temperature. No sensor, no thermal model.

```bash
python3 -m focsim thermal-estimate --motor 5065-hub
```
```
| true winding | true R | estimated R | estimated winding | error |
| ---: | ---: | ---: | ---: | ---: |
| 25 C | 0.0510 ohm | 0.0510 ohm | 25.0 C | +0.0 K |
| 60 C | 0.0579 ohm | 0.0579 ohm | 60.0 C | +0.0 K |
| 100 C | 0.0657 ohm | 0.0657 ohm | 100.0 C | +0.0 K |
| 120 C | 0.0697 ohm | 0.0697 ohm | 120.0 C | +0.0 K |
```

That table is exact and it is not a result: inside this model the drive knows exactly what voltage it
applied, so the regression has nothing to get wrong. The number that decides whether this is a
thermometer or a guess is what the drive does *not* model, and the one thing it cannot tell from a
hot winding is a resistance in series with it:

```
| true winding | true R | estimated R | estimated winding | error |
| ---: | ---: | ---: | ---: | ---: |
| 25 C | 0.0510 ohm | 0.0560 ohm | 50.5 C | +25.5 K |
| 60 C | 0.0579 ohm | 0.0629 ohm | 85.5 C | +25.5 K |
| 100 C | 0.0657 ohm | 0.0707 ohm | 125.5 C | +25.5 K |
| 120 C | 0.0697 ohm | 0.0747 ohm | 145.5 C | +25.5 K |
```

Five milliohms of unmodelled bridge resistance reads as 25.5 K of extra winding - five kelvin per
milliohm on this motor, because its R is 51 mOhm and copper moves 0.39% per kelvin. The device
resistance the bridge section prices at 117 mA of error at the rail is, in this estimate, 26 K. So an
R-based thermometer is only as good as the drive's knowledge of its own series resistance, and the
shunt is not the limit:

| current-sense noise | mean estimate | spread over five seeds |
| ---: | ---: | ---: |
| 0.02 A | 100.1 C | 0.24 K |
| 0.10 A | 100.5 C | 1.15 K |
| 0.50 A | 105.7 C | 5.04 K |

At a shunt noise of 20 mA - a tenth of a percent of this motor's rated current - the estimate is good
to a quarter of a kelvin; at 0.5 A, ten percent, it is good to five and biased high by six. That is
the whole trade: the estimator works, and what it needs is the device resistance, not a quieter shunt.

## What the winding does after the current stops, and the duty cycle that follows

The Limits say the winding model has "no cooling curve after the current stops". With the current off
there is no copper loss, so the same lumped model is a first-order lag and nothing else, and the fall is
`Rth Cth ln` of the ratio of the two rises above ambient - the one closed form in this file. Put it
beside the hold time and a duty cycle becomes a number: hold at a current until the class limit, remove
it until the winding has fallen a fixed swing below, and repeat. Every such cycle is periodic by
construction, because the temperature comes back to where it started.

```bash
python3 -c "from focsim import motor, winding; print(winding.duty_cycle_markdown(winding.duty_cycle_rows(motor.get('servo-small'))))"
```
```
| pulse current | hold, from 30 C below the limit | cooling back | duty | mean current | for ever at 120 C | of it |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 4.0 A | 219.5 s | 56.9 s | 0.794 | 3.18 A | 3.77 A | 0.84 |
| 5.0 A | 57.0 s | 56.9 s | 0.500 | 2.50 A | 3.77 A | 0.66 |
| 6.0 A | 30.0 s | 56.9 s | 0.345 | 2.07 A | 3.77 A | 0.55 |
| 8.0 A | 14.0 s | 56.9 s | 0.197 | 1.58 A | 3.77 A | 0.42 |
| 10.0 A | 8.5 s | 56.9 s | 0.130 | 1.30 A | 3.77 A | 0.34 |

The cooling curve is the one closed form in this file: with the current off the model is a
first-order lag and nothing else, so falling 30 K takes ``Rth Cth ln`` of the ratio of the
two rises, 56.9 s here and the same for every row because the swing is the same. What
changes with the pulse is the hold: 219.5 s at 4.0 A and 8.5 s at 10.0 A, so the duty falls
from 0.79 to 0.13 and the mean current falls with it, 3.18 A to 1.30 A - while the winding
can hold 3.77 A for ever. A bigger pulse delivers less mean current, not more, and the
reason is the swing: the continuous rating already spends the whole 95 K of headroom all of
the time, and a cycle that falls 30 K below the limit spends part of its time with headroom
it cannot use. A duty cycle buys peak torque; it does not buy mean current, and past the
continuous rating it costs some.
```

The comparison in the last two columns is the point of the table. A continuous 3.77 A holds this winding
at 120 C for ever, and no pulse above it delivers more mean current than that: the cycle at 4 A delivers
3.18 A, at 5 A it delivers 2.50, and at 10 A it delivers 1.30. A bigger pulse delivers less, because the
continuous rating already spends the whole 95 K of headroom all of the time, and a cycle that falls 30 K
below the limit spends part of every period with headroom it cannot use. A duty cycle buys peak torque
and not mean current. What it also does not have is airflow, a hot spot inside the slot, or iron loss:
the two thermal parameters are assumed, so the shape of the table is the model and the temperatures are
a guess.

## The switches' capacitance, which is the loss with no current in it

The Limits say the switches' capacitance is absent. It is the one term in a bridge with no current in
it at all: every device's `C_oss` is charged to the bus and discharged once per period, and
`0.5 C vdc^2` is dissipated in the channel of whichever device turns on, so a three-phase bridge
loses `3 C vdc^2 f`. That is why a drive's efficiency peaks at some current and falls on both sides
of it, and why no control can improve the light-load end of the table above.

```bash
python3 -m focsim losses --coss
```
```
| Current (A rms) | Conduction at 20 kHz (W) | Switching at 20 kHz (W) | Crossover (kHz) | Which dominates at 20 kHz |
| ---: | ---: | ---: | ---: | :--- |
| 0.5 | 0.063 | 0.039 | 24 | conduction |
| 1.0 | 0.108 | 0.078 | 24 | conduction |
| 2.0 | 0.288 | 0.156 | 33 | conduction |
| 5.0 | 1.548 | 0.389 | 77 | conduction |
| 10.0 | 6.048 | 0.778 | 154 | conduction |

| Junction (C) | Rds(on) (mOhm) | Diode drop (V) | Conduction (W) | Switching (W) | Diode (W) | Bridge (W) | Efficiency | Crossing (kHz) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 25 | 20.0 | 0.700 | 1.55 | 0.39 | 0.297 | 2.23 | 97.66% | 77.3 |
| 75 | 24.0 | 0.600 | 1.86 | 0.39 | 0.255 | 2.50 | 97.56% | 92.7 |
| 125 | 28.0 | 0.500 | 2.17 | 0.39 | 0.212 | 2.77 | 97.46% | 108.1 |

| bridge Rth | junction temperature | inverter loss | rise over 25 C |
| ---: | ---: | ---: | ---: |
| 1 K/W | 27.2 C | 2.246 W | +0.5% |
| 2 K/W | 29.5 C | 2.258 W | +1.1% |
| 5 K/W | 36.5 C | 2.295 W | +2.7% |
| 10 K/W | 48.6 C | 2.360 W | +5.6% |

| Current (A rms) | Switching (kHz) | C_oss (nF) | Coss loss (W) | Bridge with it (W) | Share |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.2 | 20 | 0.5 | 0.069 | 0.15 | 47.0% |
| 0.2 | 20 | 1.0 | 0.138 | 0.22 | 64.0% |
| 0.2 | 20 | 2.0 | 0.276 | 0.35 | 78.0% |
| 0.2 | 20 | 5.0 | 0.691 | 0.77 | 89.9% |
| 0.2 | 40 | 0.5 | 0.138 | 0.21 | 66.6% |
| 0.2 | 40 | 1.0 | 0.276 | 0.35 | 80.0% |
| 0.2 | 40 | 2.0 | 0.553 | 0.62 | 88.9% |
| 0.2 | 40 | 5.0 | 1.382 | 1.45 | 95.2% |
| 0.2 | 100 | 0.5 | 0.346 | 0.49 | 70.9% |
| 0.2 | 100 | 1.0 | 0.691 | 0.83 | 83.0% |
| 0.2 | 100 | 2.0 | 1.382 | 1.52 | 90.7% |
| 0.2 | 100 | 5.0 | 3.456 | 3.60 | 96.1% |
| 1.0 | 20 | 0.5 | 0.069 | 0.31 | 22.0% |
| 1.0 | 20 | 1.0 | 0.138 | 0.38 | 36.0% |
| 1.0 | 20 | 2.0 | 0.276 | 0.52 | 53.0% |
| 1.0 | 20 | 5.0 | 0.691 | 0.94 | 73.8% |
| 1.0 | 40 | 0.5 | 0.138 | 0.48 | 28.5% |
| 1.0 | 40 | 1.0 | 0.276 | 0.62 | 44.4% |
| 1.0 | 40 | 2.0 | 0.553 | 0.90 | 61.5% |
| 1.0 | 40 | 5.0 | 1.382 | 1.73 | 80.0% |
| 1.0 | 100 | 0.5 | 0.346 | 1.09 | 31.6% |
| 1.0 | 100 | 1.0 | 0.691 | 1.44 | 48.0% |
| 1.0 | 100 | 2.0 | 1.382 | 2.13 | 64.9% |
| 1.0 | 100 | 5.0 | 3.456 | 4.20 | 82.2% |
| 5.0 | 20 | 0.5 | 0.069 | 2.30 | 3.0% |
| 5.0 | 20 | 1.0 | 0.138 | 2.37 | 5.8% |
| 5.0 | 20 | 2.0 | 0.276 | 2.51 | 11.0% |
| 5.0 | 20 | 5.0 | 0.691 | 2.93 | 23.6% |
| 5.0 | 40 | 0.5 | 0.138 | 3.02 | 4.6% |
| 5.0 | 40 | 1.0 | 0.276 | 3.16 | 8.7% |
| 5.0 | 40 | 2.0 | 0.553 | 3.44 | 16.1% |
| 5.0 | 40 | 5.0 | 1.382 | 4.27 | 32.4% |
| 5.0 | 100 | 0.5 | 0.346 | 5.28 | 6.5% |
| 5.0 | 100 | 1.0 | 0.691 | 5.62 | 12.3% |
| 5.0 | 100 | 2.0 | 1.382 | 6.31 | 21.9% |
| 5.0 | 100 | 5.0 | 3.456 | 8.39 | 41.2% |
```

## The gate resistor is where the switching loss comes from

The Limits have said since the first version that gate drive is absent, and it is the last of the
switch's own terms that was. Priced properly it turns out to be two numbers with nothing in common.

The **gate drive's own dissipation** is `6 Qg Vgs f`: the charge that goes into the gate comes back
out of it every period, and all of it ends in the gate resistor. At 20 nC, 10 V and 20 kHz that is
24 mW, 1.2% of the bridge at 5 A rms. It does not depend on the current, the duty or the bus, so it is
the same kind of term as the output capacitance - a floor, not a curve.

The **edge time** is not a rounding error. While the drain swings, the gate sits on the Miller
plateau and the driver's current is `(Vgs - Vplateau) / Rg`, so the edge is
`t = Qgd Rg / (Vgs - Vplateau)` and the energy of a commutation is the overlap triangle,
`vdc i t / 2`. That is the same quantity this module has always scaled from a reference device: the
assumed 60 uJ at 400 V and 10 A is a 30 ns edge through 10 ohm, and the calibration below checks it
to the last digit. Which means the switching loss has a knob the loss table never had, and the knob is
the resistor someone picked to stop the bridge ringing.

```bash
python3 -c "from focsim import losses, motor; print(losses.gate_drive_markdown(losses.gate_drive_sweep(motor.get('5065-hub'), 5.0, 20000.0)))"
```
| gate resistor | edge time | energy per commutation | switching loss | gate drive loss | conduction | bridge total | gate is | switching takes over at |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 2.2 Ohm | 6.6 ns | 0.8 uJ | 0.091 W | 24.0 mW | 1.548 W | 1.663 W | 1.4% | 342 kHz |
| 4.7 Ohm | 14.1 ns | 1.6 uJ | 0.194 W | 24.0 mW | 1.548 W | 1.766 W | 1.4% | 160 kHz |
| 10.0 Ohm | 30.0 ns | 3.4 uJ | 0.412 W | 24.0 mW | 1.548 W | 1.984 W | 1.2% | 75 kHz |
| 22.0 Ohm | 66.0 ns | 7.5 uJ | 0.906 W | 24.0 mW | 1.548 W | 2.478 W | 1.0% | 34 kHz |
| 47.0 Ohm | 141.0 ns | 16.1 uJ | 1.935 W | 24.0 mW | 1.548 W | 3.507 W | 0.7% | 16 kHz |

Two things fall out of the table. The gate drive's own share of the bridge is between 0.7 and 1.4%
across the whole sweep and it never decides anything, so the missing gate-drive loss was never the
omission that mattered. What did matter is the column on the right: the same resistor moves the
frequency where switching overtakes conduction from 342 kHz at 2.2 ohm to 16 kHz at 47 ohm, and this
drive runs at 20 kHz - so on the stiff gate the bridge is conduction-dominated with room to spare, and
on the slow one it is already switching-dominated at the frequency it was designed for. The gate
resistor is an EMI decision and a loss decision at the same time, and until this section the loss half
of it was not in the tool.

### The gate loop rings, and the resistor that sets the edge time is the damper

The Limits say the gate model has no gate-loop ringing. A gate drive is a step into the device's input
capacitance through the gate resistor, with the loop's own inductance in series with both, so the gate
voltage overshoots the drive level by `1 + exp(-pi z / sqrt(1 - z^2))` with
`z = (Rg / 2) sqrt(Ciss / L)`. The same resistor that sets the edge time - and therefore the switching
loss above - is the one that damps this, which makes the two one decision rather than two.

```bash
python3 -c "from focsim import losses; print(losses.gate_ring_markdown(losses.gate_ring_rows()))"
```
```
<!-- gatering:start -->
| gate resistor | ring frequency | damping ratio | peak gate voltage | against a 20 V rating |
| ---: | ---: | ---: | ---: | ---: |
| 0.5 ohm | 29.1 MHz | 0.14 | 19.8 V | 1.01x |
| 1.0 ohm | 29.1 MHz | 0.27 | 16.9 V | 1.18x |
| 2.2 ohm | 29.1 MHz | 0.60 | 13.1 V | 1.52x |
| 4.7 ohm | 29.1 MHz | 1.29 | 12.0 V | 1.67x |
| 10.0 ohm | 29.1 MHz | 2.74 | 12.0 V | 1.67x |
| 22.0 ohm | 29.1 MHz | 6.02 | 12.0 V | 1.67x |
<!-- gatering:end -->
```

Two ends of it are worth naming. At the 10 ohm this repository's edge time is calibrated on, the loop
is damped and the gate peaks at the 12 V drive with 1.67 times the margin to a 20 V part. At half an
ohm - which is on the fast end of the switching-loss sweep above - the loop rings to 19.8 V, which is
the rating itself: the fastest edge the sweep prices is also the one that puts the gate at its
absolute maximum. The two constraints meet at about an ohm, and a design that picks the gate resistor
from the loss table alone is picking it from half the problem.

The ring frequency is 29 MHz at these parasitics and does not move with the resistor, because the
resistor sets the damping and not the period. That is the number a layout has to keep off the gate
driver's own supply pin, and it is the part of the gate loop the model still does not simulate - the
section is a closed form for the peak, not a waveform.

## The driver's current, which is the other way to set an edge

The Limits say the gate model has no driver whose current is limited rather than set by the resistor,
and that is a different device, not a different resistor. A resistor-driven gate sits on the Miller
plateau while the drain moves, so the charge moves at `(Vgs - Vplateau) / Rg` and the edge takes
`Qgd Rg / (Vgs - Vplateau)` - which is the model in this file. A current-limited driver delivers its
own amps whatever the plateau is doing, so the edge takes `Qgd / I` and nothing else.

```bash
python3 -c "from focsim import losses as L; print(L.gate_current_markdown(L.gate_current_rows(), L.gate_load_rows()))"
```
```
| drive current | edge, current-limited | edge, 10 ohm and this plateau | equivalent Rg | energy, current | energy, resistor |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.1 A | 150.0 ns | 26.1 ns | 57.5 ohm | 12.6 uJ | 2.2 uJ |
| 0.2 A | 75.0 ns | 26.1 ns | 28.8 ohm | 6.3 uJ | 2.2 uJ |
| 0.5 A | 30.0 ns | 26.1 ns | 11.5 ohm | 2.5 uJ | 2.2 uJ |
| 1.0 A | 15.0 ns | 26.1 ns | 5.8 ohm | 1.3 uJ | 2.2 uJ |
| 2.0 A | 7.5 ns | 26.1 ns | 2.9 ohm | 0.6 uJ | 2.2 uJ |

| drain current | plateau | edge, 10 ohm | edge, 0.5 A driver | the resistor is slower by |
| ---: | ---: | ---: | ---: | ---: |
| 1 A | 3.1 V | 21.8 ns | 30.0 ns | -27% |
| 5 A | 3.6 V | 23.5 ns | 30.0 ns | -22% |
| 10 A | 4.2 V | 26.1 ns | 30.0 ns | -13% |
| 20 A | 5.5 V | 33.3 ns | 30.0 ns | +11% |
```

The first table says the two are the same device when you line them up: a drive current of `I` is a
resistor of `(Vgs - Vplateau) / I`, 0.5 A against 11.5 ohm here. The second table is why they are not.
The plateau is `Vth + I/gm`, so it rises with the load, and a resistor's edge time rises with it -
21.8 ns at 1 A, 33.3 ns at 20 A through the same 10 ohm - while the current-limited driver's stays at
30 ns. They cross at about 14 A, so a gate resistor chosen from a light-load measurement is the
*slower* of the two at full current and the faster one below the crossing, and a table that quotes one
edge time for a gate resistor is quoting the edge time at one load.

Two assumptions carry it, and both are of the same kind as the rest of this file: the transfer
characteristic is a straight line at 8 A/V from a 3 V threshold, and the drive current is exactly what
the driver says. A real device's `gm` falls at high current, which makes the resistor's edge time rise
faster than this table shows, and a real driver's current sags as the gate approaches its rail.

## A limit on the reference is a different promise from a limit on the current

The Limits say a current limit on the current is not a guarantee: the loop delivers a peak above the
rating before it gets there, set by `vmax Td / L`. A rate limit on the reference is a different
promise - it bounds what the loop is asked for, and the loop then has nothing to overshoot towards.
`ref_slew_a_per_s` is that limiter, and this is the trade on the 5065 at its own 1 kHz design
bandwidth, a 5 A step with the current limit set to the same 5 A:

```bash
python3 -c "from focsim import motor, sim; m = motor.get('5065-hub'); print(sim.reference_limit_markdown(sim.reference_limit_rows(m, 1000.0, i_ref=5.0, current_limit_a=5.0, t_end=0.006)))"
```
```
| reference slew limit | peak current | over the reference | time to 90% |
| ---: | ---: | ---: | ---: |
| none | 6.50 A | +29.9% | 250 us |
| 20000 A/s | 6.15 A | +23.1% | 400 us |
| 10000 A/s | 5.50 A | +9.9% | 550 us |
| 5000 A/s | 5.24 A | +4.8% | 1050 us |
| 2000 A/s | 5.09 A | +1.8% | 2400 us |
| 1000 A/s | 5.05 A | +0.9% | 4650 us |
```

The unlimited step is 6.50 A on a 5 A reference, 30% over, and that is the peak the Limits describe:
the current limit holds the voltage where the current stops rising, but the current is already past
it by the time the limit sees it. A 10 kA/s reference takes that to 5.50 A and costs 300 us of rise
time; 2 kA/s takes it to 5.09 A and costs 2.15 ms, which is eight times the rise time for the last
0.4 A. The knee is where the reference ramp stops being the limit and the loop's own dynamics start
to matter.

At 2 kHz the same unlimited step reaches 18.26 A - three and a half times the rating - and the 10 kA/s
limit holds it at 5.19 A. So on a loop fast enough to be worth worrying about, the reference limiter
is not a refinement of the current limit, it is the thing that makes the current limit true.

## The loop a tuning becomes when the winding saturates

The Limits say the model is linear and that "a real motor at high current has a different inductance
than the one you typed in". The field-weakening model already has the shape - `L = L0 / (1 + |i|/i_sat)`,
so the flux approaches `L0 i_sat` rather than growing with current - and what a current controller
drives is not that inductance but the incremental one:

```
v = R i + d(L i)/dt = R i + (L + i dL/di) di/dt
L + i dL/di = L0 / (1 + |i|/i_sat)^2
```

At the knee the static inductance is half the unsaturated value and the incremental one a quarter of
it. The gains were designed as `Kp = L0 wc` and `Ki = R wc` against the unsaturated value, so the
plant is the only thing that moves when the current does.

```bash
python3 -m focsim saturation
```
```
| current | static L | incremental L | crossover | phase margin |
| ---: | ---: | ---: | ---: | ---: |
| 0 A | 120.0 uH | 120.0 uH | 700 Hz | 64.8 deg |
| 5 A | 96.0 uH | 76.8 uH | 1091 Hz | 52.7 deg |
| 10 A | 80.0 uH | 53.3 uH | 1569 Hz | 36.5 deg |
| 20 A | 60.0 uH | 30.0 uH | 2788 Hz | -6.3 deg |
| 40 A | 40.0 uH | 13.3 uH | 6272 Hz | -131.0 deg |

A loop designed at 700 Hz on the unsaturated winding is a 700 Hz loop with 65 degrees of
margin at no current, and at the 20 A knee - where the static inductance is half and the
incremental one a quarter - it is a 2788 Hz loop with -6 degrees. The gains did not move;
the plant did. That is what the Limits mean by a different inductance at high current: a
tuning is only the loop it was designed against, and the current that saturates the iron is
the current a drive spends its time at.
```

A loop designed at 700 Hz with 65 degrees of margin at no current is 2788 Hz with -6 degrees at the
20 A knee: unstable, with the gains untouched. Nothing about the tuning changed and nothing about the
design procedure was wrong - it was answered against a plant that only exists at low current, and a
drive spends its time at the current that saturates the iron. The margin is gone by 20 A and the loop
is inverted well before that, so a gain schedule or a saturation-aware design is not a refinement here
but the difference between a loop and an oscillator.

## The same saturation inside the simulation, where it stops being an estimate

The section above asked the question about the loop; the Limits said the simulation itself still
integrated the linear plant, so a step into saturation was in no table. `i_knee_a` puts the winding's
flux curve inside the plant - the inductance the voltage equation integrates is the incremental one,
the slope of `L0 i / (1 + (i/i_knee)^2)` - and the gains are still the ones the linear winding designed.

```bash
python3 -m focsim saturated
```
```
| knee, where L has fallen to half | reference | peak current | overshoot | final | what the loop does |
| ---: | ---: | ---: | ---: | ---: | --- |
| linear | 5 A | 5.400 A | 8% | 5.000 A | settles |
| linear | 15 A | 16.201 A | 8% | 15.000 A | settles |
| 40 A | 5 A | 5.460 A | 9% | 5.000 A | settles |
| 40 A | 15 A | 18.671 A | 24% | 14.996 A | settles |
| 20 A | 5 A | 5.687 A | 14% | 4.999 A | settles |
| 20 A | 10 A | 16.702 A | 67% | 9.996 A | settles |
| 20 A | 15 A | 548.399 A | 3556% | 548.308 A | runs away |
| 10 A | 5 A | 8.351 A | 67% | 4.998 A | settles |
| 10 A | 10 A | 551.277 A | 5413% | -335.188 A | runs away |

On the linear winding the step overshoots by 8% at every reference, which is the control: a
linear plant's step response is the same shape whatever the reference is, and the rows have
to reproduce that before the rest of the table means anything. Put the winding's knee inside
the plant and the shape moves with the reference: at a 40 A knee a 15 A step still settles
at 24%, and a 10 A step at a 20 A knee - the current at which the static inductance is half
and the incremental one a quarter - is 67% overshoot and barely a loop at all. Beyond that
the loop does not fail gracefully: 2 of the 7 saturating rows do not settle, the current
running away to hundreds of amps, because the flux curve this model uses turns over at the
knee and a current past it has almost no inductance left to oppose the voltage. That is the
same verdict the static analysis reached from the phase margin - 2788 Hz and -6 degrees at
the knee - arriving as a simulation instead of an estimate, and it is why the tuning that is
right at 5 A is not the tuning for the current the iron saturates at.
```

The `linear` rows are the control: the same 8% overshoot at 5 A and at 15 A, because a linear plant's
step response does not care what the reference is, and the model has to reproduce that before the rest
of the table means anything. Put the knee in and the shape moves with the reference, and at a 20 A knee
a 15 A step does not settle at all: the current runs away, because past the knee this flux curve turns
over and there is almost no inductance left to oppose the voltage. That is the static analysis' verdict -
2788 Hz and -6 degrees at the knee - arriving as a simulation rather than an estimate.

## The inductance cannot go negative, and a floor is only half the fix

The section above ends with the current running away, and the Limits name the cause in the same
sentence: "this shape turns over at it, so a current past the knee runs away rather than finding the
real curve's floor". The shape is the fault. `L0 (1 - x)/(1 + x)^2` with `x = (i/i_knee)^2` passes
through zero at the knee and is negative past it, so the plant has no inductance left to oppose the
voltage and a large enough step diverges - a model artefact, not a motor. A real iron's flux keeps
rising with current, slowly, so the incremental inductance has a floor:

```
L_inc = L_min + (L0 - L_min) (1 - x) / (1 + x)^2
```

`l_floor_frac` is that floor as a fraction of `L0`, and it is swept here from zero - the curve this
file already published, which is the control - to half the unsaturated inductance. The same step is run
twice at each floor: once on the gains the linear winding designed, and once on gains designed at the
incremental inductance the step actually sits at, because `Kp = L wc` and at 15 A on a 20 A knee that L
is a fifth of the one the design used.

```bash
python3 -m focsim floor
```
```
| inductance floor | incremental L at 15 A | peak, gains on L0 | final, gains on L0 | settled | peak, gains on the saturated L | final | settled |
| ---: | ---: | ---: | ---: | :--- | ---: | ---: | :--- |
| 0% | 21.5 uH | 548.4 A | 548.3 A | no | 37.4 A | 15.0 A | yes |
| 2% | 23.5 uH | 524.1 A | 459.0 A | no | 35.6 A | 15.0 A | yes |
| 5% | 26.4 uH | 408.9 A | -317.8 A | no | 32.1 A | 15.0 A | yes |
| 10% | 31.4 uH | 233.3 A | 164.7 A | no | 22.5 A | 15.0 A | yes |
| 20% | 41.2 uH | 34.0 A | 10.5 A | no | 18.5 A | 15.0 A | yes |
| 50% | 70.8 uH | 19.8 A | 15.0 A | yes | 16.3 A | 15.0 A | yes |

The zero-floor row is the control: it is the plant this file already published, and on the
gains designed for the unsaturated winding it runs away to 548 A on a 15 A reference - the
divergence the Limits describe, and the reason is in the second column: at 15 A on a 20 A
knee the incremental inductance is 21.5 uH against the 120 uH the gains were designed on, so
the loop is 5.6 times too fast for the plant it is driving. A floor bounds the divergence
rather than curing it: the run still does not settle, closing at -318 A at 5% and 11 A at
20% - and the 50% floor settles. With the gains designed at the incremental inductance the
step actually sits at, every row settles at 15.0 A, the control row included. So the
published runaway was two faults wearing one coat: the negative inductance is the plant's
and the floor is the fix, and the overshoot that remains is the design's and only a gain set
that knows the saturated inductance fixes that.
```

The zero-floor row is the control and it reproduces the published divergence to the digit, 548 A on a
15 A reference. A floor bounds it but does not cure it: with the unsaturated gains the run still does
not settle at any floor below half the inductance, because the loop is 5.6 times too fast for the plant
under it. The right-hand columns are the other half - gains designed at the saturated inductance settle
every row, the control included, and the overshoot falls from 37 A at no floor to 16 A at half. So the
runaway was two faults wearing one coat: the negative inductance is the plant's, and the floor is its
fix; the overshoot that remains is the design's, and only a gain set that knows the saturated
inductance fixes that. What is still absent is the same thing the Limits said before: a measured iron
curve. The floor is a number I set, exactly as the knee is, and a real curve is a measurement.

## Limits

- **Everything is a model.** No motor, drive or bench was involved. The motor parameters are example sets written for the tool. Replace them with your own before believing any number.
- **Field weakening is steady state.** It solves the dq voltage equations at each speed; there is
  no controller behind the id it reports, and the
  saturation it does have is a knee you set, not a curve you measured: `--sat-sweep` shows what
  several knees are worth, and a knee at the peak current takes the 5065's gain from 52% to 22%,
  where constant inductance gives 52%. The thermal limit on holding id is measured in the
  section above: on the small servo the rail stops a field-weakening point existing at 200 Hz before the
  winding stops it being held, so a thermal limit on id never binds there - but the winding itself is
  the real limit at any speed, 3.77 A for ever at 120 C against the 5 A it is rated for.
- **Linear dq model only.** The plant the simulation integrates does not heat: one resistance at every temperature, and the inductance is one value unless `i_knee_a` is set. What does have a temperature is the bridge's devices (`t_junction_c`) and the winding, through `winding`'s lumped model and `thermal-estimate`'s read-back - neither of which changes the plant the integrator runs. The default simulation is the q axis alone; `two_axis=True` puts the d axis and the cross terms in, and the section above measures what the single-axis default misses. The inductance's saturation is in now as a question about the loop rather than as a change to the plant the simulation integrates (`focsim saturation`, the section below): the incremental inductance at the knee is a quarter of the unsaturated value, so a loop designed at 700 Hz is 2788 Hz with -6 degrees of margin at 20 A, with the gains untouched. The saturation is inside the simulation now (`i_knee_a`, `sim.saturated_step_rows`, the section below): the plant integrates the incremental inductance of `L0 i / (1 + (i/i_knee)^2)`, and the step that overshoots by 8% on the linear winding overshoots by 67% at 10 A on a 20 A knee and does not settle at 15 A at all. The shape's own fault is fixed now (`l_floor_frac`, `sim.floor_step_rows`, `focsim floor`, the section above): `L0 (1-x)/(1+x)^2` is negative past the knee, which is why the 15 A step ran away to 548 A, and a floor under the incremental inductance bounds it. That floor is not the whole fix and the section says so: with the gains designed on the unsaturated winding the run still does not settle at any floor below half the inductance, because the loop is 5.6 times too fast for the plant; with gains designed at the saturated inductance every floor settles. What is still absent is a measured iron curve: the knee and the floor are both numbers you set, and a real curve is a measurement.
- **No PWM detail in the simulation.** The control period is modelled as a zero-order hold plus a
  transport delay. The duty itself can be quantised (`duty_bits`, `sensing --duty-sweep`), which is
  the resolution of the bridge and not its switching, and the ripple current inside a period is
  computed in closed form (`sensing --ripple-sweep`) rather than simulated - the loop never sees it.
  Dead time and the diode's forward drop are in the switching-level model (`focsim switching`) and are what the rest of this bullet is about; switching noise, and anything at the level of a real gate loop's EMI, is still absent. Dead time is the one worth
  explaining, because it looks cheap to add and is not: at the average-value level its effect is a
  voltage that is short by `t_dead * fsw * vbus` in the direction opposing the current, and a PI
  integrator absorbs a constant like that within a few periods. A `sign(i)` term in the
  current step held a 0.2 A reference to within 0.002 A with a full microsecond of dead time, and the
  switching-level model (`focsim switching`, `focsim/switching.py`) says why that is right and still
  misleading: with volts to spare the integrator absorbs the dead-time error within a few periods
  (nothing on a 5 A reference), and the moment the duty pins at the rail it cannot, so the same
  microsecond costs 260 mA. The small-current behaviour is not dead time at all: at 20 kHz this
  winding's ripple is 0.70 A peak to peak, so a 0.20 A reference sits inside its own ripple and no
  loop holds it. The diode's forward drop is in the model (`switching`, 0.7 V assumed) and it is
  worth +1 mA at 1 A and -13 mA at the rail: it acts only during the dead interval, a 50th of the
  period, so it is a tenth of what the dead time costs even where the loop cannot compensate it. The
  diode's one-way conduction is modelled too, and worth no more than a milliamp at these currents.
  The blanking window around each edge is in the model too (`blanking_s`), and it is why the sample
  belongs in the middle: at 5 us of blanking an edge sample moves from 5.224 A to 5.165 A, while a
  centre-aligned sample does not move at all, because the blanking never reaches it. The switches' own resistance is in the model now
  (`rds_on_ohm`), and the section above prices it: at the rail a 20 mOhm device costs 117 mA on a 5 A
  reference, which is `vmax rds / (R (R + rds))` to within 5%, while with volts to spare it costs
  nothing because the integrator absorbs it. Conduction and switching loss are in the model now
  (`focsim/losses.py`, the section above): 2.23 W of bridge loss at 20 kHz on the 5065 at 5 A rms, 69%
  of it conduction, and the crossing where switching takes over is 77 kHz at that current and 24 kHz
  at 1 A - the light-load crossing the mean-current model put at 15 kHz, because the ripple keeps the
  conduction loss alive when the load does not. Temperature is in it now, as an input rather than a
  solution: `t_junction_c` moves the on-resistance up at 0.4%/K and the diode drop down at 2 mV/K, and
  at 125 C the bridge loses 24% more than at 25 C while the crossing moves from 77 kHz to 108 kHz.
  The junction temperature is solved now, as the fixed point of loss against a bridge thermal
  resistance you supply (`losses.bridge_thermal`, the section above): at 5 A rms the bridge settles at
  27 C through 1 K/W and 49 C through 10 K/W, so the 125 C column is a bound rather than a
  temperature this drive reaches. The resistance itself is assumed, like every other device
  parameter here, and there is no package model to derive it from. Gate drive, the diode's
  reverse recovery and the switches' capacitance all have models of their own now, each priced in a section above, and each on assumed rather than measured device numbers; reverse recovery is the newest (`--rr`): it is a cost of the dead time, not of the load, because in a
  synchronous bridge the body diode only conducts while both devices are off, so zero dead time means
  no recovery at all and half a microsecond already stores all of the charge (0.13 W at 20 kHz, 5.5%
  of the bridge, against 0.30 W of diode drop for the same interval, and 0.26 W and 8.2% at 40 kHz).
  It is left out of the default tables because the charge is an assumed 100 nC at 10 A, so what the
  table gives is the shape and the ratio, not a device's number. Gate drive is priced in the section
  below (`losses.gate_charge_loss`, `losses.edge_time_s`, `losses.gate_drive_sweep`): its own
  dissipation is 24 mW, 1.2% of the bridge, and it never decides anything - but the edge time it sets
  is the switching loss, because a commutation is `vdc i t / 2` and `t = Qgd Rg / (Vgs - Vplateau)`.
  The assumed reference device is a 30 ns edge through 10 ohm, which is what the calibration checks,
  and across 2.2 to 47 ohm the frequency where switching overtakes conduction moves from 342 kHz to
  16 kHz - so the gate resistor, not the switching frequency, is what decides which loss dominates at
  20 kHz. What the gate model does not have is a non-linear gate charge curve - and a driver whose
  current is limited rather than set by the resistor is in now (`losses.edge_time_from_current_s`,
  `gate_current_rows`, the section below): a drive current is a resistor of
  `(Vgs - Vplateau)/I`, so the two agree when lined up at one operating point, and they come apart
  across the load because the plateau is `Vth + I/gm` - 21.8 ns at 1 A against 33.3 ns at 20 A through
  10 ohm, while a 0.5 A driver stays at 30 ns. They cross at about 14 A. The gate loop's own ringing is priced in the section below
  (`losses.gate_ring_rows`): the same resistor that sets the edge time damps it, and at 10 ohm the
  gate peaks at the 12 V drive with 1.67 times the margin to a 20 V part, while at half an ohm - the
  fast end of the loss sweep - it rings to 19.8 V, which is the rating. The two constraints meet at
  about an ohm, so a gate resistor chosen from the loss table alone is chosen from half the problem. The
  switches' capacitance has a model of its own now (`losses.coss_loss`, the section below):
  `3 C vdc^2 f`, with no current in it at all - 0.138 W at 1 nF and 20 kHz, which is 64% of the
  bridge at 0.2 A rms and 5.8% of it at 5 A, so the light-load end of the loss table is a floor no
  control can move. The switching term charges a
  current at its mean over a period rather than at its ripple peaks, which the section above now
  prices: at 0.2 A rms the commutation current is 1.32 A against the fundamental's 0.18 A, the term is
  7.3x the mean-current estimate, and the light-load crossing the paragraph above put at 24 kHz is at
  13.2 kHz once the ripple peaks are charged - so this drive is switching-dominated at idle after all,
  and that verdict is a property of the model rather than of the bridge. The switching term's missing
  temperature is closed now (`e_tempco_per_k`, swept in the section above): at 0.5%/K through the
  worst 10 K/W path the junction settles half a kelvin higher, and at 1 A or through a 1 K/W path it
  does not move, so that omission is not what decides this drive's thermal answer. A first-order sense filter is in the model now (`sense_tau_s`), and it is the one
  piece of the sensing chain that changes a design decision: at 700 Hz a 200 us filter does nothing
  (0.50 A of ripple against 0.48 A), and at 3 kHz the same filter takes the ripple to 3.00 A. A loop
  designed on the average-value plant cannot see that lag. That
  parameter is not a detail - sampling at the start of the on interval settles a 5 A reference at
  5.224 A and at the end at 4.763 A, against 4.996 A at the middle - so a real drive's sample point
  is a bias of half the ripple that no tuning can remove. Where the crossover distortion comes from,
  then, is the measurement instant plus the ripple, not the device.
- **The sensing model is three knobs, and all three are coarse - the speed estimate from an encoder is
  priced in the encoder section, and the section above prices the observer that replaces it: 0.015 rad/s
  of noise at a 20 Hz observer against 0.63 for a plain difference, with a stability edge between 200
  and 300 Hz at a 1 ms sample.** Current-sense noise is Gaussian
  with an assumed level, the filter is first order, and a delay can be put on the current the
  controller reads (`feedback_delay_samples`, in whole control periods) or on the speed the outer
  loop reads (`speed_delay_steps`). The current delay is in both the single current loop and the
  cascade (`cascade --current-delay-sweep` prices it where the speed loop has to live with it). All
  three are pure: the position is exact before the noise is added, and a real observer's own dynamics
  and an encoder's interpolation was absent until now (`python3 -m focsim interpolate`, the section above): measuring the time between two edges instead of counting positions in a sample period puts the quantisation on the clock, so the floor becomes `w^2 counts / (2 pi f_c sqrt(6))` - 0.00001 rad/s at 1 rad/s against the differenced 0.626, and 5.32 at 1000 where the difference is still 0.626. The two cross at 343 rad/s, and an interpolated estimate's update rate is the edge rate, which is 652 Hz at 1 rad/s and 65 Hz at a tenth of it. The encoder section above prices what that is worth: a
  speed estimate from a difference of quantised positions has a floor of `2 pi / (counts period
  sqrt(6))`, and on this motor a 4096-count encoder at 1 ms leaves 11 times the rated torque of ripple
  through a 100 Hz design's own gain, so the real loop is not "a little worse" - it needs
  interpolation or an observer to exist at that bandwidth at all.
  The delay is a transport delay on the measurement, not a model of how a particular sensor produces
  it.
- **The simulated inverter clamps each axis by default; the vector clamp is an option.** The
  default `coupling.simulate` limits |vd| and |vq| to vmax separately, so a run can sit at up to
  sqrt(2) times the bus that the dq equations allow - 39.19 V against a 27.71 V bus on the 5065 with
  the d axis loaded - and `vector_limit=True` holds the magnitude instead, which the suite now
  measures both ways. It does, but the size of that is 2 to 3 percent, not the 21 to 61 percent the raw comparison
  against `max_electrical_hz` suggests: with the q axis asked for 5 A the per-axis clamp holds to
  1531 Hz on the 5065 and the vector clamp to 1503 Hz, 1747 against 1703 Hz on the drone, and 177
  against 171 Hz on the servo (`coupling --clamp-effect` measures it). The rest of the gap is that
  `max_electrical_hz` adds the two voltage terms linearly where the bus constrains their magnitude,
  which is why the field-weakening section's exact root is 1497 Hz against the same 1264 Hz. The d axis takes a reference now (`id_ref_a`, default zero, which is what every
  number here was computed with) so field weakening can be asked of a controller, the clamp
  convention is unchanged, and `--sim-hold` now runs a controller behind the field-weakening point
  with the vector clamp on: it holds the point to 6% above base speed against the equations' 52%,
  and holds every point the equations allow, to 101% of the solver's ceiling. Two bugs were in the
  way, both now fixed: the q axis had no `we*L*id` feedforward while the d axis had its own cross
  term cancelled, and the vector-limit anti-windup froze the d integrator, which is the
  field-weakening actuator, so the loop settled with id short of what unloads the q axis.
- **One operating point.** The gains are designed for one bandwidth at one bus voltage; nothing here
  adapts them as the bus sags or the motor heats. `bus` prices the first half, and `adapt --hot`
  prices the second: it runs the cold gains on a hot winding and the same rule redesigned at that
  temperature, and reports what the redesign buys. Neither is an adaptation in the running loop -
  the drive still runs one gain set. The winding's own temperature is estimated now, from the drive's
  voltage and current (`thermal-estimate`, the section above): exact in this model, and 5.1 K per
  milliohm of unmodelled series resistance, which is what decides whether it is a thermometer or a
  guess. The limit half is closed now (`headroom`, the section above): a steady-state
  limit needs no estimate, but a hold time does, and the estimate's 5.1 K per milliohm is 12 s of a
  112.5 s hold at 5 A on the small servo, in the direction that overruns the rating. The gain half is priced too
  (the section above): a schedule designed from the estimate holds the loop to 1.5% of the integral
  gain at the estimate's own 5.1 K of error, and settles the winding in 0.75 ms against 1.25 ms for
  the cold gains - so the gain half does not need a good estimate and the limit half does. `winding` computes the temperature a held current
  produces and how long it takes to get there, from a lumped model with assumed thermal resistance and
  capacity - no airflow, no iron loss, no hot spot inside the slot, no cooling curve after the current
  stops - and it estimates the temperature of a duty, not of the running drive: nothing here fits a
  temperature from R while the loop runs. The cooling curve after the current stops is in now
  (`cooldown_s`, `duty_cycle_rows`, the section above), and with it the duty cycle: a cycle between a
  fixed swing below the limit and the limit is periodic by construction, and the mean current it
  delivers falls as the pulse grows - 3.18 A from a 4 A pulse, 2.50 from a 5 A, 1.30 from a 10 A,
  against the 3.77 A the winding holds for ever - because the continuous rating already spends the whole
  headroom. What is still absent is the hot spot inside the slot, which is hotter than this node by an
  amount a one-node model cannot see, and airflow. The design asks for
  `R*i_ref + ke*wm + L*wc*i_ref` volts and the bus either has them or does not: on the small servo
  motor that is 9.50 V against 6.93 V of vmax at its own 12 V bus, so the loop is voltage-bound
  before it starts and its 700 Hz is nominal. Run on a sagged bus the swing shows up as rise time
  first (600 us at 12 V against the 500 us the bandwidth implies) and the steady value after that
  (4.33 A on a 5 A reference at 6 V, never reaching 90%). Nothing here adapts, and a real drive
  would either derate the bandwidth or raise the bus.
- **The margins are analytic, the overshoot is simulated, and the analytic ones ignore sampling.** They
  agree in shape, not to the degree: the 1 kHz design predicts 54 degrees and still overshoots 31%,
  because the simulation also contains the sampling and the voltage limit. The section above prices the
  sampling half of that: `current_loop_z` gives the sampled-data margin, and it is not the continuous
  one - a 200 Hz design clocked at 1 kHz has no margin at all, and the simulation goes unstable to
  match. The analytic margins in this README are continuous-time and are optimistic by however much
  the switching ratio costs.
- **The autotune recording is synthetic.** It is made by the same first-order model that is then
  fitted to it, so the errors in that section are a floor, not an accuracy claim for a real winding.
  Saturation is in it now (`autotune --sat-fit`, the section above), and it is the one omission that
  changes the answer rather than the accuracy: the fit returns the *static* inductance at the current
  the step reached, 0.53x L0 at nine tenths of the knee where the voltage equation was integrating
  0.06x, so a loop designed on that number is designed for a winding nine times less inductive than
  the one it is running in. Temperature and a d axis are still absent from the recording.
- **The fit trusts the commanded voltage.** It divides by the voltage the drive thinks it applied.
  A bus 5% above that reads as 4.7% low resistance, measured (`autotune --bus-error-sweep`), and the
  inductance comes back low by the same fraction, so the fit still looks self-consistent.
- **The speed loop treats the inner loop as a first-order lag.** That is a fair model at the 10:1
  design rule and a poor one at 1:1, where the margin drops to 24 degrees; the cascade section
  reports both the margin and what the simulation does, and they do not agree about how much it
  matters on this plant.
- **A current limit on the current is not a guarantee.** `current_limit_a` holds the current at the
  rating once it gets there, but the peak is set by `vmax * Td / L` above the limit, which for this
  winding is 10.9 A. Limiting the reference is a different guarantee, and the section above prices it
  (`ref_slew_a_per_s`): at the 1 kHz design a 5 A step peaks at 6.50 A unlimited and 5.50 A with a
  10 kA/s reference ramp, at 300 us of extra rise time, and at 2 kHz the same step goes from 18.26 A
  to 5.19 A.

## Licence

Code licence: MIT, see [LICENSE](LICENSE).

No third-party data is used or redistributed: the parameter sets are written in `focsim/motor.py` and the results come from this repository's own simulation.

## Layout

```
focsim/motor.py         example motor parameter sets and the unit convention
focsim/loops.py         PI design, loop transfer functions, margins, bandwidth
focsim/sim.py           discrete-time current loop and speed loop simulation
focsim/cascade.py       what the speed/current bandwidth ratio costs, in margin and in time
focsim/coupling.py         both axes with the cross terms, to measure what the single axis misses
focsim/metrics.py       rise time, overshoot, settling, load dip
focsim/sensing.py       current-sense noise, the filter that pays for it, and a late reading
focsim/fieldweakening.py  speed a negative d-axis current buys, from the dq voltage equations, and
                        what a saturating inductance does to it
focsim/autotune.py      R and L from a recorded voltage step, and the design that comes out of it
focsim/switching.py     the switching period itself: the duty, the dead time, the current near zero
focsim/__main__.py      CLI: design, report, tune, coupling, sensing, fieldweakening, autotune, cascade
tests/test_focsim.py    runs without pytest
tools/make_figures.py   rebuilds every README figure from results/
tools/build_demo.py     builds demo/index.html from engine.js and the presets
tools/parity_check.py   compares the browser engine against the Python package
results/                design table, sweep, windup experiment, figures
docs/                   the block diagram in the header
demo/index.html         the interactive page, no build step
demo/coupling.js        the coupled dq model in the browser, checked against Python by the parity script
```
