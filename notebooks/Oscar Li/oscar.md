# Position-Sound Accurate Electric Snare Drum

**Oscar Li — ECE 445, Fall 2026**  
**Team 42:** Tim Dager, Kadin Shaheen, and Oscar Li


## September 9, 2026 — Brainstorming Call: Project Scope and High-Level Requirements

**Objectives.** Agree as a team on what the project is and how to proceed, choose the high-level requirements we will design against, and decide which kind of sensor to start with.

Tim, Kadin and I had a three-hour call to flesh out the project. The idea is an electronic snare drum that knows where on the head it was struck, not only how hard, so a strike near the center and a strike near the rim can trigger different sounds. Most of the call went into deciding what the drum has to do well for that to be worth playing.

We settled on two high-level requirements: positional accuracy and latency. Positional accuracy is the point of the project, since a drum that can't tell where it was hit is just a normal trigger pad. Latency decides whether the drum can be played at all, because a drummer locks in on the sound their strike makes. We didn't set the exact numbers on the call. The accuracy target depends on how finely the head should be divided into zones, and the latency target depends on the research below. Both will be fixed in the proposal.

I looked into how much latency a player can tolerate. The commonly quoted human reaction time of 200 to 250 ms [1] doesn't apply here. That figure measures how long it takes to see a stimulus and respond with a movement, which is hand-eye reaction. A drummer isn't reacting to anything. They make the strike themselves and hear whether the sound lines up with what they felt, and people notice that kind of mismatch at a much smaller scale. Studies of digital musical instruments put the point where the delay between an action and its sound starts to be noticeable at around 20 ms, with some players sensitive to less, especially when the delay varies from hit to hit [2], [3]. I'm treating 20 ms as an upper bound on total delay from strike to sound, so our own budget has to come in under it to leave room for the computer and audio interface that play the sound.

The group also discussed whether to rely only on an array of piezo sensors or to add a capacitive sensor. Piezo discs are cheap and are what commercial drum triggers already use. They also give a sharp onset in time, which is what a time difference of arrival (TDOA) approach needs: compare when the vibration from a strike reaches each sensor and solve for where it started. A capacitive sensor could add position information, but it needs electrodes on or under the head, it senses whatever conductive object is near it (the drummer's hand as much as the stick), and wooden sticks couple to it poorly. We decided to start with three piezo sensors. Three is the fewest that can locate a point on the head by TDOA, since two independent time differences give two equations for the two unknown coordinates. More sensors or a capacitive layer can be added later if three piezos can't reach the accuracy we need.

**References**

[1] R. J. Kosinski, "A literature review on reaction time," Clemson University, 2013.  
[2] N. P. Lago and F. Kon, "The quest for low latency," in *Proc. International Computer Music Conference (ICMC)*, 2004.  
[3] D. Wessel and M. Wright, "Problems and prospects for intimate musical control of computers," *Computer Music Journal*, vol. 26, no. 3, pp. 11-22, 2002.


## September 12, 2026 — Sensor Mount Review and Digital Potentiometer Research

**Objectives.** Review Tim's first CAD design for the piezo mount, and find out whether digital potentiometers could be used to tune the sensitivity of each sensor channel.

I reviewed Tim's initial CAD model of the sensor mount (`models/Prototype/drum_mount1.f3d`). The mount's job is to hold each piezo disc in a fixed spot under the mesh head and press it against the mesh through foam. For TDOA the mount has to do two things well. It has to fix each sensor's position, because the solver assumes known sensor coordinates and any error there turns directly into position error. It also has to apply the same preload every time, because the foam compression sets how strongly the head couples into the piezo. Two mounts with different preload will give different signal amplitudes for the same hit, and the mesh tension and foam will also vary from drum to drum.

That variation is why I looked into digital potentiometers. If each channel's gain can be set from the microcontroller, the firmware can even out sensors that respond more or less strongly than the others, and we could adjust sensitivity during calibration without changing parts. The simplest way to do this is to put the digital potentiometer, wired as a variable resistor, in the feedback network of a non-inverting op-amp stage, which sets the gain to

$$G = 1 + \frac{R_f}{R_g} \tag{1}$$

where $R_f$ is the feedback resistance and $R_g$ the resistance to the reference [1]. The potentiometer's resistance is $R_f = R_{AB} \, n / 2^m$ (plus its wiper resistance) for wiper code $n$ on an $m$-bit part with end-to-end resistance $R_{AB}$, so the gain moves in steps rather than continuously.

Common parts are set over I2C or SPI with 7- or 8-bit resolution, and some keep their setting in nonvolatile memory. The drawbacks for our circuit are that the terminals can't go outside the supply rails, so the signal has to be biased to 1.65 V before it reaches the potentiometer; the end-to-end resistance tolerance is loose (often ±20%), so calibration would still have to absorb channel-to-channel gain differences; and each channel needs another chip and more MCU lines. Before committing board space to them, we need real piezo waveforms from Tim's mount to see how much the channels actually differ. If the spread is small, a fixed gain with a per-channel threshold and scale factor in firmware may be enough.

**References**

[1] R. Mancini, ed., *Op Amps for Everyone*, Texas Instruments, SLOD006, ch. 3 (non-inverting amplifier).


## September 28, 2026 — Team Call and Microcontroller Selection

**Objectives.** Settle on the exact microcontroller for the first board before the schematic is finalized for the PCB order on September 30, and choose a part that can sample every piezo channel accurately and quickly enough to locate a strike.

Tim, Kadin and I had a three-hour call to work through the microcontroller choice. The architecture is the one from our proposal: piezoelectric sensors under the mesh head, with the strike located from the differences in when its vibration reaches each sensor (time difference of arrival, TDOA). Each sensor feeds an analog front end that conditions the signal for an ADC. A microcontroller digitizes all the channels, computes the strike position, and sends the result to a computer as USB MIDI.

```mermaid
flowchart LR
    H[Strike on mesh head] --> P[Piezo sensors x4]
    P --> A[Analog front end<br/>protection, bias, buffer, RC filter]
    A --> M[STM32G4<br/>ADCs + TDOA solve]
    M -->|USB MIDI| PC[Computer / DAW]
```

Figure 1. System architecture from the project proposal.

My part of the call was researching the microcontroller. We wanted to stay within the STM32G4 family, which combines several independent ADCs, a Cortex-M4 with an FPU for the position solve, and full-speed USB on chip [1]. I compared parts in the family by package, pin count, RAM and ADC capability. ADC capability and RAM mattered most, and among the parts that met those needs I wanted the cheapest.

| Part | ADCs (12-bit, up to 4 Msps each) | SRAM | Flash | Packages | Notes |
|---|---|---|---|---|---|
| STM32G431 | 2 | 32 KB | up to 128 KB | 32 to 100 pins | Cheapest; Tim has a dev board |
| STM32G473 | 5 | 128 KB | up to 512 KB | 48 to 128 pins | Chosen |
| STM32G474 | 5 | 128 KB | up to 512 KB | 48 to 128 pins | Same as G473 plus HRTIM, which we don't need |

Table 1. STM32G4 parts compared [1], [3], [4].

The ADC requirement comes from how TDOA works. Position is computed from the relative arrival times, so the channels have to be sampled together. A single ADC scanning $N$ channels converts them one after another, so channel $k$ is sampled

$$t_k = k \, t_{conv}, \qquad t_{conv} = \frac{t_{smp} + 12.5}{f_{ADC}} \tag{2}$$

after the first channel, where $t_{smp}$ is the programmed sampling time in ADC clock cycles and 12.5 cycles is the 12-bit conversion time [2]. Sharing an ADC also divides its sample rate between channels and forces short sampling times on each input. With one ADC per sensor, every converter starts on the same trigger, the skew between channels is zero, and each channel gets the full sample rate and as long a sampling time as it needs. The G473 has five independent 12-bit SAR ADCs, each able to reach 4 Msps (0.25 µs per conversion) on its fast channels, with hardware oversampling up to 16-bit results [1]. That gives one ADC for each of four piezo sensors with one left over for a fifth sensor or a spare input. On the G431, four sensors would have to share two ADCs in pairs. (The board uses four piezo channels, one more than the three we agreed on September 9, so the solver has a redundant measurement.)

RAM sets how much signal we can hold. The firmware keeps a ring buffer of recent samples for every channel so it can look back at the pre-trigger part of a hit. The buffer needs

$$M = N_{ch} \, f_s \, T_{buf} \, b \tag{3}$$

bytes, where $N_{ch}$ is the channel count, $f_s$ the per-channel sample rate, $T_{buf}$ the buffered time, and $b = 2$ bytes per 12-bit sample. For example, five channels at 100 kHz holding about 41 ms (4096 samples) each need 40 KB. That is already more than the G431's 32 KB of SRAM before the USB stack, solver and other buffers are counted. The G473's 128 KB leaves plenty of margin and avoids adding external memory to the board.

We chose the STM32G473. It meets the ADC and RAM requirements, and it is generally cheaper than the G474, which has the same ADCs and memory plus a high-resolution timer we have no use for. The G431 dev board is still useful for early firmware and breadboard tests.

During the call I also started a pin configuration for the G473 in STM32CubeIDE on the 48-pin LQFP, the smallest package. The analog inputs, USB and SWD all fit, so we didn't need a larger one. Each ADC only connects to certain pins, and some pins are shared between two ADCs, so the main job was picking one input per piezo sensor that belongs to a different ADC from the others. That way each sensor gets its own converter. I also reserved the pins with fixed functions: PA11 and PA12 for USB, and PA13 and PA14 for SWD debugging. I read the ADC chapter of RM0440 [2] and the pinout tables in the datasheet [1] to check the channel options. Fast channels allow the shortest sampling times and the full conversion rate, while slow channels are limited to lower rates, so the piezo inputs should use fast channels. Every ADC can sample its channel as a single regular conversion, and all four can start from the same timer trigger.

I also read up on priority levels. Each ADC's results are moved to RAM by its own DMA channel, and the DMA controller has four request priority levels (low, medium, high, very high). Requests at the same level are served in order of channel number [2]. The interrupts behind these transfers also need NVIC priorities that keep USB traffic from delaying sample collection. We still have to set these priorities in firmware.

**References**

[1] STMicroelectronics, *STM32G473xB/xC/xE datasheet: Arm Cortex-M4 32-bit MCU+FPU, 170 MHz, with analog and math accelerators*.  
[2] STMicroelectronics, *RM0440 Reference manual: STM32G4 Series advanced Arm-based 32-bit MCUs*, ADC and DMA chapters.  
[3] STMicroelectronics, *STM32G431x6/x8/xB datasheet*.  
[4] STMicroelectronics, *STM32G474xB/xC/xE datasheet*.


## September 29, 2026 — Revision 1 PCB Layout

**Objectives.** Work on the layout of the revision 1 board ahead of the first PCB order on September 30, and make sure the board meets the fab's manufacturing limits.

I worked on my own revision of the KiCad layout (`boards/hit-localization-board`). The revision 1 board is a two-layer, 1.6 mm board that carries the full system: the STM32G473 in its LQFP-48 package, the four-channel analog front end built around a TLV9064 (TSSOP-14) quad op-amp, the 3.3 V regulator (SOT-223), a USB-C connector, and an SWD header for programming. Passives are 0805 with the hand-solder pad variants, since we will assemble the board ourselves. The board also has 15 through-hole test points for probing signals during bring-up and four M3 mounting holes.

I laid out against the board's design rules, which match the fab's standard process [1]:

| Rule | Value |
|---|---|
| Minimum track width | 0.15 mm |
| Minimum copper clearance | 0.15 mm |
| Minimum via diameter | 0.3 mm |
| Minimum drill | 0.3 mm |
| Minimum via annular ring | 0.15 mm |
| Copper to board edge | 0.3 mm |
| Pad to solder mask clearance | 0 (expansion left to the fab) |

Table 2. Revision 1 design rules.

**References**

[1] PCBWay, *PCB manufacturing capabilities* (standard process limits for track, spacing, drill and solder mask).


## September 30, 2026 — USB-C Footprint Correction and Design Rule Fixes

**Objectives.** Bring my layout work in line with Kadin's revision, clear the design rule check (DRC) errors around the USB-C connector, and make sure the connector footprint matches the part we are ordering.

Kadin's revision of the layout was further along than mine, so I switched to it and continued from there instead of merging the two. Running DRC on it showed errors on the signal traces around the USB-C connector. The connector's signal pads are on a 0.5 mm pitch, so traces leaving them have very little room. I spent a while rerouting the D+ and D- traces to clear the errors.

While working on this, Kadin and I noticed that the connector footprint didn't match the exact USB-C part on our order form. The layout used KiCad's generic footprint for the GCT USB4105 family (`USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal`), but we are ordering the specific USB4105-GF-A-060 [2]. A footprint that is even slightly off from the real part means pads that don't line up with its pins, so I found the manufacturer's own symbol, footprint and 3D model for the USB4105-GF-A-060 and put them in the project's `libraries/` folder. I added that folder to the project's symbol and footprint library tables so the files travel with the repo and open the same way on everyone's machine. Then I swapped the connector in both the schematic and the layout to the new part (`USB4105-GF-A-060:GCT_USB4105-GF-A-060`) and reconnected the traces to its pads. The 3D model also lets us check in the 3D viewer that the receptacle lines up with the board edge so a cable can plug in.

With the new footprint in place, I fixed the remaining trace width error. The CC1 and CC2 traces were 0.25 mm wide, which didn't match the 0.2 mm track width set by our default net class. I narrowed them to 0.2 mm, which cleared the error. The D+ and D- traces were already 0.2 mm.

I also checked the solder mask expansion, which matters most around the LQFP-48. Its pins are on a 0.5 mm pitch, so the gap between neighboring pads is only about 0.2 mm. Any expansion we add in KiCad comes out of the strip of solder mask between pads, and if that strip gets too thin the fab removes it, which makes solder bridges between pins much more likely when hand soldering. Our pad-to-mask clearance is set to 0 (Table 2), so the fab applies its own expansion and keeps the mask between pads where its process allows.

**References**

[1] PCBWay, *PCB manufacturing capabilities*.  
[2] GCT, *USB4105-GF-A-060 USB Type-C receptacle, 16 pin, USB 2.0* product drawing and datasheet.


## October 3, 2026 — TDOA Algorithm Research and Design Review Graphics

**Objectives.** Understand the time difference of arrival (TDOA) method well enough to choose a way of solving it on the STM32G473, and make graphics explaining it for our design review.

TDOA locates a strike from the differences in when its vibration reaches each sensor, not from the absolute arrival times, so we never need to know the instant the stick hit the head. For a pair of sensors at $s_i$ and $s_j$, a measured arrival difference fixes the difference in distance from the strike point $p$ to each sensor:

$$\lVert p - s_i \rVert - \lVert p - s_j \rVert = v \, (t_i - t_j) \tag{4}$$

where $v$ is the speed of the wave in the drum head. The set of points with a fixed difference of distances to two foci is one branch of a hyperbola, so each sensor pair defines a hyperbola with the two sensors as its foci, and the strike lies on it. With three sensors there are two independent pairs, and the strike is where their hyperbolas cross [1]. Any further sensor adds another hyperbola that should pass through the same point.

Solving Eq. 4 directly means intersecting hyperbolas, which has no simple general formula. The closed-form methods I found square the range equations to remove the square roots, which turns the problem into a linear system with the distance to the reference sensor as an extra unknown [2]. These work, but the squaring makes them more sensitive to timing noise, and they handle extra sensors and bad measurements less gracefully than a least-squares fit. For the STM32 it is more practical to linearize the problem and iterate, which is the Gauss-Newton method [1], [3]. Picking one sensor as the reference and writing $d_i = v (t_i - t_{ref})$, each other sensor gives a residual

$$r_i(p) = \lVert p - s_i \rVert - \lVert p - s_{ref} \rVert - d_i \tag{5}$$

and the solver looks for the $p$ that minimizes $\sum_i r_i^2$. Each row of the Jacobian is the difference of the unit vectors pointing from the two sensors toward the current estimate,

$$J_i = \frac{(p - s_i)^\top}{\lVert p - s_i \rVert} - \frac{(p - s_{ref})^\top}{\lVert p - s_{ref} \rVert} \tag{6}$$

and each iteration moves the estimate by the least-squares step

$$p_{k+1} = p_k - \left( J^\top J \right)^{-1} J^\top r(p_k) \tag{7}$$

This suits the microcontroller well. For a 2D position, $J^\top J$ is only 2×2, so each step costs a few square roots and the inverse of a 2×2 matrix, all in single precision on the M4's FPU. Strikes always land inside the sensor ring, so starting from the center of the array gives a good first guess and the method should converge in a handful of iterations. The same code works for three sensors or more, and the leftover residual after convergence tells us how well the measurements agree, which can be used to reject a bad fix.

I also made graphics explaining the TDOA idea for our design review.

**References**

[1] W. H. Foy, "Position-location solutions by Taylor-series estimation," *IEEE Transactions on Aerospace and Electronic Systems*, vol. AES-12, no. 2, pp. 187-194, 1976.  
[2] Y. T. Chan and K. C. Ho, "A simple and efficient estimator for hyperbolic location," *IEEE Transactions on Signal Processing*, vol. 42, no. 8, pp. 1905-1915, 1994.  
[3] J. Nocedal and S. J. Wright, *Numerical Optimization*, 2nd ed., Springer, 2006, ch. 10 (nonlinear least squares).


## October 11, 2026 — Breadboard Review and Debugging

**Objectives.** Review the breadboard prototype Tim and Kadin assembled, and track down two problems: a piezo channel whose signal looked like the sensor was rebounding, and frequencies showing up in the wrong place on the spectrum display.

The breadboard follows the front end from our schematic. Each piezo disc goes through BAT54S clamp diodes and is biased to 1.65 V, a TLV906x op-amp buffers it at unity gain, and an RC low-pass filter feeds the ADC. The ADC is on the STM32G431 dev board, which streams raw samples over USB CDC to Tim's Python visualizer (`piezo_live.py`). The visualizer shows a scope trace and a spectrogram (waterfall).

```mermaid
flowchart LR
    P[Piezo disc in mount] --> C[BAT54S clamp + 1.65 V bias]
    C --> B[TLV906x unity-gain buffer]
    B --> F[RC low-pass]
    F --> M[STM32G431 dev board ADC]
    M -->|USB CDC raw samples| V[piezo_live.py<br/>scope + waterfall]
```

Figure 2. Breadboard test setup.

The first problem was a piezo whose signal looked like the sensor was rebounding after a strike. I diagnosed that the disc was wired backward. A piezo disc's output polarity depends on which face is connected to the signal and which to ground, so with the leads swapped the channel puts out the same waveform inverted around the 1.65 V bias, and the first half-wave goes the opposite way from a correctly wired disc. Swapping the leads fixed it. Every disc on the drum needs to be wired with the same face to signal so the channels can be compared.

The second problem was in the waterfall display. Its frequency axis only goes up to a fixed maximum, and frequencies above that didn't drop off the plot. They reappeared lower on the axis instead, as if wrapped around: if the axis ran from 1 kHz to 10 kHz, an 11 kHz component would show up at 1 kHz. So any high-frequency energy from a strike shows up as false low-frequency content, and the waterfall can't be trusted for judging the spectrum of the piezo signal until this is fixed. I only noted the problem today and did not fix it.


## October 20, 2026 — Revision 1 Board Assembly

**Objectives.** Assemble the revision 1 PCB.

I placed and soldered all of the surface-mount components on the revision 1 board. The fine-pitch parts needed the most care, since solder bridges between neighboring pins are easy to create: the STM32G473 (LQFP-48, 0.5 mm pitch), the TLV9064 (TSSOP-14, 0.65 mm pitch) and the USB-C receptacle's signal pads (0.5 mm pitch). The rest were 0805 passives on the hand-solder footprints we chose during layout, plus the SOT-23 and SOT-223 parts and the indicator LEDs. Kadin then soldered the through-hole parts (test points and headers) and verified the assembled board.


## October 27, 2026 — TA Meeting and Expansion Brainstorming

**Objectives.** Respond to TA feedback on the project's complexity and brainstorm ways to expand the board's hardware.

At our TA meeting, Aniket said the analog circuitry on our board is relatively simple (clamps, bias, a unity-gain buffer and an RC filter per channel), and that we should expand it to earn complexity points. Afterward Kadin and I brainstormed options:

- **On-board audio:** the drum would play its own sounds through a speaker or headphone output instead of relying only on a computer over USB MIDI. This adds a real analog output stage (a DAC or audio codec, filtering and an amplifier), so it addresses the feedback directly, but it is the largest change of the three.
- **More on-board memory:** external memory to store several audio configurations (sample sets or zone mappings) that the drum can switch between. This mostly makes sense together with on-board audio, since audio samples are far larger than the STM32G473's internal flash and RAM.
- **More complex power separation:** a more involved split between DC power and AC signal paths on the board than the single filtered analog rail we have now.

We haven't decided on any of these yet.


## November 30, 2026 — Firmware Review, TDOA Latency and Accuracy Changes

**Objectives.** Review the rev 2.0 STM32G473 firmware and find what in the TDOA pipeline limits position accuracy or adds latency.

I started by going through the rev 2.0 firmware to get a full picture of the hit pipeline. The four piezo channels (ADC2 to ADC5) and the spare ADC1 input are all triggered off the same TIM3 edge at $f_s = 100$ kHz. DMA fills a 4096-sample ring buffer in 128-sample chunks, and when a channel's envelope crosses its noise floor the firmware latches a 1024-sample window with 512 samples of pre-roll. `hit_window()` then finds the onset on each channel, converts the arrival differences to path lengths, and hands them to the Gauss-Newton solver in `tdoa_solve.c`, which minimizes the sum of the squared residuals from Eq. 5 (October 3). The sensors sit on a 125.72 mm radius and the wave speed in the head is $v = 87.576$ m/s. An onset error of $\delta n$ samples turns into a path-length error of

$$\delta d = \frac{v \, \delta n}{f_s} \tag{8}$$

which is 0.876 mm per sample at 100 kHz. At that scale the onset detector sets the accuracy floor more than the solver does. The solver itself only runs a handful of iterations and isn't worth optimizing.

While reviewing the USB side I confirmed the board enumerates as a CDC + MIDI composite device. The CDC port carries the binary telemetry frames and the text tuning commands and is our only debug channel; the MIDI port sends a note per zone, and the note goes out before the telemetry frame so CDC traffic can't delay it. I also found what looks like a real bug: `usbd_conf.c` only reserves packet memory (PMA) for EP0 and the CDC endpoints. The MIDI endpoints 0x83 and 0x02 default to address 0, on top of the buffer descriptor table, and the table entry for endpoint 3 (0x18 to 0x1F) overlaps EP0's OUT buffer. I left this alone for today. The fix should be moving EP0's buffers to 0x20 or later and giving each MIDI endpoint 64 bytes. Separately, the prebuilt images in `firmware/` don't match the current source, so they shouldn't be treated as builds of this code.

On latency, the window closes 6.4 ms after the trigger chunk starts. Most of that wait is unavoidable, since the worst arrival spread we've measured is 4.3 ms. The real problem was what happens after the window closes: the Debug build was compiled at `-O0` and the CPU was running at 16 MHz straight off the HSI. Counting cycles for the window copy, the per-sample onset search on five channels, and packing the waveform data, I estimated around 25 ms per hit before the MIDI note goes out. That would break our 15 ms requirement by itself. This is an estimate and still needs to be measured.

To fix it I moved the CPU clock onto the PLL, which was already configured but not driving anything. I raised the flash latency from 0 to 3 wait states, which RM0440 allows up to 120 MHz in range 1 normal mode. USB stays on HSI48, and TIM3 derives its period from the bus clock (960 ticks), so the sample rate stays at 100 kHz without touching `buf.c`. I also switched the Debug build from `-O0` to `-O2` in `.cproject`.

Raising HCLK had a side effect on the ADCs. They run from HCLK/2, so the ADC clock would have gone from 8 MHz to 48 MHz and cut the sampling time on the piezo inputs from 1.56 µs to about 0.26 µs. I changed the prescaler to HCLK/4 and the sampling time to 47.5 cycles in `buf.c` which is a slightly longer sampling time than before and still well inside the 10 µs sample period. I made the matching changes in the CubeMX `.ioc` (system clock mux set to PLLCLK, ADC prescaler /4) so regenerating code won't revert the clock.

For accuracy, I found two problems in `channel_onset()` in `hit.c`. The first is that the onset was taken as the first crossing of a fixed threshold $T$. For an edge $x(t) = k(t - t_0)$ that crossing lands at

$$t_c = t_0 + \frac{T}{k} \tag{9}$$

so a soft, shallow edge reads later than a loud, steep one. The sensor nearest the strike is always loud and the far ones soft, so this error changes with hit position, and the fixed per-channel calibration offsets have no way of removing it. The second problem is that every deviation was measured from a hardcoded 2048 rather than from where the channel actually rests. A channel sitting off mid-scale gets a higher threshold, and its rising and falling edges cross at different times.

I fixed the baseline by taking the mean of the first $N_{pre} = 204$ samples of the window, which is all pre-roll, and now measure the noise and threshold from that mean $\mu$ instead. For the loudness error, once sample $i$ is the first above $T$, I extend the line through $x_{i-1}$ and $x_i$ back to where it reaches the baseline:

$$\hat{t} = i - \frac{y_i}{y_i - y_{i-1}}, \qquad y_j = x_j - \mu \tag{10}$$

I capped the step back at 8 samples, since on a nearly flat edge the slope is mostly noise. The onset sent to the PC is now this traced-back value, which keeps `calibrate_grid.py` fitting offsets to the same quantity the firmware uses.

`main.c`, `buf.c` and `hit.c` compile cleanly with ARM GCC 13.3 at `-O2 -Wall -Wextra`, but I haven't done a full link or flashed the board yet. To sanity-check the onset change, I ran a Python copy of the old and new onset code on ideal linear edges with the true onset at sample 500.3 and $T = 60$ counts:

| Edge slope (counts/sample) | Old error (samples) | New error (samples) |
|---|---|---|
| 200 | +0.13 | −0.30 |
| 60 | +1.02 | +0.02 |
| 20 | +3.05 | +0.05 |
| 10 | +6.10 | +0.10 |
| 7.5 | +8.07 | +0.57 |

Table 3. Onset error before and after the trace-back change on synthetic edges.

The gap between loud and soft edges drops from about 8 samples, roughly 7 mm by Eq. 8, to under one sample. The −0.30 at slope 200 is just rounding in the test signal. Real piezo edges are noisier than this, so I expect the hardware result to be worse. Because the onset definition changed, the offsets in `hit_geom.h` and `calib.json` are now stale and the board has to be recalibrated before positions can be trusted.

I also considered a few other changes and decided against them for now. Ending the window as soon as all four onsets are found would save 2 to 4 ms on a typical hit, but it means restructuring how windows are handled. Letting the trigger envelope jump straight to a new peak would save up to 1.28 ms on soft hits at the cost of more false triggers. Solving for wave speed on every hit would handle retuning the drum, but it uses up the extra sensor the residual check relies on to reject bad fixes.

Finally, I added `Debug/` and `Release/` to `.gitignore` and removed the committed `Debug/` build folders from the repo.


## December 1, 2026 — USB MIDI Output Fixes

**Objectives.** Fix the USB MIDI bugs found in yesterday's review and test them without flashing the board.

I first checked that these weren't TinyUSB problems. The current build uses ST's USB library with our own CDC + MIDI composite class; TinyUSB only shows up in the old `MIDI_ONLY.bin` image, so the bugs were in our code.

The packet memory fix went into `usbd_conf.c`. Every endpoint buffer now starts at 0x40 or later, past the buffer descriptor table, and the two MIDI endpoints got their own 64-byte buffers at 0x180 and 0x1C0. I also moved MIDI OUT from 0x02 to 0x03. An endpoint number has one type register shared by both directions, and 0x82 is CDC's interrupt endpoint while MIDI needs bulk.

The second bug was in `midi.c`. The MIDI IN endpoint holds one transfer at a time, so when a repeat strike on the same zone sent a Note Off for the old note, the Note On right after it found the endpoint busy and was dropped. A fast roll on one zone only sounded its first stroke, and a Note Off that couldn't be sent was marked done anyway, which could leave notes stuck on. I replaced the direct sends with a 16-event queue that is flushed as a single transfer once the endpoint is free. A waiting note is delayed by at most about 1 ms.

Testing turned up a third bug. Byte 0 of a USB-MIDI 1.0 event is the cable number in the high nibble and the code index in the low nibble, so a Note On on cable 0 starts with 0x09. Our code had the nibbles swapped and sent 0x90, which a class-compliant driver treats as a reserved event on cable 9 and throws away. Even with the other two fixes, no notes would have reached a DAW.

To test without hardware I installed the Zig C compiler through pip and wrote `tests/test_firmware.c`, which compiles the real `midi.c`, `hit.c` and `tdoa_solve.c` on the PC with stand-ins for the HAL and the USB endpoint. All checks pass: a re-trigger sends Note Off and Note On together in one 8-byte transfer, a Note On waits out a busy endpoint instead of being lost, a Note Off is retried, and the onset trace-back lands within one sample across 18 edge cases. Run against the old `midi.c`, five checks fail, so the tests do catch the original bugs. A separate script read `usbd_conf.c` and confirmed no endpoint buffer overlaps the descriptor table or another buffer.

The fixes are on `latency_test` but still untested on the board. Once it's flashed I need to check that the COM port still opens after notes have been played, which is the failure the packet memory bug would have caused, and that every stroke of a fast roll shows up in a DAW.
