# Position-Sound Accurate Electric Snare Drum

**Kadin Shaheen — ECE 445, Fall 2026**  
**Team 42:** Tim Dager, Kadin Shaheen, and Oscar Li

*Entries after September 27 were retrospectively reconstructed from dated engineering discussions, Git history, project documentation, and recollection. Dates reflect when the engineering work occurred rather than necessarily when changes were committed.*


## Engineering Entries

### September 18, 2026 — Project Proposal

**Objectives:** Finalize the project proposal, system architecture, and preliminary requirements.

Most of today's work went into finishing the project proposal. We settled on the basic system architecture: at least three piezoelectric sensors attached to a mesh drum feed an analog preprocessing circuit, the signals are sampled by an STM32G4, and the calculated strike location is sent to a computer over USB MIDI. We may include additional sensors if there is enough PCB space and testing shows that the additional information is useful.

I revised the block diagram and helped rewrite the subsystem descriptions and requirements. The main requirements in the proposal were at least ten distinguishable radial zones, recognition by a computer as a USB MIDI device, and no more than 15 ms of device latency. The device will use 5 V from USB-C without USB Power Delivery and generate a 3.3 V rail for the MCU and analog circuitry. I used 200 mA as a conservative preliminary power requirement, although this will need to be updated as decisions are made. Power components will be selected with sufficent maximum current overhead.

Several implementation details were intentionally left open. We still need to select the exact STM32G4, piezo sensors, analog filter values, and number of populated channels. We also need measured current consumption before deciding whether an LDO is sufficient or a buck converter is necessary.

### September 23, 2026 — MCU and Sensor Research

**Objectives:** Investigate MCU selection, ADC architecture, and piezoelectric sensor options.

Today was the day of our second TA meeting for the project. Tim had a chance to get started on the project, and I get caught up with our design so I spent time reviewing the STM32G4 family and how its ADCs are organized. The important distinction is that the large number of ADC channels does not mean that every input has its own converter. Multiple input channels are multiplexed into a smaller number of ADC cores. For our timing measurements, I'm thinking it would be useful to distribute the primary piezo channels across multiple ADCs to reduce the delay between samples. If we were to use the a single ADC on the STM32G4 at 0.25 µs, with up to 6 channels, we would see 5 x 0.25 µs of typical delay before the 6th channel is measured. More ADC allow parallelism, which can be a major benefit at least for the 3-4 piezos we're requiring for our design. This is why I'm very interested in utilizing the STM32G473x or STMG474x MCUs.

The STM32G474 appears to be a strong candidate because it has 5 ADCs, native USB 2.0, DSP instructions, CORDIC/FMAC accelerators, 512 KB of Flash, and 128 KB of SRAM. I'm not sure how to estimate the exact SRAM or Flash we need, and I know that depends on implementation, but this is the highest values of both we can get in this specific family. Since we're not using on board Audio samples, it should make this sufficient. I'd like to stay away from dealing with PCB design with a SRAM chip or Flash memory chip if possible, because it adds a ton of variables. The 48- versus 64-pin package decision can wait until the required pins are known. Tim obtained an STM32G431 development board, which should still be useful for firmware and breadboard testing even if the final PCB uses a G474 or related part. We decided not to make external Flash part of the initial design because the MCU memory should be sufficient for short circular buffers and real-time processing.

We also discussed piezo selection. There is not enough information in typical piezo listings to confidently select one part without physical testing because the foam, preload, drum mesh, and mounting geometry will all change the response. Our current plan is to compare a few different passive piezo diaphragms using a repeatable foam mount. A small 3D-printed fixture may help keep the position and preload consistent.

I reviewed Tim's preliminary four-channel analog schematic. The overall approach—input protection, biasing, a unity-gain buffer, and an RC filter before each ADC input—seems reasonable, but the component values cannot be finalized until we measure actual piezo waveforms. We also noted that the Schottky clamp orientation of the BAT54S and exact input network might need another review.

### September 26, 2026 — Analog Bias and Grounding

**Objectives:** Develop the analog bias supply and review grounding and protection circuitry.

I worked through how to generate the 1.65 V bias needed to center the piezo signals within the STM32's 0–3.3 V ADC range. The current plan is to divide the filtered analog 3.3 V rail using two equal resistors, filter the midpoint with capacitors, and buffer it with a unity-gain op-amp. A TLV9001 should be sufficient for this job and uses less power than using another high-bandwidth TLV906x amplifier. I named the resulting rail `1V65`.
I was initially a bit confused with the design for the analog preprocessing components with the 1.65V source coming in through a 1 MΩ resistor, but I think this topology is actually better than just a simple resistor divider network, because it separates the voltage reference from the Analog Op Amps. I know this TLV9001 will add some noice from the op amp, and since it's in a non inverting voltage follower setup, it will still pass any noise to the analog network. I'm thinking we can add some spots for capacitors and hopefully we have enough time to measure noise on the breadboard before committing to this design for the first PCB order on the 30th.

I also did an overall clean up of the board. I made the analog preprocessing components a bit cleaner with a 1V65 source, just to make the schematic more legible. I also changed component association numbers to make it a bit easier so we don't have randomly high numbered capacitors in certain places. I also DNP'd the Bidirectional TVS diodes on the Analog Preprocessing board until we have time to figure out if these are necessary. I think they are redundant, and potentially could harm the design with added parasitics. I get why Tim added it, but at the moment, we can either add the footprints to the board or decide to take them off before the PCB order.

I was thinking that we should use one continuous ground plane rather than splitting analog and digital ground. I know that's not as common in mixed signal design, but if we keep the analog components and their return paths together through placement, while the USB and digital current paths are kept away from the sensitive ADC inputs, I think we'll have a perfectly capable board. I did consider a star grounding system between the Analog and Digital grounds, but I think it's a bit over kill for this design. We will still need proper routing, and ensure that analog and digital is separated, but I since we're not dealing in extremely high frequencies of noise, it should be perfectly fine to just filter what we can. The STM32's `VDDA` will be supplied from a filtered analog rail, with local decoupling at `VDDA`, `VREF+`, and `VSSA`. I also looked at the STM32 Schematic, and the pin layout is very generous for this as the analog power and components can all be on one bank of the chip.

I also have been looking into some other parts such as a TVS diode, an EFuse to limit incoming and outgoing current transients. I'll come back to this tomorrow.

The remaining analog questions are the coupling capacitor and bias-resistor values, the useful signal bandwidth, the final low-pass topology, and the maximum piezo voltage under a hard strike. Tim's been working on testing the analog preprocessing with his STM32G4 dev board, so I'll wait to see what he comes back with on that. 

### September 27, 2026 — Power Supply Schematic

**Objectives:** Develop the USB power supply schematic and investigate regulator and MCU options.

I completed most of the power-supply schematic. The USB-C input uses 5.1 kΩ pull-down resistors on `CC1` and `CC2`, just to make the device act as a power sink; `SBU1` and `SBU2` are NC'd. A Würth 82400102 TVS/ESD array protects VBUS and the USB 2.0 data lines. I added a TPS2553 adjustable current-limited switch as an EFUSE, which is set with a 59k resistor on Ilim, and a solder jumper that can select either its protected output or raw VBUS during debugging. The jumper will allow us to at least verify if more of the downstream board works if the TPS2553 isn't working. The 59k resistor on Ilim still needs to be verified. Since this device has a Fault warning pin, which is pulled low when there is a fault, I decided to add a 100k pull DMP2045U-7 PMOS off of the TA order form, and the TPS2553 Fault pin should pull the gate of the PMOS low, causing a VGS = -5V, allowing the PMOS to drive an LED. It's not as simple as just running the LED through the Fault pin itself, but this is a bit more robust. This should give some more indication on when a fault occurs. This circuitry still needs to be reverified with power consumption as well as PMOS forward drive current. I'm currently asking the team if we want a power switch on the board, because the EN pin of the TPS2553 makes this very easy to add a low current switch. I also did consider the TPS2553-1, but that specific chip would require us to have some sort of EN reset circuit, but with the TPS2553, it will attempt to reset itself without requiring you reassert EN high.


After looking through the E-Shop, and TA order form, I landed on two regulators, one was the AP2112K-3.3 in SOT-223-5 or the LD1117S33 in SOT-223-3L. My concern is that we don't have an actual power requirement, so based off simple calculations is we're below a 200 mA estimate, we should be fine in either package, but since the we might be seeing 300 mA+ if our current budget is way underestimated, I feel more comfortable with the power dissipation capability of the LD1117S33, so that is what has currently been selected. It's a great option with low area requirements but better thermal dissipation than the AP2112K-3.3. At the preliminary worst-case load of 300 mA, its dissipation would be

$$
P_D=(5.0-3.3)(0.300)=0.51\text{ W}
\tag{1}
$$

This appears workable with appropriate copper area, but it needs to be checked thermally after assembly, especially because we're limited to 100 mm x 100 mm on one board. If the measured temperature or current is too high, a buck converter can be added before the LDO in a later revision. The buck converter may even get added for this round of the PCB order, depending on how much area we have left over. There are other components I'd rather see us incorporate first into the design.

The analog 3.3 V rail is separated from the main 3.3 V rail by an `MI0805K601R-10` ferrite bead. This part is rated for 600 Ω at 100 MHz, 1.5 A, and no more than 0.10 Ω DC resistance. The `1V65` circuit was also added using a 10 kΩ divider, local filtering, and a TLV9001 buffer, and I'm hoping to add more filtering close to the analog circuitry.

I also started selecting the power indicators. There will probably be one LED on protected 5 V and one on the main 3.3 V rail. I do not plan to add LEDs to `3V3A` or `1V65`, since those rails are better checked using test points. For the 5 V indicator, I found a high-efficiency LED specified at 60 mcd minimum and 150 mcd typical at 2 mA. With an approximately 2.1 V forward drop, a 1.5 kΩ resistor gives about 1.9 mA.

The power design is now ready for team review. The remaining items are selecting the final regulator capacitors, confirming the LED parts and resistors, adding test points, deciding whether we want a main power switch, and updating the current and thermal calculations after the other subsystem parts are fixed.

Lastly I started looking for exact STM32G4 parts. I'm leaning towards the STM32G474RET6. The xxRxx designates a 64 total pin count, I'd prefer to have a 64 pin, those xxCxx may be possible for us to use, as it's a 48 pin count. 48 pins is the lowest we can select from. xxExx designates 512 KB of Flash memory, which is the highest available, so xxExx should remain unchanged. xxTxx gives us an LQFP package which should be very usable for this device. The only other indicator we could maybe make work for that location would be xxUxx but that's an UFQFPN, which would be much harder for us to verify. the xx6 indicator is just the maximum temperature range, at -40 to 85 degrees C. That should be fine for us. The xxx3 indicator would offer better thermals, but it shouldn't be an issue. Now, the only problem is that STM32G474RET6 is not easy to find. Currently, I've landed on buying an STM32G483RET6 from Digikey. It is $10.02 for one chip in single quantity tray, but we only need 3-5, and this will likely be the most expensive component of our board anyways. I'm waiting on the teams response on this one.


### September 28, 2026 — MCU Selection and Power Supply Review

**Objectives:** Finalize the MCU selection and review the power supply before completing the PCB schematic.

We met as a team to review the available STM32G4 candidates, their ADC capabilities, package pinouts, availability, and cost. We compared approximately four candidate devices. Some of the 64-pin options were several dollars more expensive, and after reviewing the required pin assignments, we determined that the 48-pin package would be sufficient.

We selected the STM32G473CET3 because it was the least expensive available candidate that met our requirements. Its five ADC cores allow us to distribute the primary sensor inputs across separate converters, and its internal memory should be sufficient for our initial USB MIDI implementation.

I also updated the power supply schematic in preparation for completing the PCB layout.

### September 29, 2026 — Schematic Completion and PCB Layout

**Objectives:** Complete the remaining MCU circuitry, finalize component footprints, and design the initial PCB before the September 30 submission deadline.

With the STM32G473CET3 selected yesterday, I was able to finish the remaining MCU support circuitry. This included the digital and analog supply connections, local decoupling capacitors, SWD programming interface, reset and boot circuitry, and USB interface. We decided to use the MCU's internal oscillators rather than incorporating an external oscillator for this revision.

I finalized the peripheral pin assignments with particular consideration for the ADC inputs. I wanted to distribute the primary piezoelectric inputs across independent ADCs while maintaining the ability to connect additional sensors. The physical locations of the ADC-capable pins were also important because they would determine how the analog preprocessing circuitry could be arranged around the MCU.

After completing the schematic and assigning the remaining component footprints, I began working on the PCB layout. We are limited to a 100 mm × 100 mm PCB through the course fabrication order, although I would prefer to make the board smaller where possible.

I decided to use a two-layer PCB for this revision. My general approach was to perform most of the component placement and signal routing on the top layer while maintaining as much continuous ground copper as possible on the bottom layer. I wanted to avoid unnecessarily interrupting the ground return paths, particularly underneath the analog circuitry and USB data lines.

I established the following preliminary routing dimensions:

| Parameter | Dimension |
| --- | ---: |
| Standard signal trace width | 0.20 mm |
| Power trace width | 0.25–0.30 mm |
| Via diameter | 0.60 mm |
| Via drill diameter | 0.30 mm |
| Minimum connection width | 0.15 mm |

The power traces do not need to accommodate particularly large currents because I am currently designing around a maximum USB input current of 500 mA. However, I would still prefer to use wider traces where space permits to minimize voltage drop and trace resistance.

I routed the USB data lines as a differential pair using KiCad's differential-pair routing tools. Since we are using USB full-speed communication, I prioritized keeping the traces short, maintaining consistent spacing, and providing a continuous ground reference.

The analog preprocessing components were placed together near the MCU's ADC inputs. I also tried to maintain similar routing arrangements between the individual channels where possible, since differences between channels could introduce additional uncertainty into our timing measurements.

I considered the copper area available around the LD1117 for thermal dissipation and added ground stitching vias to connect the ground copper on both layers.

<!-- TODO: Insert initial PCB layout from September 29 Git history. -->

*Figure 1. Initial two-layer PCB layout showing the placement of the MCU, analog preprocessing channels, and power supply circuitry.*

We also attended the scheduled PCB review today. We did not receive much specific technical feedback that would influence the design, so the remaining review will primarily consist of our own schematic, footprint, routing, and manufacturing checks before tomorrow's submission deadline.

### September 30, 2026 — Final PCB Adjustments and Fabrication Submission

**Objectives:** Complete the remaining PCB corrections, resolve manufacturing design rule violations, and submit the first PCB revision for fabrication.

Most of today's work involved reviewing and correcting the initial PCB layout before the fabrication deadline.

One of the remaining issues was the USB-C receptacle footprint. The clearance between some of the connector's solder pads and the non-plated locating holes did not meet PCBWay's manufacturing design rules, resulting in DRC violations.

I considered whether to adjust the locations of the non-plated holes or the solder pads. Moving the locating holes would potentially introduce mechanical alignment issues because the positions of the plastic locating pegs are fixed by the connector housing. Instead, we decided to move the affected solder pads slightly farther away from the holes.

The connector's solder terminals protrude sufficiently from the housing that a small adjustment to the pad positions should not significantly affect our ability to solder the connector. This allows us to maintain the intended mechanical alignment while satisfying the fabrication clearance requirements.

<!-- TODO: Insert USB-C receptacle mechanical drawing and adjusted PCB footprint. -->

*Figure 2. USB-C receptacle footprint showing the non-plated locating holes and adjacent solder pads.*

I incorporated the updated connector footprint and the remaining changes to the analog preprocessing schematic into the PCB. I then completed the necessary placement and routing adjustments and reviewed the board for remaining manufacturing issues.

The completed PCB measures approximately 92.89 mm × 79.01 mm, which is within the course's 100 mm × 100 mm fabrication constraint. Mounting holes were included so that the PCB can eventually be secured within the drum using a separate mechanical mounting structure.

<!-- TODO: Insert final Revision 1 PCB front and rear renderings. -->

*Figure 3. Completed Revision 1 PCB submitted for fabrication.*

We completed the remaining manufacturing checks and submitted the board for fabrication through PCBWay.

There are still some uncertainties associated with the analog preprocessing component values because we have not completed the physical sensor testing. However, the board includes provisions for adjusting several of these components after fabrication.

The PCB also includes provisions for additional piezoelectric inputs beyond the primary sensor configuration. Connector `J5` is intended to remain unpopulated initially, but it provides an option for connecting two additional sensors if we determine that they are useful.

I would prefer to retain this flexibility rather than require another PCB revision solely to increase the number of available sensor inputs.

The first revision should provide a useful platform for evaluating the electrical hardware and beginning integration with the firmware.

### October 2, 2026 — Power Protection and Design Requirement Analysis

**Objectives:** Complete the electrical portions of the design document, refine the power protection requirements, develop subsystem verification procedures, and review the relationship between ADC sampling frequency and spatial resolution.

#### Overcurrent Protection

While working on the design document, I reconsidered the selection of the TPS2553 current-limited power distribution switch.

The standard TPS2553 operates in a constant-current mode during an overload condition. Although this limits the current drawn from the supply, it does not necessarily disconnect the downstream circuitry during a sustained overload. I originally preferred this behavior because it would allow the system to recover without requiring the user to reset the power switch.

However, after reviewing the [TPS2553 and TPS2553-1 datasheet](https://www.ti.com/lit/ds/symlink/tps2553.pdf) again, I think the TPS2553-1 is a better choice for our application because it provides latching overcurrent protection. If an overload persists beyond the device's fault response interval, the protected output is disabled and remains disabled until the device is reset.

Since the PCB includes a physical power switch connected to the enable circuitry, resetting the device following an overload should be straightforward. I would rather require the user to reset the device than allow the downstream circuitry to remain powered during a sustained fault.

I am currently working with an assumed USB input-current budget of 500 mA. To provide some overhead below this value, I am targeting a nominal current limit of approximately 450 mA. The tolerance of the current-limit threshold and the associated programming resistor also need to be considered.

For verification, I want the protected output to fall below 0.3 V within 20 ms following an overload. The output should remain disabled after the overload is removed and should recover after the power switch is toggled. Fault indicator LED `D9` should remain illuminated until the fault is reset.

The TPS2553 and TPS2553-1 have compatible pinouts, so this component substitution should not require a modification to the PCB that we have already submitted for fabrication.

#### Regulator Thermal Analysis

I also worked on estimating the operating temperature of the LD1117S33 under the conservative 300 mA load condition.

Using the previously calculated power dissipation of 0.51 W and an estimated junction-to-ambient thermal resistance of 110°C/W, the junction temperature can be approximated by

$$
T_J=T_A+P_D\theta_{JA}
\tag{2}
$$

Assuming an ambient temperature of 25°C,

$$
T_J=25+(0.51)(110)
=81.1^\circ\text{C}
\tag{3}
$$

This is below the regulator's maximum operating junction temperature of 125°C. However, the actual junction-to-ambient thermal resistance will depend on the PCB copper area and surrounding conditions, so this calculation should only be treated as a preliminary estimate.

I still think a linear regulator is appropriate for this revision, particularly because it avoids the additional switching noise and layout complexity associated with a buck converter.

For verification, I want to test the regulator under both the expected 200 mA load and the conservative 300 mA load. This can be accomplished using a laboratory electronic load while monitoring the output voltage. The regulator temperature should also be checked if there are any concerns about thermal performance.

#### ADC Sampling Frequency and Spatial Resolution

While reviewing the design document, I also reviewed Tim's preliminary calculations relating the propagation velocity of a strike across the drumhead to the required ADC sampling frequency. I noticed an error in the conversion from inches to millimeters and corrected the calculations using the appropriate drumhead dimensions.

Using the preliminary estimate of 2.5 ms for propagation across a distance of 10 inches, the corresponding propagation velocity is

$$
v=\frac{d}{\Delta t}
\tag{4}
$$

Converting the distance to meters,

$$
d=(10)(0.0254)=0.254\text{ m}
\tag{5}
$$

The estimated propagation velocity is therefore

$$
v=\frac{0.254}{0.0025}
=101.6\text{ m/s}
\tag{6}
$$

At a sampling frequency of 100 kS/s, the sampling period is

$$
T_s=\frac{1}{f_s}
=\frac{1}{100,000}
=10\ \mu\text{s}
\tag{7}
$$

The approximate distance traveled by the wave during one sampling interval is

$$
\Delta d=vT_s
\tag{8}
$$

$$
\Delta d=(101.6)(10\times10^{-6})
=1.016\text{ mm}
\tag{9}
$$

Using an approximate usable drumhead radius of 152.4 mm and dividing it into ten radial zones gives a nominal zone width of

$$
w_{\text{zone}}=\frac{152.4}{10}
=15.24\text{ mm}
\tag{10}
$$

This corresponds to approximately 15 sampling intervals over the distance of one radial zone.

<!-- TODO: Insert diagram showing sensor separation, wave propagation, and radial zone geometry. -->

*Figure 4. Preliminary sensor geometry and radial zone dimensions used for sampling frequency analysis.*

These calculations suggest that a sampling frequency of 100 kS/s should provide sufficient temporal resolution for distinguishing ten radial zones. However, the calculated propagation distance per sample does not directly represent the final localization accuracy.

Additional uncertainty will be introduced by the sensor positions, actual propagation velocity, analog preprocessing delays, ADC timing differences, signal noise, and the method used to identify the arrival of the wave at each sensor.

For this reason, I want the analog preprocessing channels to have reasonably consistent propagation delays, and the primary ADC inputs should be sampled as close to simultaneously as possible.

For analog preprocessing verification, I want to measure the idle output voltage, maximum and minimum output voltages during sensor excitation, and relative propagation delay between channels. The relative propagation delay can be evaluated by applying a common input signal to multiple preprocessing channels and comparing their outputs.

The actual localization accuracy will need to be established through physical testing once the complete system is assembled.


### October 5–6, 2026 — Component Selection and Procurement

**Objectives:** Finalize component ordering information and purchase the components required for PCB assembly and breadboard testing.

With the first PCB revision submitted for fabrication, I spent time finalizing the component selections and preparing our component orders. Most of the components had already been selected during schematic development, so this primarily involved identifying the exact manufacturer ordering part numbers and reviewing component availability.

One thing I spent some time investigating was the difference between the TLV9001QDCKRQ1 and TLV9001TIDCKR. The automotive-qualified version of the TLV9001 has a separate datasheet, although many of its electrical specifications appear nearly identical to those of the standard device.

- [TLV9001 Datasheet](https://www.ti.com/lit/ds/symlink/tlv9001.pdf)
- [TLV9001-Q1 Datasheet](https://www.ti.com/lit/ds/symlink/tlv9001-q1.pdf)

I wanted to make sure that differences in qualification, package specifications, lead finish, or electrical characteristics would not affect compatibility with our existing design. Since the PCB has already been submitted, maintaining compatibility with the selected footprints is particularly important.

After comparing the two datasheets, I determined that either device would be sufficient for our application. I ultimately selected the TLV9001QDCKRQ1 because it was less expensive through Digi-Key at the time of ordering. The automotive qualification is not a requirement for our design, but there is no reason to purchase the more expensive standard version given their compatibility with our application.

I performed similar checks when selecting the remaining components, including verifying package dimensions, voltage ratings, tolerances, and ordering quantities. We did not encounter any major component availability issues beyond the MCU selection that we had already resolved on September 28.

I handled most of the circuit component selection and ordering, while Tim handled purchasing the STM32G473CET3 devices.

### October 8, 2026 — Analog Preprocessing Review and Revision 1.1

**Objectives:** Begin revising the schematic for Revision 1.1, expand the number of piezoelectric input channels, review the analog preprocessing topology, and check connector footprints.

I began working on the next revision of the schematic today. One of the main changes I wanted to implement was expanding the analog preprocessing circuitry to support six piezoelectric sensors.

While reviewing the existing circuitry and attempting to better understand the function of each component, particularly the additional 1 kΩ resistor in the input network, I noticed a more significant issue with the placement of the BAT54S Schottky clamp relative to the AC coupling capacitor and DC bias network.

The purpose of the AC coupling capacitor and 1.65 V bias network is to shift the piezoelectric signal into the operating range of the analog circuitry and the MCU's ADC inputs. The protection diodes should then limit the excursions of this biased signal relative to ground and the 3.3 V analog supply.

In the Revision 1 schematic, however, the protection circuitry is positioned before the AC coupling and bias network. This means that the piezoelectric signal is being clamped before its DC operating point is shifted.

Since the clamp is located before the AC coupling capacitor, it does not directly limit the voltage at the operational amplifier input after biasing. The negative portion of the original piezoelectric waveform may also be clipped before the signal is biased.

This is particularly undesirable because the shape and timing of the piezoelectric waveform are important for our localization algorithm.

<!-- TODO: Insert Revision 1 analog preprocessing schematic highlighting the incorrect clamp placement. -->

*Figure 5. Original Revision 1 analog preprocessing topology, with the protection circuitry preceding the AC coupling and bias network.*

I revised the circuitry so that the protection diodes limit the signal after AC coupling and DC biasing. This should allow the bipolar piezoelectric signal to be centered around 1.65 V before its voltage excursions are limited.

<!-- TODO: Insert corrected Revision 1.1 analog preprocessing schematic. -->

*Figure 6. Revised analog preprocessing topology with the protection circuitry following the AC coupling and bias network.*

Since the first PCB revision has already been submitted for fabrication, this correction will need to be incorporated into Revision 1.1. I would still like to make the original boards usable for preliminary firmware development and electrical testing if the circuitry can be modified after fabrication.

I also expanded the analog preprocessing circuitry to accommodate six piezoelectric inputs. The additional channels will provide more flexibility when evaluating different sensor arrangements and localization methods.

#### Connector Footprint Review

I also identified a potential issue with the footprints used for the piezoelectric sensor connectors.

The PCB currently uses generic 1 × 2 through-hole connector footprints with a pin spacing of 2.54 mm, while the intended JST-XH connectors have a nominal pin spacing of 2.50 mm.

The difference in pin spacing is

$$
\Delta p=2.54-2.50=0.04\text{ mm}
\tag{11}
$$

Since these are only two-pin connectors, I do not expect this small difference to prevent assembly. A connector with a larger number of pins would be more problematic because the difference in spacing would accumulate across the length of the connector.

My larger concern is the difference in the physical dimensions of the connector housing and the corresponding footprint courtyard. The JST-XH connector occupies more space than the generic header footprint, so there is a possibility of interference with nearby components or excessive overhang beyond the edge of the PCB.

One of the capacitors in the revised PCB layout is positioned relatively close to a connector, which makes it particularly important to check the actual connector dimensions.

I updated the PCB footprints to use the correct JST-XH dimensions and reviewed the surrounding component placement.

<!-- TODO: Insert comparison of generic 2.54 mm header and JST-XH footprints. -->

*Figure 7. Comparison of the original generic connector footprint and the corrected JST-XH footprint.*

If the existing Revision 1.1 boards have mechanical clearance issues during assembly, we can submit the corrected PCB during a later fabrication round.

However, I would prefer to avoid ordering another PCB solely for this change if the connectors can be installed correctly on the existing boards.

### October 9, 2026 — Breadboard Power Supply Construction and Testing

**Objectives:** Construct and test the power supply subsystem using the selected PCB components in preparation for the breadboard demonstration.

Now that we have received the circuit components, I began constructing the power supply subsystem on a breadboard.

I initially looked through the components available in student self-service to determine whether we could construct the breadboard entirely using through-hole components. However, the available voltage regulators, operational amplifiers, and ferrite beads were not suitable substitutes for the components selected for our PCB.

Rather than changing the design for the breadboard demonstration, I decided to use the actual surface-mount components wherever possible. This required soldering several components onto breakout boards so they could be connected to the breadboard.

The components I prepared included:

- LD1117S33 voltage regulator.
- TLV9001QDCKRQ1 operational amplifier.
- TLV9064 quad operational amplifier.
- MI0805K601R-10 ferrite bead.

Finding suitable breakout boards was somewhat difficult because of the different package sizes and pin arrangements. I initially soldered the LD1117 onto a piece of perfboard before later finding breakout boards intended for SOT-223 components.

I was also able to adapt an available breakout board for the ferrite bead. Although this is not representative of how the ferrite bead will be implemented on the final PCB, it allowed me to include the selected component in the breadboard version of the analog supply filtering circuit.

The resistors, tantalum capacitors, and ceramic capacitors available through student self-service were sufficient for the breadboard, so I used those where appropriate.

<!-- TODO: Insert photographs of the surface-mount components soldered onto breakout boards, if available. -->

*Figure 8. Surface-mount components adapted for breadboard testing using breakout boards and perfboard.*

I assembled the power supply circuitry, including the 3.3 V regulator, ferrite bead filtering network, and buffered 1.65 V reference. This allowed me to evaluate the basic power supply architecture independently before connecting it to the rest of the system.

<!-- TODO: Insert photograph of the completed breadboard power supply. -->

*Figure 9. Breadboard implementation of the power supply and analog voltage reference circuitry.*

I measured the supply voltages using an oscilloscope and observed approximately 40 mV of ripple on the 3.3 V supply and 1.65 V reference. I did not save the oscilloscope waveforms during this preliminary testing.

Considering the use of a solderless breadboard, breakout boards, jumper wires, and the absence of a continuous ground plane, I think this is sufficient for demonstrating the intended power supply architecture.

I expect the PCB implementation to provide better control over grounding, decoupling, and current return paths. However, the noise performance will need to be evaluated again once the PCB is assembled.

The next step is to integrate this circuitry with the analog preprocessing prototype and STM32 development board so that we can demonstrate the complete signal acquisition path.

### October 11, 2026 — Breadboard Integration and Preliminary Mechanical Prototype

**Objectives:** Integrate the breadboard power supply with the analog preprocessing circuitry and MCU development board, and prepare a preliminary mechanical prototype for the breadboard demonstration.

We met to integrate the power supply circuitry I constructed with Tim's analog preprocessing circuitry and STM32 development board.

The objective was to demonstrate that the individual subsystems could operate together rather than simply demonstrate each circuit independently. We connected the analog preprocessing circuitry to the regulated supply and buffered 1.65 V reference and connected the conditioned piezoelectric signals to the STM32 development board.

We were able to get the signal acquisition working with the combined circuitry. This gives us a functional preliminary implementation of the signal acquisition path and should be sufficient for demonstrating the electrical architecture during the upcoming breadboard demonstration.

<!-- TODO: Insert photograph of the integrated breadboard and STM32 development board. -->

*Figure 10. Integrated breadboard prototype containing the power supply, analog preprocessing circuitry, and STM32 development board.*

I also began printing Tim's preliminary mechanical sensor mounting design so that we could demonstrate some of the physical integration with the drum.

The mounting structure consists of four printed sections. I worked through the print orientation and support requirements for one of the sections, particularly around the recessed features in the design. I wanted to avoid excessive support material in areas where it would be difficult to remove after printing.

At this stage, the mechanical structure is primarily intended to demonstrate the proposed mounting arrangement. The final mechanical design will likely require further changes once we have more experience with sensor placement and the physical dimensions of the drum.

<!-- TODO: Insert photograph of the preliminary printed mounting section. -->

*Figure 11. Preliminary 3D-printed sensor mounting structure prepared for the breadboard demonstration.*


### October 14–15, 2026 — Revision 1.1 PCB Development and Review

**Objectives:** Implement the remaining Revision 1.1 hardware changes, investigate an alternative voltage regulator package, and review the updated PCB layout.

I continued working on Revision 1.1 of the PCB. In addition to the corrected analog preprocessing circuitry and additional piezoelectric input channels, I wanted to include an alternative voltage regulator footprint.

While reviewing the [LD1117 datasheet](https://www.st.com/resource/en/datasheet/ld1117.pdf), I noticed that the SO-8 package has a lower specified junction-to-ambient thermal resistance than the SOT-223 package under the manufacturer's specified mounting conditions.

Since we have not yet measured the actual power consumption or thermal performance of Revision 1, I decided to include the alternative regulator and its associated passive components on Revision 1.1. These components will be marked DNP until testing determines whether the alternative regulator is necessary.

<!-- TODO: Insert schematic and PCB layout of the alternative regulator circuitry. -->

*Figure 12. Alternative SO-8 voltage regulator circuitry included in Revision 1.1.*

I completed the schematic and layout work associated with the additional regulator. Due to other time commitments, Tim completed most of the remaining Revision 1.1 PCB layout modifications.

I subsequently reviewed his layout, particularly the analog supply connections and decoupling capacitor placement.

In Revision 1, I had routed the connections to `VDDA` and `VREF+` separately, although their connections to the supply were only approximately 5–6 mm apart. In the revised layout, the decoupling capacitors are grouped together on the supply rail, and the two MCU pins are connected directly together.

I spent some time reviewing whether this arrangement would be sufficient. My main concern is maintaining a stable ADC reference voltage and minimizing the influence of transient currents drawn by the analog circuitry. Since both pins are supplied from the same nominal voltage, the direct connection is not necessarily an issue, but the placement of the decoupling capacitors and the associated current return paths are still important.

I also reviewed the via arrangements between the analog preprocessing channels. I would prefer to maintain similar routing arrangements between channels where practical, although the small differences in trace lengths and via counts are unlikely to introduce significant propagation delays relative to our sampling period.

There were also some inconsistencies in the test point labeling. Some of the component reference designators had been changed to identify the associated signals rather than using the component value or a separate descriptive label. I reviewed the labeling because I prefer to maintain consistent component reference designators and identify signals using descriptive labels.

By the time I was able to complete my review, the Revision 1.1 PCB had already been submitted to our TA for fabrication. Any further changes will need to be incorporated into a subsequent fabrication order if they are determined to be necessary.

### October 20, 2026 — Revision 1 PCB Assembly, Rework, and Initial Testing

**Objectives:** Assemble the first fabricated PCB, correct the previously identified analog preprocessing error, and verify basic electrical operation.

Today we assembled the first revision of our PCB.

We used a solder paste stencil to apply solder paste to the surface-mount component pads, placed the components, and used the reflow oven to solder them. The through-hole connectors were soldered by hand after reflow.

There were some solder bridges between the STM32 pins following assembly. I used the hot air rework station and a fine-tip soldering iron to remove the bridges and inspect the affected connections.

<!-- TODO: Insert photograph of the assembled Revision 1 PCB before circuit rework. -->

*Figure 13. Assembled Revision 1 PCB prior to analog preprocessing modifications.*

#### Analog Preprocessing Rework

Later in the evening, I returned to the laboratory to correct the analog preprocessing issue identified on October 8.

Since the Revision 1 PCB was fabricated with the incorrect ordering of the protection diodes and AC coupling network, I needed to modify the existing copper connections to implement the corrected schematic.

I identified the traces that needed to be disconnected and the points where new electrical connections could be made. I cut approximately 16 traces across the PCB and soldered flying wires between the appropriate component pads to reroute the circuitry.

The objective was to reproduce the corrected analog preprocessing topology without requiring us to wait for Revision 1.1. This was particularly important because the incorrect protection topology could allow the operational amplifier inputs to experience voltages outside their intended operating range.

<!-- TODO: Insert annotated Revision 1 PCB layout identifying trace cuts and jumper connections. -->

*Figure 14. PCB modifications required to implement the corrected analog preprocessing topology.*

<!-- TODO: Insert photograph of the physically reworked PCB. -->

*Figure 15. Revision 1 PCB following trace cutting and flying-wire modifications.*

The modifications were relatively straightforward because the affected components and traces were accessible on the PCB.

I performed continuity checks to verify the modified connections and ensure that the intended copper connections had been disconnected.

#### Initial Power-Up and USB Protection Failure

During initial power-up and USB communication testing, we encountered an issue with the Würth 82400102 TVS/ESD protection array.

Initially, the STM32 was not enumerating when connected to a computer. The protection component subsequently began smoking, indicating a component failure. Previous damage and incorrect orientation are both possible explanations.

One difficulty with this component is identifying its orientation after it has been removed from its original packaging. The manufacturer's packaging information identifies the component orientation relative to the quadrants of the carrier tape, but this is less useful when working with a loose component.

We had also encountered some discrepancies between the components requested through the TA order form and the components we actually received. As a result, we had obtained one of the protection components from a previous soldering assignment. It is possible that this component had already been damaged during its previous assembly or removal.

We replaced the protection component, after which the board operated correctly and USB communication was established.

The exact cause of the original component failure was not conclusively determined. However, this demonstrates the importance of verifying component orientation and avoiding previously reworked components when their condition cannot be established.

#### Power Supply and MCU Verification

I performed continuity checks and measured the power supply voltages to verify that the board was operating correctly.

We also tested the STM32 by placing it into its USB DFU bootloader mode. The device successfully enumerated on the computer, demonstrating that the MCU was receiving power and that the USB interface was functioning.

Using a USB power meter, we measured an approximate input current of 40 mA before loading the application firmware.

At a nominal USB supply voltage of 5 V, this corresponds to an approximate input power of

$$
P_{\text{IN}}=V_{\text{BUS}}I_{\text{IN}}
\tag{12}
$$

$$
P_{\text{IN}}=(5)(0.040)=0.20\text{ W}
\tag{13}
$$

This is considerably below our preliminary system current estimate of 200 mA. However, the measurement does not represent the operating current with continuous ADC acquisition, signal processing, and USB MIDI communication enabled.

#### Analog Preprocessing Verification

After correcting the analog preprocessing circuitry, we used a function generator to apply a known waveform to the analog inputs and monitored the conditioned outputs using an oscilloscope.

The purpose of this test was to verify that the modified circuitry was functioning and that the conditioned signals could be supplied to the MCU's ADC inputs.

<!-- TODO: Insert test setup diagram showing the function generator, analog preprocessing circuitry, and oscilloscope connections. -->

*Figure 16. Preliminary test setup used to verify the reworked analog preprocessing circuitry.*

The modified circuitry operated successfully. This allows us to continue developing and testing the firmware using Revision 1 while waiting for the corrected Revision 1.1 boards.

I did not retain oscilloscope captures or detailed quantitative measurements from this preliminary verification. More thorough electrical verification will be performed once the hardware and firmware are further developed.

### October 23–24, 2026 — Adjustable Piezoelectric Sensor Mounting Concept

**Objectives:** Investigate alternative mechanical mounting arrangements that provide greater flexibility in piezoelectric sensor positioning and integration with the drum.

With the initial PCB assembled and functioning, I began spending more time considering the mechanical design.

One of the limitations of a fixed sensor mounting arrangement is that we have not yet established the optimal radial positions of the piezoelectric sensors. I would like to be able to adjust their positions without having to fabricate an entirely new mounting structure each time.

I began considering a mounting arrangement that would allow individual piezoelectric sensors to be positioned at different radial distances from the center of the drumhead.

The original sensor mounting concept uses foam layers and printed recesses to support the piezoelectric diaphragms against the mesh. I would like to retain the ability to control the mechanical coupling between the piezoelectric sensor and drumhead while providing more flexibility in sensor placement.

Some of the considerations for the adjustable mounting arrangement include:

- Providing repeatable radial positioning of the sensors.
- Preventing unintended movement during repeated strikes.
- Maintaining consistent contact between the sensor and drumhead.
- Allowing sensors to be removed or repositioned without replacing the entire mounting structure.
- Accommodating additional sensors if we decide to use all six analog preprocessing channels.

I considered separating the sensor mounting cups from the main supporting structure. This would allow the sensor holders to be repositioned independently and potentially make it easier to modify individual parts without reprinting the entire structure.

I also began considering whether a central sensor could be supported independently of the peripheral sensors.

I created a preliminary model in Fusion to investigate the dimensions and tolerances between some of the proposed mechanical features. This was primarily intended to evaluate the feasibility of the mounting concept rather than establish a finalized mechanical design.

<!-- TODO: Insert preliminary Fusion model or conceptual sketch of the adjustable sensor mounting arrangement. -->

*Figure 17. Preliminary adjustable piezoelectric sensor mounting concept.*

There are still several unresolved questions regarding how the sensors should be coupled to the mesh and how much adjustment is actually necessary. I would prefer to resolve these questions through physical sensor testing before committing to a complete mechanical structure.


### October 28, 2026 — Revision 2 Design Objectives and System Architecture

**Objectives:** Identify meaningful improvements to the existing drum design, establish the scope of Revision 2, and begin developing an expanded hardware architecture.

During our TA meeting yesterday, our TA recommended that we consider increasing the complexity of our project. This was apparently a recommendation being made to multiple teams, rather than a specific issue with our existing implementation.

Over the past two days, we have discussed several potential ways of expanding the design. My main concern is that I want the additional complexity to provide a meaningful benefit to the project without requiring us to substantially redesign the firmware that has already been developed.

Some of the ideas we considered included:

- Implementing separate external ADCs rather than relying on the STM32's internal ADCs.
- Adding additional analog circuitry to better characterize the piezoelectric signals.
- Expanding the existing design to support standalone operation.

Although external ADCs and additional analog circuitry could potentially improve certain aspects of the system, these changes would also require modifications to the existing signal acquisition architecture. I do not think we have established a sufficient reason to make those changes, especially given the amount of firmware development that has already taken place.

One of the things I have wanted to incorporate since the beginning of the semester is the ability to operate the drum independently of a computer. I think this is the most meaningful way to expand the project because it provides additional functionality to the user while allowing us to retain the existing localization architecture.

My teammates are not particularly interested in expanding the hardware at this stage, but they are comfortable with me pursuing the additional design independently.

#### Standalone Operation

The existing USB MIDI implementation requires a host computer to generate audio. I would like Revision 2 to retain this functionality while also providing the option to generate audio directly on the device.

To accomplish this, I will need to incorporate several additional subsystems:

| Subsystem | Purpose |
| --- | --- |
| Battery and charging circuitry | Allow operation without an external power source. |
| Power management | Support battery operation, charging, and the increased system power requirements. |
| Audio output circuitry | Generate audio through headphones or a speaker. |
| External flash memory | Store audio samples without consuming the MCU's limited internal flash. |
| Display | Provide information about the current operating mode and device settings. |
| Rotary encoder | Allow the user to adjust volume and other settings without a host computer. |

The display and rotary encoder are initially intended to provide a means of controlling the audio output level. However, having both components available would also allow us to implement additional configuration options in the future.

<!-- TODO: Insert preliminary Revision 2 system block diagram. -->

*Figure 18. Proposed Revision 2 system architecture incorporating standalone audio, battery power, external memory, and user interface peripherals.*

I want to retain the existing analog preprocessing topology and ADC architecture as much as possible. This should allow the localization firmware to continue being developed without requiring substantial changes to the underlying signal acquisition process.

I also intend to retain the STM32G473CET3. Although a 64-pin device would provide more flexibility when assigning the additional peripherals, we already have the 48-pin devices available. Purchasing another MCU variant would increase the cost of the project, and I would prefer to determine whether the existing device can accommodate the additional functionality first.

I began working on the expanded schematic at approximately 7 PM. The final course PCB fabrication submission is tomorrow, so I am currently attempting to complete the design before that deadline.

### October 29, 2026 — Preliminary Component Selection and Fabrication Feasibility

**Objectives:** Identify components for the additional subsystems, evaluate the feasibility of the expanded design, and establish a separate development path for Revision 2.

I continued working on the Revision 2 schematic throughout the night.

One of the first issues I encountered was that the original power supply architecture is not sufficient for the expanded system. The original design only needs to supply the MCU and analog preprocessing circuitry, whereas Revision 2 will also need to support battery charging and audio generation.

I will need a means of determining how much current is available from the USB-C source before configuring the battery charging current. I do not want the device to assume that every connected USB source is capable of supplying the same amount of current.

I began investigating the TUSB320 for USB-C configuration channel monitoring and the BQ25601 for battery charging and system power management.

I also began investigating components for the audio output circuitry, including an external DAC, headphone amplification, and a Class-D speaker amplifier.

The additional components introduce a substantial amount of schematic development beyond simply connecting the new peripherals to the MCU. Each component requires its own supporting circuitry, power supply considerations, control signals, and review of the manufacturer's recommended implementation.

At approximately 3–4 AM, I still had a substantial amount of schematic work remaining. I do not think it is realistic to complete the schematic, verify the component selections, assign all MCU pins, and produce a properly reviewed PCB layout before today's fabrication deadline.

Rather than rush the design and potentially introduce significant hardware issues, I decided to stop attempting to meet the course fabrication deadline. I am considering paying for the PCB fabrication independently so that I can continue developing the design.

#### Revision Management

I also updated the Git repository to include the previously completed local changes to Revision 1.1, including the corrected connector footprints.

These changes were developed earlier in October but had not yet been committed to the repository.

I want to maintain separate development paths for Revision 1.1 and the experimental Revision 2 hardware. Revision 1.1 should remain available as the functional implementation of our original project, regardless of whether I am able to complete and integrate Revision 2 before the end of the semester.

This also allows the existing firmware development to continue without being dependent on the completion of the experimental PCB.

### October 29–30, 2026 — Battery Charging and Power Architecture

**Objectives:** Investigate battery charging, USB-C current detection, and voltage regulation for standalone operation.

#### USB-C Current Detection

The original PCB uses passive pull-down resistors on the USB-C configuration channel pins. This is sufficient for establishing the device as a sink, but it does not provide the MCU with information about the current advertised by the connected source.

With the addition of a rechargeable battery, I would like to take advantage of higher available USB-C currents when supported by the source.

I selected the TUSB320 as a means of monitoring the USB-C connection and determining the advertised current capability.

- [TUSB320 Datasheet](https://www.ti.com/lit/ds/symlink/tusb320.pdf)

This should allow the MCU to distinguish between default USB current advertisement, 1.5 A advertisement, and 3 A advertisement, and configure the battery charger accordingly.

The TUSB320 does not implement USB Power Delivery negotiation, but I do not think USB-PD is necessary for this design because the system can operate using a nominal 5 V USB supply.

#### Battery Charging and Power-Path Management

I selected the BQ25601 as the battery charging and power-path management IC.

- [BQ25601 Datasheet](https://www.ti.com/lit/ds/symlink/bq25601.pdf)

There are several features of this device that are particularly useful for our application:

- Support for single-cell lithium-ion battery charging.
- Narrow-voltage DC (NVDC) power-path management.
- Configurable input-current and battery-charging-current limits.
- I2C communication for configuration and monitoring.
- The ability to supply the system while simultaneously charging the battery when sufficient input power is available.

The power-path management is particularly important because I would like the drum to remain usable while connected to USB, regardless of whether the battery is currently charging.

I also want the MCU to be able to configure the charging current based on the available USB input current and the operating requirements of the system.

<!-- TODO: Insert BQ25601 functional block diagram or preliminary charging schematic. -->

*Figure 19. Proposed battery charging and system power-path architecture using the BQ25601.*

One assumption I initially made was that the BQ25601 could also provide a regulated system output suitable for directly supplying the remainder of the circuitry. After reviewing its operation in more detail, I realized that the system output is not a fixed regulated 3.3 V rail.

The BQ25601 manages the relationship between the USB input, battery, and system supply, but a separate voltage regulation stage will still be necessary.

The system output from the BQ25601 will require an additional voltage regulation stage before it can supply the MCU and analog preprocessing circuitry. I am leaving the exact implementation of this regulation stage open until I have a better understanding of the remaining subsystem power requirements.

### November 1–3, 2026 — Audio Output and Clock Architecture

**Objectives:** Develop the standalone audio output architecture, select the necessary audio components, and determine the clock requirements for digital audio generation.

#### Audio Output Architecture

I want the drum to support both headphone and speaker output when operating independently of a host computer.

Headphone output is particularly useful because one of the advantages of an electronic drum is the ability to practice without producing a substantial amount of acoustic noise. However, having a speaker available would also allow the drum to operate without requiring the user to connect any additional equipment.

I selected the PCM5100A as the external stereo audio DAC and the MAX98357A as the digital-input Class-D speaker amplifier. I also began incorporating a MAX97220-series headphone amplifier into the design.

- [PCM5100A Datasheet](https://www.ti.com/lit/ds/symlink/pcm5100a.pdf)
- [MAX98357A Datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX98357A-MAX98357B.pdf)
- [MAX97220 Datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX97220A-MAX97220E.pdf)

The PCM5100A will convert the digital audio stream into an analog signal for the headphone amplifier. The MAX98357A can receive the digital audio stream directly and drive the speaker without requiring a separate analog DAC.

Both audio output paths should be able to receive the same digital audio stream from the STM32's SAI peripheral.

<!-- TODO: Insert preliminary digital audio subsystem block diagram. -->

*Figure 20. Proposed digital audio architecture using a shared serial audio interface for the headphone and speaker output paths.*

This arrangement avoids the need to dedicate separate serial audio peripherals to the two output paths. This is particularly important given the limited number of available pins on the 48-pin STM32.

I still need to determine how the individual audio output paths will be enabled and disabled, particularly when headphones are connected or when the device is operating exclusively as a USB MIDI controller.

#### Audio Clock Requirements

The original PCB uses the STM32's internal oscillators. However, the addition of digital audio introduces additional clock frequency requirements.

I want to operate the audio circuitry at a sample rate of 48 kHz using a stereo serial audio interface with two 32-bit channel slots per frame.

The required bit clock frequency is

$$
f_{\text{BCLK}}=f_sN_{\text{CH}}N_{\text{BITS}}
\tag{14}
$$

where:

- $f_s$ is the audio sampling frequency.
- $N_{\text{CH}}$ is the number of audio channels.
- $N_{\text{BITS}}$ is the number of bit-clock periods allocated to each channel slot.

For the intended configuration,

$$
f_{\text{BCLK}}=(48,000)(2)(32)
=3.072\text{ MHz}
\tag{15}
$$

I began investigating the use of a 12.288 MHz external oscillator because this frequency is an integer multiple of the desired audio sampling frequency.

$$
\frac{12.288\text{ MHz}}{48\text{ kHz}}=256
\tag{16}
$$

The required bit clock can therefore be obtained from the oscillator frequency using an effective division ratio of four.

$$
f_{\text{BCLK}}=
\frac{12.288\text{ MHz}}{4}
=3.072\text{ MHz}
\tag{17}
$$

The corresponding stereo frame clock is

$$
f_{\text{LRCLK}}=
\frac{3.072\text{ MHz}}{64}
=48\text{ kHz}
\tag{18}
$$

This provides a convenient reference frequency for generating the desired audio clocks without introducing fractional frequency errors through the clock division ratios.

I will still need to determine the appropriate STM32 clock-tree configuration. In addition to the audio clocks, the MCU needs a sufficiently high system clock for signal processing and a valid 48 MHz clock for USB communication.

<!-- TODO: Insert STM32CubeMX clock configuration or preliminary clock-tree diagram. -->

*Figure 21. Proposed clock architecture for generating the system, USB, and digital audio clocks.*

The primary reason for introducing the external oscillator is to support the digital audio circuitry. I would like to retain the existing ADC acquisition and localization architecture while adding the clocking requirements associated with standalone audio.


### November 4–5, 2026 — Voltage Regulation and Power Distribution

**Objectives:** Finalize the system voltage regulation architecture, evaluate switching regulator options, and determine how to maintain the electrical performance of the existing analog circuitry.

With most of the additional peripheral circuitry established, I began spending more time on the voltage regulation architecture.

I had initially considered using a buck-boost converter to generate the 3.3 V supply directly. This would minimize the number of power management components and avoid the additional power dissipation associated with linear regulators.

However, one of my concerns with this approach is that the switching regulator would directly supply both the digital and analog circuitry. The additional peripherals also introduce more potential sources of transient current consumption than were present in Revision 1.1.

Given the remaining time available for fabrication, assembly, and testing, I would prefer to implement a more conservative power architecture. I do not expect to have enough time to fabricate another revision of this PCB if there are significant electrical issues.

#### Switching Regulator Selection

I investigated several buck-boost converters, including the TPS631000 and TPS63802.

- [TPS631000 Datasheet](https://www.ti.com/lit/ds/symlink/tps631000.pdf)
- [TPS63802 Datasheet](https://www.ti.com/lit/ds/symlink/tps63802.pdf)

I initially considered generating 3.3 V directly from the buck-boost converter and using either a ferrite bead or an LC filter to isolate the analog circuitry.

One difficulty with designing an LC filter is determining the appropriate attenuation characteristics relative to the switching regulator's noise spectrum. Although I can calculate the nominal resonant frequency of an ideal LC filter using

$$
f_0=\frac{1}{2\pi\sqrt{LC}}
\tag{19}
$$

this alone does not establish the actual attenuation, damping, or interaction with the switching regulator and downstream loads.

I was unable to find enough information about the TPS631000's operating frequencies and control behavior to confidently design an additional filter around it within the available development time.

I therefore began considering using a linear regulator with relatively high power supply rejection following the buck-boost converter.

Initially, I considered using one linear regulator to supply the main 3.3 V rail and retaining a ferrite bead to isolate the analog supply. However, the digital supply now includes additional peripherals that could introduce transient loading. I decided that using separate linear regulators for the digital and analog supplies would provide a more conservative implementation.

#### Intermediate Voltage Rail

To provide sufficient voltage overhead for the linear regulators, I changed the intended buck-boost output voltage from 3.3 V to 3.6 V.

The nominal voltage available across each linear regulator is therefore

$$
V_{\text{HEADROOM}}=3.6-3.3
=0.3\text{ V}
\tag{20}
$$

The selected regulators must maintain regulation at the expected load currents with this relatively small input-to-output voltage difference. The actual available headroom will also depend on the buck-boost output tolerance, transient response, and PCB voltage drops.

I selected separate TPL9208AD regulators for the digital and analog 3.3 V supplies.

The resulting architecture allows the switching regulator to provide the intermediate supply while the downstream linear regulators provide additional isolation between the individual loads.

The analog preprocessing circuitry will retain its existing 1.65 V reference architecture.

<!-- TODO: Insert Revision 2 power distribution block diagram showing the BQ25601, buck-boost converter, and downstream voltage regulators. -->

*Figure 22. Revised power distribution architecture using a 3.6 V intermediate supply and separate regulated 3.3 V supplies.*

The disadvantage of this architecture is the additional power dissipated by the linear regulators. However, the relatively small voltage difference between the input and output should limit this additional dissipation.

For example, at a hypothetical combined regulated load of 500 mA, the total linear regulator dissipation would be approximately

$$
P_D=(V_{\text{IN}}-V_{\text{OUT}})I_{\text{OUT}}
\tag{21}
$$

$$
P_D=(3.6-3.3)(0.5)
=0.15\text{ W}
\tag{22}
$$

The additional power dissipation and component count are acceptable tradeoffs if they reduce the likelihood of encountering power supply noise issues during hardware integration.

### November 5–6, 2026 — Battery Current Requirements and Discharge Protection

**Objectives:** Evaluate worst-case battery loading, finalize the buck-boost converter selection, and establish a means of preventing excessive battery discharge.

The change to a 3.6 V intermediate supply required me to reconsider the current requirements of the entire power architecture.

The audio circuitry, particularly the speaker amplifier, introduces a substantially larger potential load than the original USB MIDI implementation.

I worked through the power requirements from the individual subsystems back toward the battery to determine whether the selected power management components and battery would be sufficient.

#### Worst-Case Battery Current

The input current required by the buck-boost converter increases as its input voltage decreases, assuming the output power remains constant.

The converter output power can be calculated using

$$
P_{\text{OUT}}=V_{\text{OUT}}I_{\text{OUT}}
\tag{23}
$$

Using a conservative maximum intermediate supply current of 2 A,

$$
P_{\text{OUT}}=(3.6)(2)
=7.2\text{ W}
\tag{24}
$$

Accounting for converter efficiency,

$$
P_{\text{IN}}=\frac{P_{\text{OUT}}}{\eta}
\tag{25}
$$

The corresponding input current is

$$
I_{\text{IN}}=
\frac{V_{\text{OUT}}I_{\text{OUT}}}
{\eta V_{\text{IN}}}
\tag{26}
$$

Using a conservative efficiency estimate of 80% and a battery voltage of 2.7 V,

$$
I_{\text{IN}}=
\frac{(3.6)(2)}{(0.8)(2.7)}
=3.33\text{ A}
\tag{27}
$$

This exceeds the recommended discharge current of the battery I am considering.

These calculations represent a conservative maximum-load condition rather than the expected continuous operating current. The actual current consumption will depend heavily on the audio output level and the operating states of the individual peripherals.

However, I still need to account for these conditions when selecting the power management components and establishing the battery discharge limits.

I also revisited my understanding of the BQ25601 system output. I had initially made several assumptions about how the device regulates its system output when operating from USB and when operating exclusively from the battery.

The minimum system voltage regulation behavior with external input power available does not mean that the system output will remain at that voltage when operating exclusively from the battery. Under battery-only operation, the system voltage can decrease with the battery voltage.

This makes the low-battery operating condition particularly important when selecting the downstream buck-boost converter.

#### Final Buck-Boost Converter Selection

After reviewing the output current capabilities of the available converters under low-input-voltage conditions, I selected the TPS63802 for the 3.6 V intermediate supply.

The output current capability of a buck-boost converter cannot be treated as a single constant value across its entire operating voltage range. The available output current depends on the input voltage, output voltage, efficiency, and internal current limits.

I therefore need to consider the converter's operating characteristics near the lowest intended battery voltage rather than only its nominal current rating.

<!-- TODO: Insert relevant TPS63802 output current characteristic and final buck-boost schematic. -->

*Figure 23. TPS63802 buck-boost converter implementation and relevant low-input-voltage operating characteristics.*

#### Battery Discharge Protection

Another issue I identified is that the BQ25601's battery undervoltage protection threshold is lower than the voltage at which I would prefer to stop operating the selected battery.

Relying exclusively on the charger's internal protection would therefore allow the battery to discharge farther than intended during normal operation.

I decided to add a dedicated battery fuel gauge.

Since the MCU already communicates with the BQ25601 and USB-C controller using I2C, adding another I2C peripheral does not require allocating another communication interface.

I selected the MAX17048.

- [MAX17048/MAX17049 Datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX17048-MAX17049.pdf)

The fuel gauge provides a means of monitoring battery voltage and estimating the remaining battery capacity. This information can eventually be displayed to the user.

More importantly for the electrical design, the MAX17048 includes a configurable alert output. I can configure the relevant low-battery alert through I2C and use the resulting hardware signal to disable the system power supply.

This should allow the normal battery discharge limit to be established independently of the BQ25601's internal undervoltage protection.

<!-- TODO: Insert MAX17048 schematic showing battery connections, I2C interface, and alert output. -->

*Figure 24. Battery monitoring circuitry using the MAX17048 fuel gauge.*

I would prefer to implement the actual low-battery shutdown through hardware rather than require the MCU to continuously monitor the battery and execute a shutdown sequence. This will also help reduce the number of additional MCU pins required for power management.

### November 6, 2026 — Hardware Power Management and Audio Control Logic

**Objectives:** Develop hardware control logic for battery charging, system shutdown, and audio output selection while maintaining the available MCU pin allocation.

One of the more difficult aspects of incorporating the additional peripherals is determining how to control their operating states with the limited number of available MCU pins.

I want the device to support several different operating conditions:

- Standalone operation using battery power.
- USB MIDI operation with standalone audio disabled.
- Battery charging while the main power switch is off.
- Automatic shutdown when the battery reaches its configured discharge limit.
- Recovery from a low-battery shutdown when USB power is connected.

Implementing all of these behaviors using independent MCU control signals would require more GPIO pins than I currently have available.

I therefore began developing hardware logic to implement several of these functions independently of the MCU.

#### System Power and Charging Control

The BQ25601 cannot directly communicate with the TUSB320 to determine the current advertised by the connected USB-C source.

Consequently, the MCU must be powered and operating whenever USB power is available so that it can read the USB-C controller and configure the battery charger appropriately.

I initially implemented diode-OR logic to allow either the physical power switch or the presence of USB VBUS to enable the system voltage regulator.

This means that turning off the physical power switch does not necessarily remove power from the MCU when USB is connected.

I also connected the physical power switch state to an MCU input. This allows the firmware to distinguish between normal operation and a charging-only operating condition.

When USB is connected and the physical power switch is off, the MCU should remain operational for power management purposes, but the audio circuitry and other unnecessary functions should be disabled.

The initial charger configuration must remain conservative until the MCU determines the available USB input current.

#### Low-Battery Shutdown Logic

Adding the MAX17048 introduces another condition that needs to be incorporated into the system regulator enable circuitry.

When operating exclusively from the battery, a low-battery alert should disable the TPS63802 and remove power from the downstream system.

However, connecting USB power must override this shutdown condition so that the MCU can restart, determine the available USB current, and enable battery charging.

Defining the following logical conditions:

- $U$: USB VBUS is present.
- $S$: The physical power switch is in the ON position.
- $B$: The battery is permitted to continue discharging.
- $E$: The system voltage regulator is enabled.

The intended regulator enable behavior can be represented by

$$
E=U+(S\cdot B)
\tag{28}
$$

where addition represents a logical OR operation and multiplication represents a logical AND operation.

| USB Present | Power Switch ON | Battery Discharge Permitted | Regulator Enabled |
| --- | --- | --- | --- |
| 0 | 0 | 0 | 0 |
| 0 | 0 | 1 | 0 |
| 0 | 1 | 0 | 0 |
| 0 | 1 | 1 | 1 |
| 1 | X | X | 1 |

I initially considered implementing this behavior using discrete transistor logic. However, the resulting circuitry was becoming unnecessarily complicated relative to the required logical function.

I decided to use dedicated logic circuitry instead.

<!-- TODO: Insert final system regulator enable schematic, including the battery alert, physical power switch, and USB presence signals. -->

*Figure 25. Hardware logic controlling the system regulator enable signal.*

This implementation allows the battery discharge threshold to be configured by the MCU through I2C while allowing the resulting shutdown to occur independently of firmware execution.

#### Audio Subsystem Shutdown

The audio subsystem presents a similar GPIO allocation problem.

Ideally, I would like the MCU to independently control the headphone output and speaker output. However, I do not have enough available GPIO pins to implement the desired control behavior without removing another peripheral or repurposing the SWD programming pins.

I would prefer to retain the SWD interface because it will be particularly useful during initial hardware bring-up and firmware debugging.

I therefore decided to use a single MCU-controlled audio shutdown signal in combination with a physical audio output selection switch.

The physical switch will determine which audio output path is permitted to operate, while the MCU will retain the ability to disable the entire audio subsystem.

This also prevents the unused audio output circuitry from continuously drawing unnecessary current from the battery.

I am considering implementing the physical selection using a sliding mechanical cover associated with the headphone connector. The position of the cover will actuate a switch that selects the appropriate audio output path.

The mechanical implementation still needs to be designed, but establishing the electrical interface now allows me to incorporate the necessary control circuitry into the PCB.

<!-- TODO: Insert audio output selection and shutdown logic schematic. -->

*Figure 26. Hardware audio output selection circuitry with a shared MCU-controlled shutdown signal.*

I also needed to account for the shutdown and mute timing requirements of the audio components. I incorporated diode logic, an RC timing network, and Schmitt-trigger buffering to provide the necessary control signal behavior.

This allows the audio components to be disabled through a combination of hardware selection and firmware control without requiring independent MCU GPIO signals for every device.

#### MCU Peripheral Allocation

I spent additional time reviewing the STM32 pin assignments to determine whether any existing peripheral connections could be eliminated.

One connection I determined was unnecessary is the MISO connection for the SPI display. The intended display operation only requires the MCU to transmit commands and image data, so I do not need to read data back from the display.

The external SPI flash still requires bidirectional communication, so its MISO connection must be retained.

I also considered repurposing the SWD pins to obtain additional GPIO. However, given the complexity of this revision and the limited time available for hardware debugging, I decided that retaining the programming and debugging interface is more important.

The hardware power management and audio control logic allow me to retain these pins while still supporting the intended peripheral functionality.

### November 6–8, 2026 — Revision 2 PCB Layout and Fabrication Preparation

**Objectives:** Complete the experimental PCB layout, establish an appropriate layer stackup, and prepare the design for independent fabrication.

With the major schematic decisions completed, I began finalizing the PCB layout for Revision 2.

The additional circuitry makes this board substantially more difficult to route than Revision 1.1. I still want to maintain the approximately 100 mm × 100 mm board size constraint because it provides a reasonably compact platform for mounting inside the drum.

I also want to place as many of the surface-mount components as possible on the top side of the PCB. This should simplify solder paste application, component placement, and reflow assembly.

#### PCB Layer Stackup

I determined that a two-layer PCB would not provide sufficient routing flexibility for the expanded design while maintaining the desired component placement and ground referencing.

I considered both four-layer and six-layer PCB configurations.

A six-layer PCB would provide additional routing flexibility and allow more signal layers to be positioned adjacent to continuous ground planes. However, I am concerned about the additional fabrication cost because I will likely be paying for these boards independently.

I ultimately selected a four-layer PCB with the following general layer assignments:

| Layer | Primary Function |
| --- | --- |
| F.Cu | Component placement and signal routing |
| In1.Cu | Ground reference plane |
| In2.Cu | Power distribution |
| B.Cu | Additional signal routing and ground copper |

<!-- TODO: Insert selected PCB layer stackup diagram. -->

*Figure 27. Four-layer PCB stackup selected for Revision 2.*

The primary advantage of this arrangement is that the top-side circuitry has an adjacent ground reference plane. This is particularly useful because most of the components and sensitive signal routing will be located on the top side.

One disadvantage is that signals routed on the bottom layer are adjacent to the internal power distribution layer rather than a dedicated ground plane.

I used ground copper pours on the bottom layer and ground stitching vias to provide additional return paths where possible. However, this does not completely eliminate the limitations associated with routing over a power distribution layer.

I would prefer to keep the more sensitive signals on the top layer where practical.

#### Component Placement and Routing

Much of the layout work involved finding suitable component positions while maintaining reasonable routing access to the MCU.

The power management circuitry now includes a switching battery charger, buck-boost converter, multiple linear regulators, and battery monitoring circuitry. The audio circuitry also introduces additional power distribution and grounding considerations.

I tried to keep the individual subsystems grouped together and place their associated passive components close to the relevant ICs.

The switching power circuitry requires particular attention to the placement of the inductors, input capacitors, output capacitors, and high-current connections.

I also want to retain the existing analog preprocessing topology and maintain appropriate separation between the analog circuitry and the new switching power and audio circuitry.

The four-layer stackup provides considerably more flexibility for distributing the power rails without requiring as many interruptions to the signal routing layers.

<!-- TODO: Insert completed Revision 2 PCB layout with individual copper layers visible. -->

*Figure 28. Completed four-layer Revision 2 PCB layout.*

#### Final Layout Review

I spent additional time reviewing component footprints, routing, silkscreen labeling, and the accessibility of the individual connectors and peripherals.

I added labels identifying the different voltage rails and peripheral connections to make the PCB easier to work with during assembly and debugging.

<!-- TODO: Insert front and rear Revision 2 PCB renderings. -->

*Figure 29. Final experimental Revision 2 PCB renderings.*

I have now completed the primary PCB design work and committed the experimental design to its own development branch.

The next step is to arrange fabrication, purchase the additional components, and begin developing the mechanical structures required to integrate the expanded hardware into the drum.

There is still a substantial amount of work required to bring up all of the new peripherals. However, retaining the existing analog preprocessing and localization architecture should allow the original project functionality to remain independent of the development of the additional standalone features.


### November 8, 2026 — Revision 2 Fabrication Order

**Objectives:** Submit the completed experimental PCB for fabrication and begin preparing for component procurement.

I completed the remaining PCB adjustments and placed the fabrication order at approximately 5:30 AM.

I decided to pay for fabrication independently because the design was not completed in time for the final course fabrication order.

The PCB has substantially more functionality than Revision 1.1, but I have tried to retain the existing analog preprocessing and signal acquisition architecture so that the original localization functionality can still be implemented without substantial changes to the existing firmware.

I still need to finalize the component purchasing list, including the exact ordering part numbers for several passive components and the connectors associated with the external peripherals.

### November 9, 2026 — Revision 1.1 PCB Assembly

**Objectives:** Assemble the corrected Revision 1.1 PCB to provide a functional hardware platform for continued project development.

Today I assembled the Revision 1.1 PCB.

This revision incorporates the analog preprocessing corrections that I previously implemented manually on Revision 1, eliminating the need for the trace cuts and flying-wire modifications.

The board also incorporates provisions for the additional piezoelectric input channels and the alternative voltage regulator package.

The availability of Revision 1.1 is particularly important now that I have submitted the experimental Revision 2 PCB for fabrication. We can continue developing and testing the original project functionality without being dependent on the successful integration of the additional Revision 2 peripherals.

<!-- TODO: Insert photograph of assembled Revision 1.1 PCB. -->

*Figure 30. Assembled Revision 1.1 PCB incorporating the corrected analog preprocessing circuitry.*

### November 11, 2026 — Battery Temperature Monitoring Design Correction

**Objectives:** Review and document the battery charging circuitry, investigate an error in the battery temperature monitoring circuit, and identify a correction that can be implemented on the fabricated PCB.

While cleaning up and documenting the Revision 2 schematic, I began reviewing the battery temperature monitoring functionality of the BQ25601 in more detail.

The BQ25601 supports temperature-dependent charging behavior based on a thermistor connected to its TS input. The device uses several temperature thresholds to determine whether charging should occur normally, be limited, or be disabled.

While reviewing the manufacturer's recommended thermistor circuitry, I realized that I had made an error in my implementation.

The thermistor resistor network is intended to be supplied from the BQ25601's REGN output. However, I connected the network to the regulated 3.3 V supply instead.

The internal temperature detection thresholds are referenced to REGN, which means that supplying the thermistor network from a different voltage changes the relationship between the thermistor resistance and the internal temperature thresholds.

<!-- TODO: Insert comparison of the BQ25601 recommended thermistor circuit and the implemented Revision 2 circuit. -->

*Figure 31. Comparison of the recommended REGN-referenced thermistor network and the incorrectly implemented 3.3 V-referenced network.*

#### Investigation of Possible Corrections

Since the PCB has already been ordered, I began investigating whether the problem could be corrected without fabricating another PCB.

I initially considered changing the resistor values in the existing thermistor network.

For a simplified thermistor voltage divider, the output voltage can be expressed as

$$
V_{\text{TS}}=
V_{\text{SUPPLY}}
\frac{R_{\text{NTC}}}
{R_{\text{PULLUP}}+R_{\text{NTC}}}
\tag{29}
$$

The thermistor resistance changes with temperature, producing a corresponding change in the divider output voltage.

However, changing the resistor values does not necessarily compensate for the incorrect supply voltage across the entire operating temperature range. I was unable to establish a resistor configuration that would reproduce all of the intended JEITA temperature thresholds using the existing 3.3 V supply.

I also considered developing a small daughterboard to independently monitor the battery thermistor and provide a means of disabling charging when the battery temperature is outside its acceptable range.

Another option was to purchase an existing thermistor monitoring module. However, I was unable to find sufficient documentation for the available modules to confidently determine their temperature thresholds, output behavior, and suitability for this application.

Neither option is particularly desirable because it would introduce additional hardware, wiring, and integration requirements.

#### Repurposing the Auxiliary MCU Pin

While considering these alternatives, I realized that I had intentionally left one MCU pin available for auxiliary functionality during the original PCB design.

This pin is connected to configurable resistor and capacitor footprints. I originally intended to use it as a DAC output that could be connected externally to the analog preprocessing inputs to evaluate the relative characteristics of the ADC channels.

The DAC would only be required during occasional testing, so I intentionally retained some flexibility in how this pin could be configured.

After reviewing the STM32 pin assignments again, I realized that this pin also supports an ADC2 input.

This provides another potential solution to the battery temperature monitoring problem without requiring an additional PCB or dedicated temperature monitoring IC.

I can configure the auxiliary circuitry as a thermistor voltage divider and use the STM32 to measure the battery temperature directly.

<!-- TODO: Insert auxiliary MCU pin schematic and proposed thermistor divider configuration. -->

*Figure 32. Configurable auxiliary MCU connection repurposed for battery thermistor measurements.*

The MCU already communicates with the BQ25601 over I2C, so it should be possible to implement temperature-dependent charging control through firmware.

#### ADC Timing Considerations

One concern with this approach is that ADC2 is already allocated to a piezoelectric sensor channel.

I have intentionally avoided multiplexing additional inputs onto the primary ADC channels where possible because the timing of the piezoelectric measurements is important to the localization algorithm.

However, battery temperature changes much more slowly than the piezoelectric signals. The thermistor does not need to be sampled at the same frequency as the localization inputs.

I reviewed the existing firmware in the Git repository to better understand how Tim is configuring the ADCs and allocating the acquisition timing.

At the intended piezoelectric sampling frequency of 100 kS/s, the available sampling interval is

$$
T_s=\frac{1}{100,000}
=10\ \mu\text{s}
\tag{30}
$$

The STM32 ADC conversion time is considerably shorter than this interval under the intended operating configuration.

Based on the existing firmware implementation and the ADC conversion timing, I believe there is sufficient time to periodically switch ADC2 to the thermistor input, perform a temperature measurement, and return to the piezoelectric input before the next required acquisition.

The exact implementation will need to account for the ADC sampling time, thermistor divider impedance, channel switching behavior, and the existing firmware acquisition sequence.

The thermistor measurement must not interfere with the timing of the primary piezoelectric measurements.

This appears to be the most practical correction because it makes use of the existing PCB resources and does not require additional MCU pins or a separate monitoring board.

The remaining work is to determine the appropriate thermistor divider component values, implement the temperature conversion and charging control logic, and verify that the BQ25601 can be configured appropriately for this method of temperature monitoring.

### November 9–15, 2026 — Revision 2 Component Procurement

**Objectives:** Finalize the component purchasing list, evaluate the cost of the expanded hardware, and select the remaining peripheral connectors.

Following the Revision 2 fabrication order, I spent much of this week preparing the component orders.

During schematic development, I tried to minimize individual component costs wherever possible. However, I had not yet calculated the total cost of the completed design.

I expect the integrated circuits, battery, display, and connectors to account for a substantial portion of the additional cost.

Much of the remaining component selection involves identifying exact ordering part numbers for the resistors and capacitors already specified in the schematic. I need to ensure that the selected components satisfy the required resistance or capacitance, tolerance, voltage rating, package dimensions, and power dissipation requirements.

I also need to select several components that will not be mounted directly to the PCB.

These include the external audio connectors, user interface components, and connectors associated with the mechanical peripheral assemblies.

The mechanical design has not yet been finalized, so the dimensions and mounting arrangements of these components will need to be considered when developing the external enclosures.

I want the peripheral assemblies to be removable from the drum and PCB without requiring permanent soldered connections between the individual mechanical assemblies.

The expanded design will exceed the original project component budget, so I need to be particularly careful about unnecessary component purchases and additional fabrication costs.

### November 16, 2026 — Mechanical Mounting Architecture

**Objectives:** Develop a mechanical mounting structure for the PCB and external peripherals without permanently modifying the existing drum.

Now that the PCB design is complete and the components have been ordered, I began developing the mechanical mounting structure in Fusion.

Tim has decided to continue using adhesive mounting for the piezoelectric sensors. Consequently, the mechanical structure no longer needs to support the adjustable piezoelectric mounting arrangement I had previously considered.

The primary purpose of my mechanical design is now to support the PCB inside the drum and provide mounting locations for the externally accessible peripherals.

#### Drum Attachment Method

One of my main design objectives is to avoid permanently modifying the drum.

I do not want to drill or cut additional holes into the drum shell, particularly because I do not have suitable equipment for accurately machining the curved surface.

Instead, I want to make use of the existing mechanical features of the drum.

I initially considered designing mounting features that would attach directly to the external lug casings. However, designing around the shape of the lug casings would introduce additional geometric complexity.

The existing lug mounting screws provide a much simpler attachment point.

I decided to develop a circular mounting structure that attaches to the drum using the existing lug mounting hardware.

<!-- TODO: Insert photograph of the drum showing the existing lug mounting screws and proposed attachment locations. -->

*Figure 33. Existing drum hardware used as attachment points for the proposed mechanical mounting structure.*

This should allow the entire electronic assembly to be installed and removed without permanently altering the drum shell.

#### Segmented Mounting Ring

The drum diameter exceeds the usable build area of my 3D printer, so printing the entire mounting ring as a single component is not practical.

I therefore divided the mounting structure into four approximately quarter-circle segments.

This also allows individual segments to be reprinted if modifications are required without reproducing the entire structure.

I intend to use M3 heat-set threaded inserts at the locations where additional mechanical components will attach to the mounting ring.

I already have these inserts available, and they should provide more reliable and rigid threaded connections than repeatedly inserting screws directly into printed plastic.

<!-- TODO: Insert initial Fusion model of the segmented mounting ring. -->

*Figure 34. Preliminary four-segment mounting ring designed around the existing drum hardware.*

#### Drum Dimensions and Fitment

I reviewed the previously measured drum dimensions and verified several of the measurements needed for the mounting structure.

The drum shell thickness varies slightly, with measurements of approximately 6.42–6.6 mm.

The drum is also not perfectly circular. I considered whether it would be worthwhile to characterize the ovality and incorporate it into the CAD model.

However, accurately parameterizing the shape of the drum would require additional measurements and would complicate the design of the individual ring segments.

Instead, I intend to incorporate reasonable mechanical clearance into the mounting structure and verify the fitment through physical test prints.

The segmented construction should also make it easier to accommodate small variations in the drum geometry.

The next step is to develop the individual mounting features, determine the necessary clearances, and begin printing the segments for physical fitment testing.


### November 17–20, 2026 — Mechanical Fabrication and Fitment Testing

**Objectives:** Fabricate the segmented mounting structure, verify its fitment with the existing drum hardware, and establish the necessary mechanical clearances.

I continued developing the segmented mounting ring and began printing the individual components to verify their fitment with the drum.

Since the drum is not perfectly circular, I incorporated approximately 1 mm of radial clearance into the mounting structure. I do not think it is necessary to precisely characterize the ovality of the drum as long as the individual mounting segments can accommodate the dimensional variation without interfering with the shell.

The mounting tabs extend into the interior of the drum and utilize the existing lug mounting screws. This allows the structure to be secured without drilling additional holes or otherwise permanently modifying the drum.

<!-- TODO: Insert detailed Fusion model showing the mounting tabs and radial clearance. -->

*Figure 35. Mounting ring geometry showing the attachment features and clearance relative to the drum shell.*

#### Vertical Clearance and Cable Routing

I incorporated a 10 mm vertical offset into the mounting ring to raise the drum above the supporting surface.

One of the reasons for maintaining this clearance is to allow the USB-C cable to enter the interior of the drum without requiring an additional opening in the shell.

I want the cable to remain accessible while avoiding interference between the cable, mounting structure, and supporting surface.

The mounting structure also needs to provide sufficient clearance for the internal wiring associated with the PCB and piezoelectric sensors.

<!-- TODO: Insert cross-sectional CAD view showing the vertical offset and cable routing clearance. -->

*Figure 36. Cross-sectional view of the mounting ring showing the 10 mm vertical offset and cable routing clearance.*

#### Mechanical Stability and Vibration

During fitment testing, I also considered how movement between the drum, mounting structure, and supporting surface could affect the stability of the completed assembly.

I decided to incorporate approximately 1 mm thick EVA foam between several of the mechanical interfaces.

The foam serves several purposes:

- Reducing movement between the drum shell and mounting ring.
- Reducing movement between the assembled drum and the supporting surface during strikes.
- Providing some compliance to accommodate minor dimensional variations.
- Reducing vibration between the mounting tabs and the interior surface of the drum.

I also applied foam between the mounting tabs and the interior surface of the drum where appropriate.

The foam substantially improved the stability of the assembly during physical fitment testing. This appears to be a much simpler solution than attempting to eliminate all dimensional variation through additional CAD adjustments.

<!-- TODO: Insert photographs of the printed mounting segments and EVA foam installation. -->

*Figure 37. Printed mounting components with EVA foam applied to the mechanical contact surfaces.*

### November 18–19, 2026 — Revision 2 PCB Assembly Preparation

**Objectives:** Prepare a fixture for double-sided PCB assembly and establish a practical reflow soldering procedure for Revision 2.

The Revision 2 PCB includes surface-mount components on both sides of the board, although most of the components are located on the top side.

This introduces an additional assembly consideration because components on the underside of the PCB prevent the board from sitting directly on a flat surface during assembly.

I fabricated a fixture using approximately 1/16-inch-thick aluminum stock. I cut the aluminum and drilled the necessary mounting holes so that the PCB could be supported using its existing mounting holes.

The fixture should allow the PCB to be supported without placing mechanical pressure on the components that have already been soldered to the opposite side.

<!-- TODO: Insert photograph of the fabricated aluminum reflow fixture. -->

*Figure 38. Aluminum fixture fabricated to support the Revision 2 PCB during double-sided assembly.*

I also considered the sequence of solder paste application, component placement, and installation into the fixture.

The solder paste will need to be applied before the PCB is installed into the fixture because the fixture would otherwise interfere with stencil placement.

Once the paste has been applied, the PCB can be transferred to the fixture and the components can be placed before reflow.

I intended to begin assembling the PCB this week, but the laboratory containing the reflow oven is currently closed.

Until the laboratory becomes available again, I will continue working on the mechanical mounting structure and other remaining project tasks.

### November 20, 2026 — Revision 2 Integration Feasibility Review

**Objectives:** Reevaluate the feasibility of completing Revision 2 before the final project demonstration and determine the appropriate hardware configuration for the completed course project.

I have been checking the availability of the reflow soldering laboratory, but I have not yet been able to assemble Revision 2.

I initially intended to demonstrate the expanded hardware as part of the completed project. However, given the remaining time before the final demonstration, I am becoming increasingly concerned about whether this is realistic.

Even if I am able to assemble the PCB soon, there are still several substantial tasks that need to be completed:

- Electrical verification and debugging of the new power management circuitry.
- Verification of the additional MCU peripherals.
- Development and testing of the standalone audio functionality.
- Implementation of battery charging and monitoring behavior.
- Development and fabrication of the external peripheral enclosures.
- Integration and verification of the complete system.

I considered alternative methods of assembling the PCB without access to the existing laboratory equipment.

However, I would also need to develop my own method of accurately aligning the solder paste stencils. This would introduce additional mechanical design and fabrication work before I could even begin assembling the board.

At this point, I do not think there is sufficient time to complete all of these tasks and adequately verify the resulting system before the final demonstration.

Revision 1.1 already provides the necessary hardware for implementing the original project objectives. It also incorporates the corrections identified during testing of Revision 1.

I have therefore decided that it makes more sense to focus on completing and verifying the project using Revision 1.1 rather than attempting to integrate the experimental hardware within the remaining development period.

This is one of the reasons I wanted to maintain separate development paths for the two PCB revisions. The decision to expand the hardware does not prevent us from completing the original project.

I still intend to assemble and test Revision 2 when the necessary equipment becomes available, but its completion will no longer be a dependency for the final project demonstration.

### November 21–24, 2026 — Final Mechanical Integration

**Objectives:** Complete fabrication of the mounting structure, install the Revision 1.1 hardware, and prepare the assembled drum for final system testing.

Following the decision to use Revision 1.1 for the final demonstration, I continued working on the mechanical mounting structure.

The mechanical requirements are considerably simpler for this revision because it does not require the external display, rotary encoder, headphone connector, speaker output, or associated peripheral enclosures.

The only additional user-operated component required beyond the PCB and piezoelectric sensors is the main power switch.

Rather than develop a separate external enclosure for the power switch, I decided to mount it within the interior of the drum.

This allows us to retain the power switching functionality without introducing additional mechanical complexity.

I continued printing the remaining mounting components and checking their fitment with the drum.

The segmented construction allows the individual components to be installed around the existing drum geometry without requiring permanent modifications to the shell.

The M3 heat-set inserts provide threaded mounting locations for securing the additional printed components to the mounting structure.

<!-- TODO: Insert photographs of the completed printed components and installed heat-set inserts. -->

*Figure 39. Completed mechanical mounting components prepared for final assembly.*

On November 24, we assembled the mechanical and electrical components together.

The completed mounting structure supports the electronics within the drum while maintaining clearance for the USB-C connection and internal wiring.

The EVA foam interfaces also substantially reduce unwanted movement between the individual mechanical components and the supporting surface.

<!-- TODO: Insert photograph of the completed drum interior showing the PCB, mounting structure, power switch, and wiring. -->

*Figure 40. Integrated Revision 1.1 hardware and mechanical mounting structure.*

<!-- TODO: Insert photograph of the assembled drum from the exterior. -->

*Figure 41. Completed mechanical assembly of the electronic snare drum.*

The mechanical assembly is now sufficiently complete for system integration and final verification.

The remaining work will primarily involve firmware integration, electrical verification, localization performance testing, and preparation of the final project documentation.


### November 27–28, 2026 — Final Hardware Documentation and Mechanical Corrections

**Objectives:** Complete the Revision 1.1 schematic documentation, finalize the PCB design files, and correct the remaining mechanical fitment issue.

I spent most of this time cleaning up the Revision 1.1 schematic and preparing the hardware documentation for the final project submission.

The electrical design is effectively finalized at this point, so most of the schematic changes involve improving readability, organizing component labels, and making the individual circuit functions easier to understand.

I also finalized the Revision 1.1 design files in the Git repository and incorporated the completed revision into the main branch.

The experimental Revision 2 design remains on a separate branch because it is not the hardware configuration we will be demonstrating.

#### PCB Mounting Plate Correction

One of the remaining mechanical issues is that the PCB mounting plate does not align perfectly with the connector arrangement on the assembled PCB.

I made several minor dimensional adjustments to the existing Fusion model and reprinted the mounting plate.

This does not require any changes to the segmented mounting ring or the overall mechanical architecture.

<!-- TODO: Insert updated PCB mounting plate CAD model or photograph. -->

*Figure 42. Revised PCB mounting plate with corrected dimensions to accommodate the connector arrangement.*

I also began working on the presentation for the upcoming mock presentation.

### November 29–30, 2026 — Mock Presentation Preparation and Review

**Objectives:** Prepare the hardware design and verification portions of the project presentation and identify improvements based on the mock presentation feedback.

I spent much of November 29 completing the initial presentation slides.

One difficulty with presenting the hardware design is determining how much technical detail is necessary to explain the engineering decisions without making the presentation excessively complicated.

I want to explain the relationship between the piezoelectric sensors, analog preprocessing circuitry, MCU, and USB MIDI interface before discussing the individual circuit implementations.

I also want to distinguish between the hardware revisions because each revision represents a different stage of development:

- Revision 1 established the initial PCB implementation and provided a platform for electrical testing.
- Revision 1.1 incorporated the analog preprocessing corrections and other hardware improvements.
- Revision 2 expanded the design to support standalone operation but remains experimental.

During the mock presentation, we received feedback regarding the organization and delivery of the presentation.

Some of the improvements I want to incorporate into the final presentation include:

- Providing a clearer explanation of the motivation for the project.
- Using photographs and video to demonstrate the physical implementation.
- Explaining the system architecture before discussing detailed circuitry.
- Making the high-level requirements and corresponding verification results easier to identify.
- Reducing the amount of information that needs to be interpreted directly from complicated technical slides.

We still need to complete the final verification measurements before the presentation can be finalized.

### December 1, 2026 — Final Integration and Verification Planning

**Objectives:** Install the corrected PCB mounting plate, review the completed hardware, and establish a plan for final subsystem verification.

I met with my teammates to prepare for the final verification testing.

We installed the revised PCB mounting plate that I printed following the dimensional adjustments made on November 27.

The mechanical assembly is now complete, and I do not anticipate making any additional mechanical modifications before the final demonstration.

We originally intended to perform the remaining verification measurements today. However, the available laboratory space and equipment were limited.

Instead, we reviewed the remaining requirements and discussed the measurements necessary to verify them.

The electrical verification will primarily involve the following:

| Subsystem | Verification |
| --- | --- |
| USB power input | Input current and power switching behavior |
| Overcurrent protection | Shutdown response, latching behavior, and recovery |
| Voltage regulation | Output voltage under normal and elevated loading |
| Analog preprocessing | Idle voltage, output voltage limits, and relative channel delay |
| MCU and signal acquisition | Sampling frequency and sensor detection |
| Localization | Classification accuracy across ten radial zones |
| USB MIDI | Device recognition, note assignment, and latency |

Several of these measurements require an oscilloscope, function generator, laboratory power supply, or electronic load.

We planned to return to the laboratory tomorrow when additional equipment would hopefully be available.

### December 2, 2026 — Final Electrical Hardware Verification

**Objectives:** Complete the remaining electrical subsystem verification measurements, compare the results against the design requirements, and document any limitations of the verification procedures.

I was unable to attend the originally planned daytime testing session, so I returned to the laboratory at approximately 1 AM to complete the remaining electrical verification measurements.

The primary focus of my testing was the power management and analog preprocessing circuitry on Revision 1.1.

#### USB Input Current and Power Switching

One of the requirements for the power subsystem is that the device draw no more than 5 mA from the USB supply when the physical power switch is in the OFF position.

I connected the PCB to an Agilent E3631A laboratory power supply and measured the displayed supply current with the device disabled.

The power supply displayed 0.000 A.

However, the displayed resolution alone is not sufficient to establish the accuracy of this measurement.

The current measurement specification for the +6 V output of the power supply is approximately

$$
\pm(0.2\%\text{ of reading}+10\text{ mA})
\tag{31}
$$

Consequently, although the displayed current is consistent with the expected low-current shutdown behavior, this measurement does not conclusively verify the 5 mA requirement.

A separate digital multimeter configured for low-current measurement and connected in series with the supply would provide a more appropriate verification method.

The expected shutdown current should be relatively low because the TPS2553-1 disconnects the downstream circuitry when disabled.

#### Overcurrent Protection

I tested the TPS2553-1 overcurrent protection circuitry using an electronic load connected to the protected 5 V supply.

The requirement is that the protected output voltage fall below 0.3 V within 20 ms following an overload condition. The output must remain disabled after the overload is removed and must recover after the physical power switch is toggled.

I configured the electronic load in constant-resistance mode using a resistance of approximately 8 Ω.

At the measured initial output voltage of 4.975 V, the requested load current is approximately

$$
I_{\text{LOAD}}=
\frac{V_{\text{OUT}}}{R_{\text{LOAD}}}
\tag{32}
$$

$$
I_{\text{LOAD}}=
\frac{4.975}{8}
=0.622\text{ A}
\tag{33}
$$

This is above the intended nominal current limit of approximately 450 mA.

I monitored the protected output voltage using an oscilloscope.

The output voltage decreased from approximately 4.975 V to -25 mV within approximately 12 ms of the observed voltage collapse.

<!-- TODO: Insert oscilloscope capture of the TPS2553-1 overload response. -->

*Figure 43. Measured protected output voltage during an overload condition.*

The observed shutdown interval is below the specified 20 ms limit. However, the measurement is based on the observed output voltage transition rather than an independently measured onset of the overload current.

I also verified that the output remained disabled after removing the overload and that normal operation was restored after toggling the physical power switch.

The fault indicator LED remained illuminated during the latched fault condition and reset when normal operation was restored.

These observations are consistent with the intended latching protection behavior of the TPS2553-1.

#### Voltage Regulator Verification

I measured the regulated 3.3 V supply under normal operating conditions and under additional loading using the laboratory electronic load.

The requirement is that the output remain within 3.3 V ± 0.15 V during the specified loading conditions.

The acceptable output voltage range is therefore

$$
3.15\text{ V}\leq V_{\text{OUT}}\leq3.45\text{ V}
\tag{34}
$$

The measured results were approximately:

| Test Condition | Measured Output |
| --- | ---: |
| Normal operation | 3.31 V |
| 200 mA load for 60 seconds | 3.31 V |
| 300 mA load for 5 seconds | 3.30 V |

The output voltage decreased by approximately 10 mV during the 300 mA loading condition.

The regulator maintained the required output voltage throughout the specified tests.

<!-- TODO: Insert voltage regulator load test oscilloscope capture or laboratory test photograph. -->

*Figure 44. Voltage regulator verification under the specified loading conditions.*

I also monitored the device's USB input current during operation using a USB power meter.

The observed current consumption varied with the operating state of the device, with typical measurements of approximately 70 mA and a maximum observed current of approximately 120 mA.

At a nominal USB supply voltage of 5 V, the maximum observed input power is approximately

$$
P_{\text{IN}}=(5)(0.120)
=0.60\text{ W}
\tag{35}
$$

The observed operating current is considerably below the conservative 200–300 mA estimates used during the original power supply design.

#### Analog Preprocessing Idle Voltage

I measured the idle output voltage of the analog preprocessing channels to verify the operation of the buffered 1.65 V reference and individual channel bias networks.

The required idle output voltage is 1.65 V ± 100 mV.

The measured results were:

| Channels | Measured Idle Voltage |
| --- | ---: |
| Channels 1–4 | 1.656 V ± 2 mV |
| Channels 5–6 | 1.657 V ± 1 mV |

All six analog preprocessing channels are within the specified idle voltage range.

The small differences between the channels are also encouraging because they indicate that the individual bias networks are establishing similar DC operating points.

#### Analog Preprocessing Output Voltage Limits

I also measured the maximum and minimum analog preprocessing output voltages during piezoelectric excitation.

The purpose of this test is to verify that the corrected protection circuitry limits the output voltage excursions while allowing the ADC to utilize as much of its available input range as practical.

The measured extrema were approximately

$$
V_{\text{MAX}}=3.3288\text{ V}
\tag{36}
$$

$$
V_{\text{MIN}}=-33.842\text{ mV}
\tag{37}
$$

These measurements are within the revised verification limits of -0.2 V to 3.5 V.

The small excursions beyond the nominal 0–3.3 V conversion range do not represent additional usable ADC resolution. The electrical protection limits and the valid ADC conversion range must be treated separately.

<!-- TODO: Insert oscilloscope captures showing maximum and minimum analog preprocessing output voltages. -->

*Figure 45. Measured analog preprocessing output voltage excursions during piezoelectric excitation.*

The measurements indicate that the corrected analog preprocessing circuitry is operating as intended with respect to the revised output voltage requirement.

#### Relative Analog Channel Propagation Delay

The relative timing of the analog preprocessing channels is important because the localization algorithm uses differences in the arrival times of the piezoelectric signals.

I want to verify that differences introduced by the analog circuitry are small relative to the ADC sampling interval.

I disconnected the primary piezoelectric inputs and applied a common signal from a function generator to the analog preprocessing channels.

I monitored the corresponding channel outputs using an oscilloscope and compared their relative timing.

<!-- TODO: Insert test setup diagram or photograph showing the common function generator input and oscilloscope connections. -->

*Figure 46. Test configuration for comparing the relative propagation delays of the analog preprocessing channels.*

The measured relative delays were substantially below the specified maximum delay of 10 µs.

The verification results establish a conservative maximum relative channel delay of approximately 600 ns.

Relative to the nominal ADC sampling interval of 10 µs, this corresponds to

$$
\frac{0.6\ \mu\text{s}}{10\ \mu\text{s}}
\times100\%=6\%
\tag{38}
$$

Using the preliminary propagation velocity estimate of 101.6 m/s from the original design analysis, the corresponding propagation distance is approximately

$$
\Delta d=(101.6)(600\times10^{-9})
=0.061\text{ mm}
\tag{39}
$$

This is small relative to the nominal radial zone dimensions.

However, this calculation only represents the approximate equivalent propagation distance associated with the measured electrical timing difference. It does not establish the overall spatial accuracy of the localization algorithm.

<!-- TODO: Insert oscilloscope capture showing the relative analog channel delays. -->

*Figure 47. Comparison of analog preprocessing output timing under common input excitation.*

Overall, the electrical verification results indicate that the Revision 1.1 hardware is operating within the intended voltage regulation, analog biasing, and relative channel timing requirements.

The primary limitations of the verification are the measurement uncertainty associated with the disabled input current and the exact timing reference used for the overload response measurement.

### December 2–3, 2026 — Localization and System Performance Analysis

**Objectives:** Analyze the collected system verification data, quantify localization accuracy and latency, and prepare figures and tables for the final project documentation.

Tim collected the localization and latency verification data using the completed drum and firmware.

The dataset consists of 100 recorded strikes, with ten strikes assigned to each of the ten radial zones.

I added the expected zone assignments to the dataset based on the documented testing sequence and developed a Python analysis utility to evaluate the system performance.

The analysis utility processes the recorded data and generates summary statistics, tables, and figures for the final presentation and report.

The analysis files are organized separately from the embedded firmware and hardware design files in the Git repository.

#### Localization Accuracy

The high-level localization requirement is that the device correctly distinguish at least ten radial zones with a classification accuracy of at least 90%.

The overall classification accuracy can be calculated using

$$
A=
\frac{N_{\text{CORRECT}}}{N_{\text{TOTAL}}}
\times100\%
\tag{40}
$$

Of the 100 recorded strikes, 94 were assigned to the expected radial zone.

$$
A=
\frac{94}{100}\times100\%
=94\%
\tag{41}
$$

The individual zone classification results were:

| Expected Zone | Correct Classifications | Accuracy |
| --- | ---: | ---: |
| 0 | 10/10 | 100% |
| 1 | 9/10 | 90% |
| 2 | 10/10 | 100% |
| 3 | 10/10 | 100% |
| 4 | 10/10 | 100% |
| 5 | 8/10 | 80% |
| 6 | 7/10 | 70% |
| 7 | 10/10 | 100% |
| 8 | 10/10 | 100% |
| 9 | 10/10 | 100% |
| Overall | 94/100 | 94% |

<!-- TODO: Insert testing/results/figures/zone_classification_accuracy.png. -->

*Figure 48. Measured classification accuracy for each of the ten radial zones.*

Although the overall accuracy exceeds the 90% requirement, the individual results indicate that some radial zones are more difficult to distinguish than others.

I also generated a confusion matrix to evaluate the distribution of the incorrect classifications.

<!-- TODO: Insert testing/results/figures/zone_confusion_matrix.png. -->

*Figure 49. Confusion matrix comparing expected and detected radial zones.*

All six incorrect classifications were assigned to zones adjacent to their expected zones.

The incorrect classifications consisted of one strike from Zone 1 assigned to Zone 2, two strikes from Zone 5 assigned to Zone 4, and three strikes from Zone 6 assigned to Zone 5.

This suggests that the errors are associated with distinguishing neighboring radial zones rather than substantially incorrect localization results.

The dataset does not include independently measured Cartesian strike coordinates, so I cannot calculate an absolute spatial localization error in millimeters from these results.

The verification establishes radial zone classification performance for the tested strike locations.

#### System Latency

The high-level latency requirement is that the combined MCU processing and USB MIDI transmission latency remain below 15 ms for at least 95% of the recorded strikes.

The recorded latency data includes the sampling and processing interval and the subsequent MIDI transmission interval.

The total latency is calculated as

$$
t_{\text{TOTAL}}=
t_{\text{SAMPLE}}+t_{\text{MIDI}}
\tag{42}
$$

The calculated total latency statistics are:

| Statistic | Total Latency |
| --- | ---: |
| Mean | 5.780 ms |
| Median | 5.671 ms |
| Standard deviation | 0.374 ms |
| Minimum | 5.230 ms |
| Maximum | 6.486 ms |
| 95th percentile | 6.391 ms |
| Trials below 15 ms | 100/100 |

<!-- TODO: Insert testing/results/figures/total_latency_distribution.png. -->

*Figure 50. Distribution of measured total system latency across the 100 recorded strikes.*

<!-- TODO: Insert testing/results/figures/total_latency_by_trial.png. -->

*Figure 51. Total system latency for each recorded verification trial.*

The maximum recorded latency is considerably below the specified limit.

The remaining margin relative to the requirement is

$$
t_{\text{MARGIN}}=
15-6.486
=8.514\text{ ms}
\tag{43}
$$

All 100 recorded strikes satisfy the latency requirement.

I also separated the latency into its recorded components to determine which portion of the system contributes most significantly to the total delay.

| Latency Component | Mean | Maximum |
| --- | ---: | ---: |
| Sampling and processing | 5.667 ms | 6.360 ms |
| MIDI transmission | 0.113 ms | 0.130 ms |
| Total | 5.780 ms | 6.486 ms |

<!-- TODO: Insert testing/results/figures/latency_component_breakdown.png. -->

*Figure 52. Comparison of the recorded sampling and processing latency and MIDI transmission latency.*

The sampling and processing interval accounts for most of the measured system latency.

The USB MIDI transmission interval is comparatively small.

These results indicate that the current implementation satisfies the specified device latency requirement without requiring further optimization of the USB MIDI transmission process.

#### ADC Sampling Frequency

The intended ADC sampling frequency is at least 100 kS/s per primary sensor channel.

The recorded sampling frequency estimates were:

| Statistic | Sampling Frequency |
| --- | ---: |
| Mean | 97.028 kS/s |
| Minimum | 94.869 kS/s |
| Maximum | 102.744 kS/s |
| Standard deviation | 1.863 kS/s |

The difference between the mean recorded sampling frequency and the intended frequency is

$$
\epsilon_f=
\frac{97.028-100}{100}
\times100\%
=-2.972\%
\tag{44}
$$

I reviewed the firmware implementation and discussed the measurement method with Tim to determine whether the recorded discrepancy necessarily represents the actual ADC conversion frequency.

The ADC acquisition is hardware-triggered using a timer configured for a nominal frequency of 100 kHz.

However, the reported sampling frequency is estimated using sample counts communicated to the host and host-side timing.

Consequently, the reported sampling frequency may be influenced by USB communication timing, host scheduling, sample accounting, or differences between the nominal and actual MCU clock frequencies.

The available measurements do not conclusively establish whether the observed discrepancy is caused by the actual ADC sampling frequency or the measurement methodology.

I therefore cannot consider the 100 kS/s requirement fully verified using the available results.

A more appropriate future verification procedure would involve measuring the acquisition timing using a sufficiently accurate independent timing reference and comparing it against the number of valid acquired samples over an extended measurement interval.

Despite this uncertainty, the measured localization accuracy and latency satisfy the corresponding high-level requirements.

#### Sensor Detection and MIDI Mapping

I also reviewed the recorded sensor detection and MIDI note assignment data.

All 100 recorded strikes were detected by all four primary perimeter sensors.

The recorded MIDI notes were also consistent with the corresponding detected radial zone assignments.

These results indicate that the primary analog preprocessing channels are providing usable signals to the localization firmware and that the resulting zone classifications are being mapped consistently to MIDI note values.

#### Analysis Documentation

I organized the analysis utility, input dataset, generated figures, and summary tables in the testing directory of the Git repository.

The generated outputs include both PNG and PDF figures, allowing them to be incorporated into the presentation and final report.

I also added documentation explaining how to install the required Python packages and reproduce the analysis.

The analysis utility was developed with AI assistance and evaluated using the recorded verification dataset. It is a supplementary data analysis tool and is not part of the embedded firmware or real-time localization implementation.

The resulting figures and tables should provide a more useful representation of the system performance than reporting only the overall classification accuracy and maximum latency.

### December 4, 2026 — Final Project Demonstration

**Objectives:** Demonstrate the completed Revision 1.1 system and verify its operation as an integrated electronic drum.

Today we completed the final project demonstration.

The drum operated as intended using the completed Revision 1.1 PCB, mechanical mounting structure, piezoelectric sensors, and USB MIDI firmware.

The demonstration established the operation of the integrated system rather than the individual subsystems independently.

No additional hardware modifications were necessary following the demonstration.

<!-- TODO: Insert photograph of the completed drum during the final demonstration. -->

*Figure 53. Completed electronic snare drum demonstrated using Revision 1.1 hardware.*

The remaining course work primarily consists of completing the final presentation, final report, and engineering documentation.

### December 5, 2026 — Experimental Revision 2 PCB Assembly

**Objectives:** Assemble the experimental Revision 2 PCB and begin preliminary electrical bring-up.

Now that the final project demonstration is complete, I returned to the experimental Revision 2 PCB.

I used the aluminum fixture fabricated in November to support the PCB during double-sided assembly.

I performed separate reflow operations for the components on the two sides of the board.

The fixture worked as intended and allowed the PCB to be supported without resting directly on the previously assembled components.

<!-- TODO: Insert photographs of the Revision 2 PCB during double-sided assembly. -->

*Figure 54. Experimental Revision 2 PCB assembly using the aluminum support fixture.*

<!-- TODO: Insert photographs of the assembled Revision 2 PCB. -->

*Figure 55. Assembled experimental Revision 2 PCB.*

Following assembly, I began preliminary electrical testing of the board.

I verified the basic operation of the power supply circuitry and established USB communication with the STM32.

The successful initial bring-up is encouraging given the substantial changes to the power management circuitry and the additional peripherals.

However, these initial tests do not establish the functionality of the complete standalone system.

The analog preprocessing channels, battery management behavior, audio circuitry, external memory, and user interface still require further testing and firmware development.

Revision 2 remains an experimental extension of the original project and was not required for the completed course demonstration.

### December 6–8, 2026 — Final Presentation Preparation

**Objectives:** Finalize the project presentation, incorporate the verification results, and communicate the completed system design and performance.

Following the final demonstration, I continued working on the presentation with my teammates.

I incorporated the completed hardware documentation and verification results into the presentation.

The primary hardware topics include the system architecture, PCB development, analog preprocessing corrections, power management circuitry, and mechanical integration.

I also incorporated the localization accuracy and latency figures generated from the verification dataset.

I want the presentation to clearly distinguish between the original project requirements, the verified performance of Revision 1.1, and the additional functionality proposed for Revision 2.

The completed Revision 1.1 hardware satisfies the original project objectives without requiring the experimental standalone functionality.

We completed the final presentation on December 8.

Testing of the experimental Revision 2 PCB is still ongoing. I intend to continue investigating its functionality independently of the remaining course requirements.

### December 9, 2026 — Final Report

**Objectives:** Complete the final project report, consolidate the hardware documentation and verification results, and document the final project costs.

I completed the remaining portions of the final project report today.

Much of my work involved organizing the hardware design documentation and ensuring that the descriptions of the individual subsystems are consistent with the completed PCB implementation.

I also incorporated the final electrical verification measurements and the results generated by the system performance analysis utility.

The report distinguishes between requirements that were successfully verified and requirements for which the available measurement procedures did not provide conclusive verification.

In particular, the recorded ADC sampling frequency estimates and disabled USB input current measurements have limitations that need to be acknowledged.

I also completed the project cost analysis.

One consideration in preparing the cost analysis is that several components were purchased in quantities exceeding the number required for a single PCB. Other components were obtained through the course ordering process or were purchased independently for the experimental Revision 2 design.

Consequently, the estimated component cost of a single completed device is not necessarily equivalent to the actual amount spent during project development.

I organized the cost documentation to distinguish between these different categories rather than treating every purchased component as part of the cost of one completed drum.

I completed the remaining figure and table references, reviewed the report formatting, and submitted the final report.

The completed course project uses Revision 1.1 hardware and demonstrates the intended radial zone localization and USB MIDI functionality.

The experimental Revision 2 hardware provides a platform for continued development of standalone audio, battery operation, and additional user interface functionality, but these features have not yet been fully verified.

