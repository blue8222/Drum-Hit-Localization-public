# Position-Sound Accurate Electric Snare Drum

**Tim Dager — ECE 445, Fall 2026**  
**Team 42:** Tim Dager, Kadin Shaheen, and Oscar Li

## Week of September 14

This week I made some discoveries about the architecture we may follow for the project, I found a Patent for a device that uses TDOA for locating stikes on a mesh, but they dont let users acess any of the data on the output side. I think we could make this a selling point for our project. Also from what I've found we need: an MCU with a reasonably high sample rate, multiple sampleing channels, and it needs to be fast enough for low latency.

## Week of September 21

Did some math on the physics of our problem based off findings from online sources of propagation speed. They report anywhere from 100 to 300 m/s. This means for TDOA with 200 m/s wavespeed we can get accuracy of roughly 2mm with 100khz sample rate. D = V/t -> 200 / (100000) = 0.02 meters. Also I found out that some other algorithms like an amplitude ratio might be useful.

# Week of September 28

After looking at esp32, teensy, arduino, and STM32 MCUs, the STM32G4 chips seem to have the best specs and seem to be designed with audio processing in mind. Not sure exactly what skew we want yet. The teensy dev boards seem like they might work also, but I dont think you can buy just the chip for a PCB. 

We decided on a STM32G434 dev board for testing, it can go over 1Mhz sample rate so we should be fine there and it has enough ADCS for us to test TDOA. I also ordered an acoustic snare drum and a mesh replacment head for it for out test platform. I think we can get piezo sensors off amazon.

Kadin has put together the power system for the first board, so I mocked up some filter stages for the piezos before they will go into the ADC inputs, because from what I found online piezos have high input impedance and that can mess with the sample and hold capacitor in the ADC, so we will need an impedance buffer for high sample rate. I think we can just do a simple voltage folowing op amp 
circuit.

Kadin did some reasearch on the individual STM32G4 skews and for the first PCB we decided to use STM32G473, because it has up to 5 simultatious ADC channels. We can also order it from the STM32 website because they ship from Texas, so lead times shouldn't be too long. We also put the shematic for the STM32 into the kicad files and have most of the pins mapped. Right now we are planning on four adc channels for the first board.

We finished the first board design.

## Week of October 5

I designed some mounts in cad for our first test with the dev board. Kadin is going to print them. I also was able to measure the propagation speed on the drum and its about 1.5ms to travel 12 inches, so about 200 m/s which is really close to what we thought already. 

## Week of October 12

I got the firmware for the dev board working, we are able to show the data logging from a sensor over usb to a host computer at 100khz. Also I noticed that the piezos have some voltage spiking characteristics that we need to bbe careful about, the signal can blow up if you hit them directly. 

Right now we are kind of just stuck waiting for our first PCB, there isn't much to do.

## Week of October 19

PCB arrived and there are some issues: wrong parts from TA order form, the analog filtering protection circuit is in the wrong order, it should be biased before the clamping circuit. Kadin was able to fix it with some jumpers though. Im going to take the board home to start working on some firmware.

Got the firmware to flash, my STLINK flashing device I bought turned out to be a clone and it didn't work. thankfully I was able to use the boot0 flashing config so I didn't need it. Was able to program a flashing light.

The first mounts are finished and I need to buy the hardware for them still.


## Week of October 26

Got the first mounts on the drum with 4 piezos. They seem like it will work but there are some issues especially the tension on the head is not consistent and I cant really adjust it easily. I got all 4 sensors to read out there data on a log and one of the sensors seems broken so I need to replace it.

I replaced the sensor and it worked. Also finished the first TDOA solver algorithm and results are promising, it can sense the different regions mostly. Im also noticing that the axis dont seem to be consistent, like the top left corner doesnt reach as far in the algorithm compared to the others. Maybe this is due to the mounts or the head tension being uneven?

## Week of November 2

I added a bunch of stuff to the firmware like runtime parameters for tuning and a GUI that shows the hit location guess on the host device. Im also thinking that it might be worth switching to adhesive mounts for simplicity, so I bought some double sided ashesive for testing that hasn't showed up yet.

Kadin has been working on PCB 2 design with 6 sensor ports if we want to add a rim shot or something. It also has the clamping circuit fixed and some other changes to the filter design.

Kadin finished the shematic and most of the layout for the PCB 2 design. I ended up placing the last 30% or so of components and validating the constraints. Sent the board to our TA.

## Week of November 16

Adhesive mounts work much better, there is only one minor problem that the drum stick doesnt bounce as well if you strike where a sensor is attached. The other mounts also had this issue so I think its okay. 

With the adhesive mounts I was able to imrove the accuracy of the algorithm and I also added some fallbacks so It doesnt output nothing if the TDOA guess is bad. The limiting factor seems to be the edge zones of the drum. Kadin has suggested a halfwave sensor like in the Patent we found.

## Week of November 23

Our PCB arrived and it works except for sensors 5 and 6 which we traced to a firmware issue. I am going to take the board home to try and fix that. 

I realized that its both a firmware and hardware issue; the 6th channel works fine now but the 5th channel is missing a resistor in the preprocessing path.

I added halfwave sensing to the algorithm and It does seem to work, just not that well. Considering making a new mount for just the halfwave sensor.

## Week of November 30

Getting everything ready for out mock demo, Oscar was able to make a sample pack with different drum zone mappings. I added the MIDI support to the firmware and also added a CDC port that allows us to have MIDI and COM support at the same time for live tuning.

Changed the detection path to only use halfwave sensor as a fallback. 

Added support for a rythm game so we can show the drums functionality as a input device.

## Week of December 7

The drum is working so I'm not going to change anything. I will just spend this week working on the Presentation and Report.

