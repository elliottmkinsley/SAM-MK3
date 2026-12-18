# S.A.M. MK3

I built a four-legged robot that can find a magenta target on my iPad, turn toward it and walk over to it. The same iPad doubles as a Bluetooth controller for driving the robot and tuning its gait.

**[Try the controller without a robot](https://elliottmkinsley.github.io/SAM-MK3/WebApp/?mock=1)** · [How I built S.A.M.](https://github.com/elliottmkinsley/elliottmkinsley/tree/main/projects/sam) · [Build and test guide](docs/build.md)

![S.A.M. with the top open during a test of a software-generated gait](media/gait-test.gif)

*An early test of a gait I drew on screen. Each leg has two servos driving a closed chain of seven links.*

## Try the controls

Open the practice link and select **Connect**. Move the joystick, release it, then choose **Stand**. Switch between **Trot** and **Crawl** under **Gait** to see how the timing changes when the robot moves one leg at a time instead of a diagonal pair.

The browser sends the same packets it uses on the robot. A [practice device](WebApp/mock.js) replies in small chunks, so you can exercise the controls without Bluetooth. The tilt readings are synthetic. This mode doesn’t model the mechanics of walking.

The [original controller](https://ekinsley2002.github.io/S.A.M-MKII-GUI/?mock=1) still says MKII in its URL. I used to call this build MK2.5 and now call it MK3. The Bluetooth name is still **Automoton**.

## From a foot path to motor angles

My first approach was to type in pairs of motor angles and try them on the floor. Eventually I wanted to draw a step and work backward. I exported the leg geometry from Onshape and built a [Python editor](GUI/GUI.py) to trace a foot path. The [linkage solver](GUI/kinematics_core.py) works out the motor angles along that path.

For live driving, the [Nano generates the gait](firmware/Nano/nano_demo/trot.ino) as it walks. I can adjust how far a leg reaches forward and how long the foot stays down. Varying the stride on each side lets the same gait turn the robot.

[Watch my walkthrough of the Onshape model and Python simulation](https://www.youtube.com/watch?v=cjf_bSou4FQ)

## How the boards share the work

| Board | Job |
| --- | --- |
| [Arduino Nicla Vision](firmware/Nicla/main.py) | Finds the colored target, checks its shape and sends its position and a close-range flag to the Nano. |
| [Arduino Nano 33 BLE Sense Rev2](firmware/Nano/nano_demo) | Steers from the neck angle, generates leg motion and handles the IMU, Bluetooth and USB controls. |
| [Arduino Uno](firmware/Uno/main) | Receives eight leg angles and one neck angle over UART and drives the nine servos. |

One of my first problems was getting the robot to stop. I used the size of the magenta patch in the camera image to estimate how close it was. As the iPad filled the frame, the edges disappeared and the patch could actually get smaller. That made the robot start walking again.

I kept the image size for slowing down and added a final stop using the Nicla’s time-of-flight sensor. The cutoff is set to about 30 cm. Actual stopping distance depends on the approach.

## What works on the robot

I’ve tested standing balance, target following, manual driving and tricks on the physical robot. The standing controller uses a complementary filter and PID feedback. I keep the IMU balance correction switched off during Auto Follow.

**Quick Search** turns in steps and looks for a real target. **Auto Follow** handles the approach. **Seek** is a scripted routine I made for filming. It acts out spotting something even in an empty room. The spins, sit and paw shake use poses and timing tuned to this particular body.

**Balancing on two diagonal legs is still experimental.** In one test, both lift commands got to 78% of their travel before the robot lowered the legs. The logs tell me what angles the controller requested. They can’t tell me when the feet cleared the floor. The [offline balance tests](tests/balance/check.cpp) let me replay disturbances and check the recovery logic between hardware trials.

## Working on it

The [guide](docs/build.md) covers the local practice controller, desktop gait tools, firmware builds and tests that run without a robot. This repository contains the software and the leg sketch used by the solver. It doesn’t include the full mechanical assembly or a wiring plan for a replica.

I designed, printed, wired and tested the hardware. I wrote the first motor scripts, chose the servo parameters and built the original gaits. I then directed AI coding agents to extend the firmware, vision system and tuning tools. I used floor tests and recordings to decide what to change.
