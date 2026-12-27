# Labyrinth

A tilt-controlled marble maze game running on an STM32F429I-DISC1 board with FreeRTOS.

## Project Outline

This project was made over the course of ~5 weeks to satisfy the final project requirements for ECEN 3735 (Real-Time Operating Systems) at CU Boulder. The goal was to mimic the classic game in which you guide a marble through a maze by tilting the board, avoiding holes along the way, with a couple twists:

- **The maze is random.** Walls and holes are generated with the board's hardware RNG every time it boots.
- **You're on the clock.** You have 30 seconds to hit three waypoints in order. Falling in a hole, running out of time, or tilting the board too far ends the game.
- **You have a "quantum disruptor".** Holding the user button lets the ball ignore walls and holes for up to a second at a time. It runs off an energy bar that takes a while to recharge, so you can't just hold it down the whole game.

The game uses the board's gyroscope, LCD screen, RNG module, LEDs, and user button.

## Primary Engineering Challenge

As a lifelong video game player, I was excited to make a game myself using concepts I had learned over the course of my degree. This also led to a bit of an "issue", in that I demanded an enjoyable and playable experience, focusing mostly on gameplay "feel" rather than quality of life features such as a menu, settings, etc. This led me down a massive rabbit hole that ended up taking up the majority of my development time for this project (about 3x more than I had originally budgeted for when project planning).

The on-board gyroscope used in this project is ST's L3GD20, a 3-axis MEMS gyroscope read over SPI. The catch is that a gyroscope measures angular velocity, not angle, so you have to integrate its readings to recover how far the board is tilted. Any error in those readings gets integrated too, so even a small one builds up over time, and the ball starts rolling on its own.

## What I Tried That Didn't Work

**Adjusting the deadband.** At first I tried to deal with this using what I already knew about how the gyroscope works. One axis (the x-axis for me) was performing significantly worse than the other, and beyond the drift there was also a bias in one direction, i.e. with no movement it would constantly read a positive value. I adjusted for this bias and set a fairly aggressive deadband, however the bias would itself drift as time went on, so no fixed set of values stayed playable for long.

**Adding decay.** Purely adjusting values was more or less making things worse, so I tried adding decay to the raw gyroscope values. This gave smoother movement in short bursts and was more reliable at returning to level, however you had to keep rotating the board by increasing amounts to get a consistent ball speed, which obviously doesn't match how the game would work in real life.

**Conditional decay.** This naturally led me to only applying decay to values just outside the deadband (small angles of tilt). This improved things a decent amount, but the drift was still too significant and the results too variable.

## What Worked

Given that none of this was working out very well, I turned to the internet for help. I found an extremely helpful paper from researchers at the Iran University of Science and Technology [1], who measured the different types of error in two MEMS gyroscopes, including the L3G4200D, a similar ST part to mine. The big takeaway for me was that there isn't just one source of drift. For that part, fast random noise dominates for about the first ten seconds, and slower error takes over later on. One fix was never going to handle both.

So, I ended up combining some of what I'd already tried with a couple of new ideas:

| Step | Setting | What it does |
|---|---|---|
| Startup calibration | 500 samples over ~2.5 s | Averages the reading while the board is still, then subtracts that bias from every reading after |
| Deadband | ±250 LSB (~4.4°/s) | Ignores small readings, so leftover bias and noise don't get integrated while the board is still |
| Low-pass filter | α = 0.8 at 50 Hz | Smooths out jitter before integration |
| Decay on the tilt angle | 0.995 per update (~4 s time constant) | Slowly pulls the tilt back to level, so the error can't build up forever |

The biggest change from my earlier attempts is where the decay happens. It's applied gently to the integrated *angle*, rather than to the raw gyroscope readings.

This does come with tradeoffs. Very slow tilts get ignored by the deadband, and if you hold the board at an angle, the game slowly starts treating it as level again.

The last big piece was friction. The ball loses 2% of its speed every physics update, and that number ended up needing the most tuning to get the movement feeling right.

The final version isn't perfect, but it went from literally unplayable to a game you can actually sit down and play.

## How It's Put Together

The game is split into six FreeRTOS tasks:

| Task | Runs | Job |
|---|---|---|
| Gyro reader | Every 20 ms | Calibrates at startup, then reads the gyroscope and applies the bias and deadband |
| Physics | After each gyro reading | Filters and integrates tilt, moves the ball, handles collisions |
| Game | After each physics update | Tracks waypoints, the timer, and win/lose conditions |
| Render | After each game update | Draws to the LCD |
| Disruptor | On button press, or every 10 ms | Manages the disruptor and its energy |
| LED | Every 1 ms, lower priority | Green LED dims as energy drops, red LED flashes when there isn't enough to activate |

Event flags pass each update down the chain from the gyroscope to the screen, mutexes protect the data shared between tasks, and the button interrupt wakes the disruptor task through a semaphore.

![Task diagram](docs/task-diagram.svg)

To keep rendering fast, the screen isn't redrawn every frame. Only the pixels that changed as the ball moved get updated.

I used SEGGER SystemView to check how the tasks were actually being scheduled. Here you can see the gyro, physics, game, and render tasks running one after another, with the LED task filling in the gaps:

![SystemView capture](docs/systemview-overview.png)

## Building and Playing

1. Open the `firmware/` folder as an existing project in STM32CubeIDE.
2. Build it and flash it to an STM32F429I-DISC1.
3. **Keep the board flat and still for the first few seconds** while the gyroscope calibrates.
4. Tilt the board to roll the ball, and hold the blue user button to use the disruptor.
5. Press reset for a new maze.

The mazes are completely random, so there's no guarantee that you can finish one without the disruptor.

## What I'd Do Differently

**Use a better sensor.** I spent over half of this project working around a cheap gyroscope on an educational board, which was never really meant for accurate motion tracking. If I did this again, I'd wire up a better external sensor that combines a gyroscope and an accelerometer. An accelerometer can sense which way gravity is pointing, so it would give me an actual reference for level, and I could correct the drift rather than just keeping it under control.

**Use the LCD's layers.** The STM32's display controller supports two hardware layers, and I only used one. That meant every time the ball moved, I had to work out which pixels it had uncovered and what part of the maze belonged underneath them. If I'd drawn the maze on one layer and the ball on the other, the hardware would have handled that for me. I genuinely don't know why I didn't do this at the time, and it would have saved me a lot of time and thinking.

## Credits

The LCD and gyroscope drivers were originally provided for the course, and I expanded on both for this project. The original authors are credited in those files.

## References

[1] M. Fazelinia, S. Ebadollahi, and S. Ganjefar, "Stochastic analysis of drift error of gyroscope in the single-axis attitude determination," *Measurement*, vol. 237, art. 115136, 2024. https://doi.org/10.1016/j.measurement.2024.115136
