# FEB Autonomous Recruitment Project

The goal of this project is to design and implement something to drive a car around a track while avoiding cones.

More specifically, you must write a function that takes in a single argument (the state of the car) $[x \, y \, \phi \, v \, \theta ]^\top$ and returns a single control command $[a \, \dot{\theta}]^\top$.

These variables represent the following quantities:
- $x$ and $y$ are the position of the car, in meters.
- $\phi$ is the heading of the car, in radians (zero is pointing directly right)
- $v$ is the velocity of the car, in meters per second.
- $\theta$ is the angle of the front wheels, in radians.
- $a$ is the requested acceleration for the car. Think of this more as the normalized force $\frac{F}{m}$ - the car is subject to aerodynamic drag and will not keep accelerating infinitely.
- $\dot{\theta}$ is the time derivative of the steering angle $\theta$. it is a control input. We assume that the steer-by-wire system can acheive high accelerations here, so we don't need to worry about changing this value quickly.

There are also the following constraints:

| variable       | lower bound | upper bound |
| -------------- | ----------- | ----------- |
| $\theta$       | -0.7        | 0.7         |
| $\dot{\theta}$ | -1.0        | 1.0         |
| $a$            | -10         |  4          |

The only other important numbers that you do not get to choose are:
- the wheelbase (distance between front and rear wheels) is 1.58 meters.
- the maximum acceleration the car can handle (in $x$ and $y$ combined) is 12 meters per second per second.
- the outer geometry of the car is a convex polygon with vertices accesible through the `Simulator.car_vertices` property.

---

# My Solution: PID + Stanley vs. MPC

I implemented two controllers and compared them on lap time and path-following accuracy.

| Controller | Branch | Approach |
| ---------- | ------ | -------- |
| **MPC** | `main` | Kinematic bicycle model, cost-function-based optimization over a short horizon |
| **PID + Stanley** | `basic-car-visualization` | PID on velocity, Stanley controller on steering, with curve look-ahead |

To run either one, check out the corresponding branch and run `main.py`:

```
git checkout main                       # MPC
git checkout basic-car-visualization    # PID + Stanley
python main.py
```

## Results at a Glance

| Controller | RMSD from centerline (lower is better) | Lap time (lower is better) |
| ---------- | -------------------------------------- | -------------------------- |
| PID + Stanley | 0.6792 | **15.34 s** |
| MPC | **0.2763** | 22.8 s |

- **PID + Stanley is faster**: about 7.5 s (~33%) quicker per lap.
- **MPC tracks the centerline better**: its RMSD is about 2.5x lower.
- Both controllers completed the lap without hitting cones or visibly slipping (see [Safety](#safety)).

### How the metrics are defined

- **RMSD** is the root-mean-square distance between the car's position and the centerline, sampled at every simulation tick:

  $$\text{RMSD} = \sqrt{\frac{1}{N}\sum_{i=1}^{N} \delta_i^2}$$

  where $\delta_i$ is the distance from the car to the centerline at tick $i$. It measures how far the car strays from the desired path.
- **Lap time** is the time for the car to complete one lap, measured as the moment the distance travelled along the centerline resets to 0.

Because the project objective is lap time, RMSD is a secondary metric: staying close to the centerline is not itself the goal, and a faster controller that cuts corners within the cones could be better overall. It is reported here as a measure of path-following quality and of how much margin from the cones each controller keeps.

## Controller 1: PID + Stanley (`basic-car-visualization` branch)

**Idea:** Split the problem in two. A PID controller regulates speed toward a target velocity, and a Stanley controller computes the steering angle from the car's error relative to the centerline.

- **Longitudinal (PID):** compares the current velocity to a target velocity and outputs an acceleration. The three terms handle present error ($K_p$), accumulated past error ($K_i$), and anticipated error ($K_d$).
- **Lateral (Stanley):** combines two errors into a steering angle:

  $$\theta = \text{heading error} + \arctan\left(\frac{k \cdot \text{cross-track error}}{v}\right)$$

- **Look-ahead:** detects upcoming curves and lowers the target velocity before them, so the car is already slow when it reaches the turn.
- **Acceleration safeties:** the forward acceleration is capped, and the target velocity is lowered while turning, to keep net acceleration under the 12 m/s² limit.
- **Track wrap-around:** the centerline distance is taken modulo the track length so the controller keeps working when the lap loops back to the start.

### Design iterations

| Run | Observation | Change made |
| --- | ----------- | ----------- |
| 1 | Turns too slowly, doesn't account for the track looping around | Adjusted Stanley steering parameters |
| 2 | Lateral error correction not working properly | Added modulo for the track loop and fixed equation signs |
| 4 | Limited acceleration + slipping | Lowered target velocity, capped linear acceleration, shortened sim time for faster iteration |
| 5 | Limited acceleration | Implemented look-ahead to detect turns and raised the max speed |
| 7 | Slipping at the higher max speed | Slowed the target speed while turning |
| 8 | No longer slips | Final version |

## Controller 2: MPC (`main` branch)

**Idea:** At each step, predict the car's future with a model, then pick the control sequence that minimizes a cost over a short horizon. Because it looks ahead, it can detect corners and slow down early.

- **Model:** kinematic bicycle model (wheelbase 1.58 m) used to roll the car state forward over the horizon given a sequence of $[a, \dot\theta]$.
- **Cost function:** penalizes deviation of the predicted $x$ and $y$ position from the centerline, and penalizes net acceleration approaching the limit.
- **Optimizer:** `scipy.optimize.minimize` finds the control sequence with the lowest cost.
- **Target velocity:** constant 6.0 m/s.
- **Runtime optimizations:**
  - The optimizer is re-run every 0.1 s (every 10 simulator ticks) instead of every tick, and the latest control is held in between.
  - The previous solution is saved and used to warm-start the next optimization.
  - Short horizon, so each prediction stays accurate and cheap.

### Design iterations

| Run | Observation | Change made |
| --- | ----------- | ----------- |
| 1 | Car gets stuck at large turns; optimizer ran every 0.01 s with dt = 0.1 s | Fixed an `np.array` syntax issue, re-ran the optimizer every 10 ticks |
| 4 | Car slips on turns | Added the net-acceleration condition to the cost function |
| 6 | Car no longer slips | Final version |

## Comparison and Discussion

- **Speed:** PID + Stanley is faster mainly because its target speed adapts to the track (fast on straights, slower in turns), while the MPC currently uses a fixed 6.0 m/s everywhere. The comparison is therefore partly between a variable-speed and a constant-speed strategy, not purely between the two control methods.
- **Path following:** MPC stays much closer to the centerline because it plans over a horizon with an explicit model, whereas Stanley reacts to the current error only.
- **Runtime:** MPC is considerably more expensive to run (it solves an optimization problem each update), which is why the optimizer is only called every 0.1 s and warm-started. PID + Stanley is essentially free to evaluate.
- **Tuning:** PID + Stanley required careful tuning of its parameters to avoid slipping; the MPC's tuning mostly lives in the cost function weights.

## Safety

The two constraints are cone collisions and the 12 m/s² net acceleration limit. Neither controller provides a formal guarantee; the justification is as follows.

- **Acceleration limit:**
  - *PID + Stanley:* forward acceleration is capped, and the target speed is reduced before and during turns (via look-ahead), which bounds the lateral acceleration $v^2 \kappa$ in curves.
  - *MPC:* net acceleration is part of the cost function, so the optimizer is pushed away from trajectories that approach the limit. This is a **soft** constraint, not a hard one.
- **Cone collisions:** both controllers track the centerline, which sits between the cones, and the low RMSD values show they stay near it. Neither controller reasons about the car's polygon geometry directly.
- **Empirical evidence:** in the final runs of both controllers the net-acceleration plot stays under the 12 m/s² limit and the car completes the lap without hitting cones.
- **Approximations:** the MPC uses a kinematic bicycle model, which ignores tire slip and is most accurate at low speeds. Its predictions can degrade at higher speeds, which is part of why the target velocity is kept conservative.

## Planning / Setpoint Selection

- Both controllers use the provided `centerline` function as the reference path.
- **PID + Stanley:** the target velocity is set per-curve using the look-ahead: lower when a turn is detected ahead, higher on straights. The steering setpoint is derived from heading and cross-track error relative to the nearest centerline point.
- **MPC:** the reference is the centerline points over the prediction horizon, with a constant target speed of 6.0 m/s.

## Limitations and Future Work

- **Make the MPC target velocity adaptive**, inversely related to the curvature/turn angle ahead, so it can close the lap-time gap with PID + Stanley.
- **Add heading error to the MPC cost function** so the car needs fewer corrective adjustments.
- **Find a faster optimizer** (e.g. a CasADi/IPOPT formulation) so larger horizons can be searched in real time and the optimizer can run more often.
- **Hard constraints:** express the acceleration limit (and cone clearance) as hard constraints in the MPC rather than cost terms, to get a stronger safety claim.
- Results above come from a single simulation run per controller; repeating over several runs/initial conditions would give a more rigorous comparison.

---

# Original Project Description

## Implementation

Please write your implementation in the `controller` method of `main.py`. You may read or modify anything you want in `simulator.py` for development but make sure your code works with the original simulator class before submission.

Provided in `simulator.py` is the `Simulator` class, which has:
- some basic visualization utilities (`.plot()` and `.animate()`)
- the variable bounds (`.steering_limits`, `.lbu`, and `.ubu`)
- the car outline vertices (`.car_vertices`)
- `.get_results` to see how the simulation went
- `.run()` to run the simulation.
- a bunch of other things.

You can also get the centerline of the track, parameterized by distance (in meters), using the `centerline` function:
```
>>> help(centerline)
Help on vectorize in module numpy:

<lambda> = <numpy.vectorize object>
    get track centerline at distance `x` from the start.
    
    Args:
        x (float or array-like): distance along centerline to get.
    
    Returns:
        array: shape (2,) if `x` is a float or (N, 2) if `x` is an array-like of length N.
>>> 
```

In general, feel free to use any provided functions/properties that don't start with an underscore.

In order to run this simulation, you'll need to install `casadi`, `matplotlib`, and `numpy`.
All can be installed with `pip` (ie, `pip install casadi matplotlib numpy`)

We recommend you fork this repo and develop your code there (so you can keep history with git/github), but you do not need to. You can just clone this repo or download the .zip file and work locally.

### Other Options
If you don't want to run anything locally (if you don't have python, or there's something funny with your default C compiler, or any other reason), this code works in google colab and on the OCF

#### OCF

You can use the vscode remote ssh plugin to use vscode on the OCF's ssh server. Make an account and connect.
You can then clone the repo and work as normal. You may have to `pip install --upgrade matplotlib casadi`.
Viewing the animation likely won't work but you can save it to a file with `sim.animate(save=True)` and view that.

#### Colab

Just make a new notebook and add the following as the first cell:

```
!pip install casadi
!git clone git@github.com:FEBAutonomous/control-recruitment-project.git
```

Then you can copy the contents of `main.py` in: 

```python
import numpy as np
from simulator import Simulator, centerline

sim = Simulator()

def controller(x):
    """
    <docstring excluded for brevity>
    """
    ...

sim.set_controller(controller)
sim.run()
sim.animate()
sim.plot()
```

I'm not sure if `sim.animate()` will work in colab, but if it doesn't, you can just pass `sim.animate(save=True)` and look at the resulting gif.



## Presentation & Submission

When you present your project, you will have roughly 10-15 minutes to showcase everything you've done (please do not show us anything not directly related to this project). The goal is to show:
- *why* you did what you did
    - how you made sure your controller is safe (won't hit any cones or exceed the acceleration limits)
    - what things you optimized for & why you think your controller is the right choice given those priorities
- what you learned
- what problems you encountered and how you solved them

Whatever medium you think is best for this is fine; we're not particularly concerned about your graphic design or presentation skills beyond what is needed to communicate the core ideas here.

You will also submit a zip file of your finalized code.

## Resources
outside of [office hours](https://docs.google.com/spreadsheets/d/1B-L8bMBI9LduR22nH3wqY7b9pkvPdJxPRgXONi-lw7A/edit?gid=1214868707#gid=1214868707), here are a couple resources to give various bits of background on controls:

- The Matlab control videos provide a very good introduction to the idea of control and control theory. 
  - [control intro](https://youtu.be/lBC1nEq0_nk?si=m6OHT0HWrKCxY3qO)
  - [PID controller](https://www.youtube.com/watch?v=wkfEZmsQqiA)
  - [LQR controller](https://www.youtube.com/watch?v=E_RDCFOlJx4)
  - [intro to state space](https://www.youtube.com/watch?v=hpeKrMG-WP0)
  - [practical controls](https://www.youtube.com/watch?v=ApMz1-MK9IQ)
- Steve Brunton's [control bootcamp](https://youtube.com/playlist?list=PLMrJAkhIeNNR20Mz-VpzgfQs5zrYi085m&si=FHHTSASSBPVFrT2r) is very good for getting the mathematical foundations of control theory. It's a very long playlist and I don't recommend watching all of it (because it gets way more advanced that you need for this), but if you watch videos 1-6 as well as 12 and 13, it should really help you understand any control literature you read.
- [Intro to Robot Motion: Theory, Algorithms, and Implementations](https://reid.xz.ax/swbible) is way too long and in depth, but appendix J is a good primer on linear control.
- [Purdue SigBots](https://wiki.purduesigbots.com/software/control-algorithms) has a nice wiki.
- [WPIlib](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/index.html) may be familiar to you and has a good controls primer.


## Deliverables/Completion Criteria

Here's what we're looking for, more concretely:

Here, "controller" just refers to your entire solution, not just the control portion (ie, distinct planners or dynamics models or whatever count as distinct controllers).
- Design your controller to optimize for lap time subject to the net acceleration and cone collision constraints. You may add additional constraints (like implementation complexity, runtime, etc) as you see fit. All justification for design decisions should be tied back to these goals and constraints.
- Implement at least one controller which can complete a lap without exceeding the net acceleration limits or hitting any cones.
- Compare that controller in some rigorous way to another.
- Provide some claim of safety (with respect to the aforementioned acceleration and cone collision constraints) for your controller. Does not need to be a fully valid proof (ie, can use approximations like linearization or convexification), but any such approximations should be stated and well motivated. (really this criteria is just 'provide some justification for why your controller shouldn't violate any of the constraints')
- Understand the math behind all implemented controllers enough to be able to provide first principles (or at least quantitative data-driven) reasoning for why you chose the one you did.
- Provide reasoning for how setpoints are chosen for the controller (ie, provide motivation for how planning was done)
