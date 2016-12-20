Welcome to the motorControl wiki!

This repository implements an optimal control framework for creating generative simulations of human movements.


## Included scripts:
**main_reach.m:** script for simulating a single reach by defining a model based on subject parameters and a reference point or posture

**main_workspace.m:** script that generates a plot of the workspace for a given model based on subject parameters

**main_forceEnv.m:** script for computing the envelope of maximum forces exertable by the model arm at a given posture


## Included methods:
**control.m:** function for determining the near-optimal model predictive control inputs for the included models

**plant.m:** function for integrating model dynamics forward in time by one time step

**sense.m:** determines sensory information (eg. proprioceptive information) from the model arm and estimates the state of the arm accounting for sensory delays with an unscented Kalman filter


## Included models:
**2 Degree-of-freedom planar arm model:** this class contains methods for simulating an RR robotic arm with dynamic properties (mass, inertia, damping, torque limits, etc.) scaled to subject properties (mass and height)

**4 Degree-of-freedom 3-dimensional arm model:** this class contains methods for simulating an RRRR robotic arm with dynamic properties (mass, inertia, damping, torque limits, etc.) scaled to subject properties (mass and height) [Under construction]