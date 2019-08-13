Welcome to the motorControl wiki!

This repository implements an optimal control framework for creating generative simulations of human movements.


## Included scripts:
**main_reach.m:** script for simulating a single reach by defining a model based on subject parameters and a reference point or posture

**main_workspace.m:** script that generates a plot of the workspace for a given model based on subject parameters


## Included functions:
**control.m:** function for determining the near-optimal model predictive control inputs for the included models

**plant.m:** function for integrating model dynamics forward in time by one time step

**sense.m:** determines sensory information (eg. proprioceptive information) from the model arm and estimates the state of the arm accounting for sensory delays with an unscented Kalman filter


## Included models:
**2 Degree-of-freedom planar arm model:** this class contains methods for simulating an RR robotic arm with dynamic properties (mass, inertia, damping, torque limits, etc.) scaled to subject properties (mass and height)

**4 Degree-of-freedom 3-dimensional arm model:** this class contains methods for simulating an RRRR robotic arm with dynamic properties (mass, inertia, damping, torque limits, etc.) scaled to subject properties (mass and height) [Under construction]


***

# Getting started
## Installation
This software relies on a couple of other packages to solve MPC problems and plot results.  In order to run the code as developed, you will need to install these packages.

### [MPT3 toolbox](http://people.ee.ethz.ch/~mpt/3/) 
This toolbox helps to easily formulate and solve linear MPC problems.  The code for this toolbox is included in the include folder in the repository and can be installed by running the function, motorControl/MPC/include/install_mpt3.m.

### [Export Figure](https://www.mathworks.com/matlabcentral/fileexchange/23629-export-fig)
This toolbox exports figures nicely to a number of vector and bitmap formats.

# Running 


# More information
We published a short conference paper that describes this project in more detail and presents some preliminary results in the 2017 IEEE [International Conference on Rehabilitation Robotics](https://ieeexplore.ieee.org/xpl/conhome/8001594/proceeding).  The paper is posted [here](https://ieeexplore.ieee.org/abstract/document/8009217).  If you do not have access to the IEEE version, a free version is hosted by [bioRxiv](https://www.biorxiv.org/), [here](https://www.biorxiv.org/content/10.1101/139857v1).