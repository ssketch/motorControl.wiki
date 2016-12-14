# Model predictive control

In the MPC framework, control at each time step is calculated by minimizing a cost function, *J*, subject to the system dynamics and state/control constraints. Previous work in the motor control field indicates that reaching tasks may follow a minimum jerk trajectory [(Flash and Hogan, 1985)](http://www.jneurosci.org/content/5/7/1688.short) and that human movements in general minimize effort (frequently approximated as a sum of squared muscle activation or control effort) [(Crowninsheild and Brand, 1981)](http://www.sciencedirect.com/science/article/pii/002192908190035X). In practice, these terms need to be combined with another term that encourages task accomplishment (e.g., distance from a desired target). Our minimization problem is therefore

<a href="https://www.codecogs.com/eqnedit.php?latex=u^*&space;=&space;argmin&space;\sum_{i=t}^{t&plus;N}&space;\overrightarrow{y}_{i}^{T}Q\overrightarrow{y}_{i}&space;&plus;&space;\overrightarrow{u}_{i}^{T}R\overrightarrow{u}_{i}&space;\\" target="_blank"><img src="https://latex.codecogs.com/gif.latex?u^*&space;=&space;argmin&space;\sum_{i=t}^{t&plus;N}&space;\overrightarrow{y}_{i}^{T}Q\overrightarrow{y}_{i}&space;&plus;&space;\overrightarrow{u}_{i}^{T}R\overrightarrow{u}_{i}&space;\\" title="u^* = argmin \sum_{i=t}^{t+N} \overrightarrow{y}_{i}^{T}Q\overrightarrow{y}_{i} + \overrightarrow{u}_{i}^{T}R\overrightarrow{u}_{i} \\" /></a>

Subject to the constraints:

<a href="https://www.codecogs.com/eqnedit.php?latex=\\&space;\overrightarrow{x}_{i&plus;1}&space;=&space;A\overrightarrow{x}_{i}&space;&plus;&space;B\overrightarrow{\tau}_{t}&space;&plus;&space;\overrightarrow{f}&space;\\&space;\overrightarrow{y}&space;=&space;C&space;\overrightarrow{x_t}&space;&plus;&space;D&space;\overrightarrow{u_t}&space;&plus;&space;\overrightarrow{g}&space;\\&space;\overrightarrow{x}_{min}&space;\leq&space;\overrightarrow{x}_{i}&space;\leq&space;\overrightarrow{x}_{max}&space;\\&space;\overrightarrow{\tau}_{min}&space;\leq&space;\overrightarrow{\tau}_{i}&space;\leq&space;\overrightarrow{\tau}_{max}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?\\&space;\overrightarrow{x}_{i&plus;1}&space;=&space;A\overrightarrow{x}_{i}&space;&plus;&space;B\overrightarrow{\tau}_{t}&space;&plus;&space;\overrightarrow{f}&space;\\&space;\overrightarrow{y}&space;=&space;C&space;\overrightarrow{x_t}&space;&plus;&space;D&space;\overrightarrow{u_t}&space;&plus;&space;\overrightarrow{g}&space;\\&space;\overrightarrow{x}_{min}&space;\leq&space;\overrightarrow{x}_{i}&space;\leq&space;\overrightarrow{x}_{max}&space;\\&space;\overrightarrow{\tau}_{min}&space;\leq&space;\overrightarrow{\tau}_{i}&space;\leq&space;\overrightarrow{\tau}_{max}" title="\\ \overrightarrow{x}_{i+1} = A\overrightarrow{x}_{i} + B\overrightarrow{\tau}_{t} + \overrightarrow{f} \\ \overrightarrow{y} = C \overrightarrow{x_t} + D \overrightarrow{u_t} + \overrightarrow{g} \\ \overrightarrow{x}_{min} \leq \overrightarrow{x}_{i} \leq \overrightarrow{x}_{max} \\ \overrightarrow{\tau}_{min} \leq \overrightarrow{\tau}_{i} \leq \overrightarrow{\tau}_{max}" /></a>

where *W<sub>x</sub>* and *W<sub>&tau;</sub>* are weighting matrices. As is evident from the dynamic constraint, to perform this optimization with the MPC functions defined by the Multi-Parametric Toolbox (MPT, [Herceg et al., 2013](https://infoscience.epfl.ch/record/186265/files/mpt3_ecc2013_final.pdf)), dynamics must be linearized (in this case, made affine) about the current state and control. Note that the linear approximation is only reasonable for *i* "close" to *t*, which we assume to hold over the finite horizon. State and control constraints are biologically inspired by joint limits (estimated) and muscle limitations collected from the literature ([Chadwick et al., 2014](http://ieeexplore.ieee.org/document/4633670/), [van Dijk, 1978](http://link.springer.com/article/10.1007/BF00337354)).


### Joint Control

<a href="https://www.codecogs.com/eqnedit.php?latex=C&space;=&space;I" target="_blank"><img src="https://latex.codecogs.com/gif.latex?C&space;=&space;I" title="C = I" /></a>

<a href="https://www.codecogs.com/eqnedit.php?latex=D&space;=&space;0" target="_blank"><img src="https://latex.codecogs.com/gif.latex?D&space;=&space;0" title="D = 0" /></a>

<a href="https://www.codecogs.com/eqnedit.php?latex=g&space;=&space;\overrightarrow{0}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?g&space;=&space;\overrightarrow{0}" title="g = \overrightarrow{0}" /></a>


### Task-space control
Control can sometimes be made more intuitive by specifying the reference in task space and allowing the controller to do the transformation to the joint space for us.  We accomplish an approximation of task-space control by linearizing the nonlinear forward kinematics function, which relates joint angles to the task space, about the current state.

<a href="https://www.codecogs.com/eqnedit.php?latex=y&space;=&space;g(x)&space;\approx&space;C&space;\overrightarrow{x_t}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?y&space;=&space;g(x)&space;\approx&space;C&space;\overrightarrow{x_t}" title="y = g(x) \approx C \overrightarrow{x_t}" /></a>

<a href="https://www.codecogs.com/eqnedit.php?latex=D&space;=&space;0,&space;g&space;=&space;\overrightarrow{0}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?D&space;=&space;0,&space;g&space;=&space;\overrightarrow{0}" title="D = 0, g = \overrightarrow{0}" /></a>


### Force control