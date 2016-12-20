The human arm, constrained to operate in the transverse plane intersecting the shoulder joint, can be approximated by an RR robotic arm.  A RR planar robotic arm is implemented in this project as a Matlab object.

<img src="https://writelatex.s3.amazonaws.com/mccnxvvxcqfx/att/figs/2DOFArm.png" width="500">


## Model Kinematics

Forward kinematics:

<a href="https://www.codecogs.com/eqnedit.php?latex=y_{shoulder}&space;=&space;\begin{bmatrix}&space;0&space;\\&space;0&space;\end{bmatrix}&space;\\&space;y_{elbow}&space;=&space;y_{shoulder}&space;&plus;&space;\begin{bmatrix}&space;L_1&space;cos(\theta_1)&space;\\&space;L_1&space;sin(\theta_1)&space;\end{bmatrix}&space;\\&space;y_{hand}&space;=&space;y_{elbow}&space;&plus;&space;\begin{bmatrix}&space;L_2&space;cos(\theta_1&space;&plus;&space;\theta_2)&space;\\&space;L_2&space;sin(\theta_1&space;&plus;&space;\theta_2)&space;\end{bmatrix}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?y_{shoulder}&space;=&space;\begin{bmatrix}&space;0&space;\\&space;0&space;\end{bmatrix}&space;\\&space;y_{elbow}&space;=&space;y_{shoulder}&space;&plus;&space;\begin{bmatrix}&space;L_1&space;cos(\theta_1)&space;\\&space;L_1&space;sin(\theta_1)&space;\end{bmatrix}&space;\\&space;y_{hand}&space;=&space;y_{elbow}&space;&plus;&space;\begin{bmatrix}&space;L_2&space;cos(\theta_1&space;&plus;&space;\theta_2)&space;\\&space;L_2&space;sin(\theta_1&space;&plus;&space;\theta_2)&space;\end{bmatrix}" title="y_{shoulder} = \begin{bmatrix} 0 \\ 0 \end{bmatrix} \\ y_{elbow} = y_{shoulder} + \begin{bmatrix} L_1 cos(\theta_1) \\ L_1 sin(\theta_1) \end{bmatrix} \\ y_{hand} = y_{elbow} + \begin{bmatrix} L_2 cos(\theta_1 + \theta_2) \\ L_2 sin(\theta_1 + \theta_2) \end{bmatrix}" /></a>

Jacobian:

<a href="https://www.codecogs.com/eqnedit.php?latex=&J&space;&&=&space;\begin{bmatrix}&space;J_{11}&space;&&space;J_{12}&space;\\&space;J_{21}&space;&&space;J_{22}&space;\end{bmatrix}&space;\\&space;\\&space;&J_{11}&space;&&=&space;-L_{1}\sin\theta_{1}&space;-&space;L_{2}\sin(\theta_{1}&plus;\theta_{2})&space;\\&space;&J_{12}&space;&&=&space;-L_{2}\sin(\theta_{1}&plus;\theta_{2})&space;\\&space;&J_{21}&space;&&=&space;L_{1}\cos\theta_{1}&space;&plus;&space;L_{2}\cos(\theta_{1}&plus;\theta_{2})&space;\\&space;&J_{22}&space;&&=&space;L_{2}\cos(\theta_{1}&plus;\theta_{2})" target="_blank"><img src="https://latex.codecogs.com/gif.latex?&J&space;&&=&space;\begin{bmatrix}&space;J_{11}&space;&&space;J_{12}&space;\\&space;J_{21}&space;&&space;J_{22}&space;\end{bmatrix}&space;\\&space;\\&space;&J_{11}&space;&&=&space;-L_{1}\sin\theta_{1}&space;-&space;L_{2}\sin(\theta_{1}&plus;\theta_{2})&space;\\&space;&J_{12}&space;&&=&space;-L_{2}\sin(\theta_{1}&plus;\theta_{2})&space;\\&space;&J_{21}&space;&&=&space;L_{1}\cos\theta_{1}&space;&plus;&space;L_{2}\cos(\theta_{1}&plus;\theta_{2})&space;\\&space;&J_{22}&space;&&=&space;L_{2}\cos(\theta_{1}&plus;\theta_{2})" title="&J &&= \begin{bmatrix} J_{11} & J_{12} \\ J_{21} & J_{22} \end{bmatrix} \\ \\ &J_{11} &&= -L_{1}\sin\theta_{1} - L_{2}\sin(\theta_{1}+\theta_{2}) \\ &J_{12} &&= -L_{2}\sin(\theta_{1}+\theta_{2}) \\ &J_{21} &&= L_{1}\cos\theta_{1} + L_{2}\cos(\theta_{1}+\theta_{2}) \\ &J_{22} &&= L_{2}\cos(\theta_{1}+\theta_{2})" /></a>

## Model dynamics
The equations of motion relating joint torques and the current state to the resulting motions are given by the equation:

<a href="https://www.codecogs.com/eqnedit.php?latex=\overrightarrow{\dot{x}}&space;=&space;\begin{bmatrix}&space;\dot{\overrightarrow{\theta}}&space;\\&space;M^{-1}(u-V-G-B)&space;\end{bmatrix}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?\overrightarrow{\dot{x}}&space;=&space;\begin{bmatrix}&space;\dot{\overrightarrow{\theta}}&space;\\&space;M^{-1}(u-V-G-B)&space;\end{bmatrix}" title="\overrightarrow{\dot{x}} = \begin{bmatrix} \dot{\overrightarrow{\theta}} \\ M^{-1}(u-V-G-B) \end{bmatrix}" /></a>


Mass matrix, M:

<a href="https://www.codecogs.com/eqnedit.php?latex=&M&space;&&=&space;\begin{bmatrix}&space;M_{11}&space;&&space;M_{12}&space;\\&space;M_{21}&space;&&space;M_{22}&space;\end{bmatrix}&space;\\&space;\\&space;&M_{11}&space;&&=&space;I_{1}&space;&plus;&space;m_{1}{L_{c1}}^{2}&space;&plus;&space;I_{2}&space;&plus;&space;m_{2}({L_{1}}^{2}&space;&plus;&space;{L_{c2}}^{2})&space;&plus;&space;2&space;m_{2}L_{1}L_{c2}\cos\theta_{2}&space;\\&space;&M_{12}&space;&&=&space;I_{2}&space;&plus;&space;m_{2}{L_{c2}}^{2}&space;&plus;&space;m_{2}L_{1}L_{c2}\cos\theta_{2}&space;\\&space;&M_{21}&space;&&=&space;M_{12}&space;\\&space;&M_{22}&space;&&=&space;I_{2}&space;&plus;&space;m_{2}{L_{c2}}^{2}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?&M&space;&&=&space;\begin{bmatrix}&space;M_{11}&space;&&space;M_{12}&space;\\&space;M_{21}&space;&&space;M_{22}&space;\end{bmatrix}&space;\\&space;\\&space;&M_{11}&space;&&=&space;I_{1}&space;&plus;&space;m_{1}{L_{c1}}^{2}&space;&plus;&space;I_{2}&space;&plus;&space;m_{2}({L_{1}}^{2}&space;&plus;&space;{L_{c2}}^{2})&space;&plus;&space;2&space;m_{2}L_{1}L_{c2}\cos\theta_{2}&space;\\&space;&M_{12}&space;&&=&space;I_{2}&space;&plus;&space;m_{2}{L_{c2}}^{2}&space;&plus;&space;m_{2}L_{1}L_{c2}\cos\theta_{2}&space;\\&space;&M_{21}&space;&&=&space;M_{12}&space;\\&space;&M_{22}&space;&&=&space;I_{2}&space;&plus;&space;m_{2}{L_{c2}}^{2}" title="&M &&= \begin{bmatrix} M_{11} & M_{12} \\ M_{21} & M_{22} \end{bmatrix} \\ \\ &M_{11} &&= I_{1} + m_{1}{L_{c1}}^{2} + I_{2} + m_{2}({L_{1}}^{2} + {L_{c2}}^{2}) + 2 m_{2}L_{1}L_{c2}\cos\theta_{2} \\ &M_{12} &&= I_{2} + m_{2}{L_{c2}}^{2} + m_{2}L_{1}L_{c2}\cos\theta_{2} \\ &M_{21} &&= M_{12} \\ &M_{22} &&= I_{2} + m_{2}{L_{c2}}^{2}" /></a>


Coriolis and centrifugal forces, V:

<a href="https://www.codecogs.com/eqnedit.php?latex=&V&space;&&=&space;\begin{bmatrix}&space;V_{1}&space;\\&space;V_{2}&space;\end{bmatrix}&space;\\&space;\\&space;&V_{1}&space;&&=&space;-m_{2}L_{1}L_{c2}(2{\dot\theta_{1}}{\dot\theta_{2}}&space;&plus;&space;{\dot\theta_{2}}^{2})\sin\theta_{2}\\&space;&V_{2}&space;&&=&space;m_{2}L_{1}L_{c2}{\dot\theta_{2}}^{2}\sin\theta_{2}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?&V&space;&&=&space;\begin{bmatrix}&space;V_{1}&space;\\&space;V_{2}&space;\end{bmatrix}&space;\\&space;\\&space;&V_{1}&space;&&=&space;-m_{2}L_{1}L_{c2}(2{\dot\theta_{1}}{\dot\theta_{2}}&space;&plus;&space;{\dot\theta_{2}}^{2})\sin\theta_{2}\\&space;&V_{2}&space;&&=&space;m_{2}L_{1}L_{c2}{\dot\theta_{2}}^{2}\sin\theta_{2}" title="&V &&= \begin{bmatrix} V_{1} \\ V_{2} \end{bmatrix} \\ \\ &V_{1} &&= -m_{2}L_{1}L_{c2}(2{\dot\theta_{1}}{\dot\theta_{2}} + {\dot\theta_{2}}^{2})\sin\theta_{2}\\ &V_{2} &&= m_{2}L_{1}L_{c2}{\dot\theta_{2}}^{2}\sin\theta_{2}" /></a>


Gravity, G:

<a href="https://www.codecogs.com/eqnedit.php?latex=G&space;=&space;\begin{bmatrix}&space;0&space;\\&space;0&space;\end{bmatrix}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?G&space;=&space;\begin{bmatrix}&space;0&space;\\&space;0&space;\end{bmatrix}" title="G = \begin{bmatrix} 0 \\ 0 \end{bmatrix}" /></a>

Damping, B:  (Note: I think the code has something different than this, I'll check soon)

<a href="https://www.codecogs.com/eqnedit.php?latex=B&space;=&space;\begin{bmatrix}&space;b_{1}&space;&&space;0&space;\\&space;0&space;&&space;b_{2}&space;\end{bmatrix}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?B&space;=&space;\begin{bmatrix}&space;b_{1}&space;&&space;0&space;\\&space;0&space;&&space;b_{2}&space;\end{bmatrix}" title="B = \begin{bmatrix} b_{1} & 0 \\ 0 & b_{2} \end{bmatrix}" /></a>
