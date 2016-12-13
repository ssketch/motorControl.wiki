# Model predictive control
*E = mc<sup>2</sup>*

In the MPC framework, control at each time step is calculated by minimizing a cost function, *J*, subject to the system dynamics and state/control constraints. Previous work in the motor control field indicates that reaching tasks may follow a minimum jerk trajectory \citep{Flash1985} and that human movements in general minimize effort (frequently approximated as a sum of squared muscle activation or control effort) \citep{Crowninshield1981}. In practice, these terms need to be combined with another term that encourages task accomplishment (e.g., distance from a desired target). Our minimization problem is therefore
\begin{alignat*}{3}
  \textup{min} \: \: \: &J = \sum_{i=t}^{t+N} \overrightarrow{x}_{i}^{T}W_{x}\overrightarrow{x}_{i} + \overrightarrow{\tau}_{i}^{T}W_{\tau}\overrightarrow{\tau}_{i} \\
  \textup{s.t.} \: \: &\overrightarrow{x}_{i+1} = A\overrightarrow{x}_{i} + B\overrightarrow{\tau}_{t} + \overrightarrow{c} \\

  &\overrightarrow{x}_{min} \leq \overrightarrow{x}_{i} \leq \overrightarrow{x}_{max} \\
  &\overrightarrow{\tau}_{min} \leq \overrightarrow{\tau}_{i} \leq \overrightarrow{\tau}_{max}
\end{alignat*}
where $W_{x}$ and $W_{\tau}$ are weighting matrices. As is evident from the dynamic constraint, to perform this optimization with the MPC functions defined by the Multi-Parametric Toolbox (MPT, \citealt{Herceg2013}), dynamics must be linearized (in this case, made affine) about the current state and control. Note that the linear approximation is only reasonable for $i$ ``close'' to $t$, which we assume to hold over the finite horizon. State and control constraints are biologically inspired by joint limits (estimated) and muscle limitations collected from the literature \citep{Chadwick2014,VanDijk1978}.

## Joint Control

## Task-space control

## Force control
