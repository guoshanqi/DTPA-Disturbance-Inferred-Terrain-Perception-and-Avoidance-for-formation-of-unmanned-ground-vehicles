# Follower-based exponential memory controller

`leader_control` now consumes all follower observations from the first time
step. The active controller no longer calls the disturbance event recorder
and has no event IDs, completion timers, spatial segmentation, or event
freezing mechanism.

```matlab
[v_cmd, memory, qp_info] = leader_control( ...
    leader_pos, p_ref, obs_pos, obs_d, obs_ids, ...
    gamma, lambda, v_nom, manual_mode, current_time, ...
    obs_heading, offset_length);
```

`obs_pos` and `obs_d` are 2-by-N arrays. `obs_ids` supplies one unique positive
follower ID per column. The IDs must remain stable when columns are reordered.
`obs_heading` contains current headings in radians in that same order;
headings are required when follower observations are supplied. `offset_length`
defaults to 0.01 m; `main.m` explicitly passes its look-ahead offset `l`.
The previous `obs_b` and `obs_u` arguments and numeric event-array output have
been removed. Historical experiment scripts using the old interface need
their call sites updated before reuse.

## Current-sample benchmark

`main.m` selects the controller with `USE_BENCHMARK`: true calls the separate
`leader_control_ref.m`; false calls `leader_control.m`, which has no benchmark
argument, branch or metadata. The current default is true.

The reference controller accepts current offset-point positions, raw estimated
disturbance, headings and held actuator commands `obs_vw`. It uses only current samples with magnitude at least
0.01; no exponential memory, event records or frozen history is used.

For q=x_l-x_i, rho=norm(d_hat), it enforces:
- hard h0=q'*q-l^2, with RHS 2*q'*x_i_dot-gamma_0*h0;
- soft h1=h0-k*rho, with RHS 2*q'*x_i_dot+k*rho_dot-gamma_1*h1,
  relaxed by the nonnegative shared slack.

Here x_i_dot=B(theta)*obs_vw+d_hat. As requested, rho_dot is now prescribed
as RHO_DOT_FIXED=1 in leader_control_ref.m, rather than numerically differentiated.
The main loop supplies the previously executed actuator commands with current
headings.
It converts body positions to offset-point positions for consistency with B.
The minimum safety distance is included in both barriers. Both controllers
retain the velocity-change penalty and heading-based actuator bounds.

## Exponential-memory method

Each follower has one state `c`, `g`, with

- `rho = norm(d_hat_i)` and the current user-selected rate
  `a = a_max*atan((2*rho/d_max)^p)`;
- `c_dot = a*(x_i-c)` and `g_dot = a*(rho-g)`;
- `g` starts at zero; when its CBF first qualifies (`g>0.005`) with a valid
  current position, set `c=x_i` once and retain/update this center afterward;
- the same exact exponential coefficient for both states;
- the previous held observation propagated to the current timestamp before
  accepting the new observation.

Each follower contributes a CBF whenever its stored magnitude exceeds
`memory_settings.cbf_g_threshold=0.005` and its center has been initialized.
The threshold is shared by center initialization and QP-row selection.
Current `rho` need not be positive. If no follower qualifies, the QP retains
only nominal-velocity tracking and the input bounds.
In memory mode, `rho=0` gives `a=0`, so `c` and `g` hold their values and the
remembered CBF remains active when `g>0.005`. Missing current observations also
retain the historical CBF. A first nonzero sample can still have `g=0` because
the filter propagates previous held inputs before accepting the new sample;
its CBF activates after propagation makes `g` exceed the threshold. At first
activation the center jumps to the current follower position and `center_dot`
is recomputed from that center (zero at initialization). `g` is not reset.
If the threshold is crossed while the current position is missing, defer
initialization/activation until a valid position arrives. `center_initialized`
stays true afterward, including if `g` drops below the threshold and rises
again; only a new simulation/reset clears it. The benchmark remains stateless,
with `g=rho` for the currently selected samples only.

The barriers are `h0=norm(x_l-c)^2-l^2` and `h1=h0-k*g`.
Current settings are `a_max=1`, `d_max=0.2`, `p=1`, `k=13`, `l=0.2`.
The user-selected arctangent rate is retained; `rho=0` gives
`a=0`. Both center/magnitude derivatives and the CBF use this same rate.
The main script passes `gamma=1` and `v_nom=0.1 m/s`. `lambda` remains in the
function signature and now sets the soft CLF decay rate in leader_control.
CBF-row diagnostics describe only active
followers. `cbf_follower_ids` and `cbf_memory_indices` map those rows to IDs and
the full returned memory state. Memory diagnostics (`centers`, `g`, `memory_rho`)
still include all retained followers.

## Hard basic safety and soft extra avoidance QP

In `leader_control`, the decision is `[u_x;u_y;delta;s_clf]`, with one shared
nonnegative CBF slack and an independent nonnegative CLF slack. The objective is
`0.5*norm(u-u_nom)^2+0.5*w*delta^2+0.5*eta*norm(u-u_previous)^2+0.5*w_clf*s_clf^2`, using the goal-directed nominal
velocity. The current settings are `gamma_0=gamma_1=gamma` and `w=10`.
`VELOCITY_CHANGE_WEIGHT=1` currently sets eta, retained at the user's request.
The previous velocity is the actual last
returned command, including fallback or manual commands, and starts at zero.
Clearing `leader_control` or rolling simulation time backward resets it.
The quadratic coefficients are `H=diag([1+eta,1+eta,w,w_clf])` and
`f=[-u_nom-eta*u_previous;0;0]`. This adds a soft smoothing preference, not a hard
acceleration limit; all existing CBF and actuator-input constraints are retained.
`previous_velocity`, `velocity_change`, and `velocity_change_weight` expose
the smoothing state in `qp_info`. Manual mode bypasses the QP objective.
In earlier comparisons before adding CLF, evaluating temporal
differences `diff(u,1,2)` over the first four seconds after follower 3's CBF
activation gave maximum per-step changes 0.216831, 0.046745 and 0.012720 m/s
for eta=10,100,500 respectively. RMS changes were 0.014527, 0.005716 and
0.001609 m/s. All three short runs had zero QP fallbacks and zero hard/input
residuals. Eta=500 improves smoothing but delays first activation from 5.35 s
to 9.48 s because of the slower initial acceleration; it is not a hard slew limit.

- Hard: `2*q'*u >= 2*q'*c_dot-gamma_0*h0`.
- Soft: `2*q'*u+delta >= 2*q'*c_dot+k*g_dot-gamma_1*h1`.
- Bounds: `actuator_min<=inverse_B(theta_ref)*u<=actuator_max`, `delta>=0`, with
  `actuator_min=[0;-2.5]`, `actuator_max=[0.15;2.5]`; world x velocity can still be negative depending on heading.

The soft CLF row is `e'*u-s_clf<=e'*v_ref-lambda*V`, where
`e=x_l-p_ref`, `V=0.5*e'*e`, and `CLF_WEIGHT=10` penalizes relaxation.
It is included even when there are no active CBF rows. A nonzero slack permits
violation of the desired decay rate; strict convergence is not guaranteed.
The standalone benchmark remains a separate three-variable QP.
Automatic mode returns the optimizer output directly,
without a subsequent norm clamp. `v_nom=0.1` sets the nominal goal speed, not
an extra Cartesian input bound. Manual mode retains its existing norm clamp
and bypasses the QP constraints. `quadprog` solves the four-variable memory-method QP.
For an offset point with offset ell,
`q_dot = [cos(theta),-ell*sin(theta);sin(theta),ell*cos(theta)]*[v;omega]+d`.
At fixed heading, v/omega box bounds map to a rotated rectangle in Cartesian
command space. The input rows are `[inverse_B; -inverse_B]*u <= [actuator_max;-actuator_min]`.
At theta=0 and ell=0.01 this is `0<=u_x<=0.15`, `|u_y|<=0.025`; at theta=pi/2
the world axes exchange roles. The active `controller_my` actuator clip now
also uses linear velocity [0,0.15] and angular velocity [-2.5,2.5].

Reference selection and actuator bounds now live directly in `leader_control.m`.
There is no separate heading-selection function. On every call, use
`index=find(vecnorm(obs_d,2,1)==0,1)` in the supplied column order, then read
`theta=obs_heading(index)`. This uses exact zero, not the old 0.001 threshold.
If there is no zero-disturbance column, reuse the previous column index and
read that column's current heading. The first-call default is index 1; a shorter
observation list clips the previous index to its new length. With no observations,
hold the previous heading (zero at startup). Time rollback resets the index.
`main.m` supplies all follower headings in fixed follower order each step.

`input_constraints` reports the selected ID, heading, current rho, selection
column index and inverse mapping. `reference_vw` is the mapped leader command.
`input_A`, `input_b`, and `max_input_violation` describe the four actuator-input
rows. `u_min/u_max` are only the implied world-axis bounding box for diagnostics.
The selection uses a single follower's heading and the leader reference only;
it does not include follower feedback/compensation offsets or impose constraints
for every follower. Actual feedback-plus-feedforward commands retain their
separate actuator clipping in `controller_my`.
`main.m` logs reference IDs, current headings, eligibility, and mapped commands.

The earlier 102-second run with the external reference selector, k=3 and
l=0.5*sqrt(2), in `tmp/follower_memory_refactor/heading_actuator_simulation.mat`
had 10,200 successful QPs with zero hard/input residual. Maximum mapped reference
linear/angular commands were 0.15 and 2.5; actual clipped follower commands had
the same maxima. The final leader goal error was 0.059820 m. References used IDs
1 and 3, with six reference switches; 143 steps used the previous reference
because no currently undisturbed candidate was available. Euclidean speed
reached 0.152069 m/s, consistent with the actuator rectangle rather than a
separate circular limit. These sampled results are not a continuous-time
safety guarantee.
Hard infeasibility still invokes the zero-input fallback and is reported,
without claiming that the fallback satisfies basic safety.

`soft_cbf_slack` is the optimized delta; `soft_cbf_deficit` is the extra barrier
violation before relaxation. `max_soft_cbf_violation` includes delta.
`max_hard_cbf_violation` and `max_input_violation` report the hard residuals.
The legacy `cbf_A`, `cbf_b`, and `max_cbf_violation` now refer to the hard basic
barrier. `h` remains an alias of `h1`, and `cbf_terms` remains the equivalent
five-term extra-barrier expansion. CLF diagnostics expose `clf_A`, `clf_b`, `clf_slack`, `clf_deficit`,
`max_clf_violation`, `clf_value`, and `clf_derivative` in `leader_control`.
`main.m` records these residuals, delta, and the minimum active h0.

The previous box-bounded, k=80, w=100 102-second run in
`tmp/follower_memory_refactor/hard_soft_qp_simulation.mat`
had 10,200 successful QPs, zero hard-constraint residual, maximum relaxed-soft
residual `1.23e-11`, and maximum input residual `9.75e-12`. Maximum component
speed was 0.1 m/s and Euclidean speed was 0.141421 m/s. The largest delta was
10.346717. The goal error at 102 seconds was 1.786120 m, so the goal was not
reached during that run. The minimum activation-time h0 was -0.019419: basic
safety did not hold at activation despite feasible derivative constraints.
These are sampled simulation results, not a continuous-time safety guarantee.
The plot is `hard_soft_qp_results.png` in the same experiment directory.

## Current activation-time initialization

Initially `g_i=0` and no CBF is active. Before activation, a preliminary center
may propagate from zero but is not used in a CBF. When follower i first
qualifies, initialize its center to its position at that controller timestamp.
Subsequent center updates follow the exponential model without repeated resets.

The earlier 12-second reproduction with the tangent rate and old CBF/CLF QP
activated follower 3 at 5.24 s,
with its center equal to its current position `(2.004687, 2.500000)` and leader
command `(0.016217, -0.098676)` m/s. The initial upward turn is absent and all
1,200 QPs succeed. This does not assert post-clamp CBF safety; the activation
barrier is already negative and post-clamp constraint violations remain.

## Historical zero-center simulation

The earlier 102-second simulation, with all memory CBFs always active and the
previous rational rate with
`a_max=0.5` and `rho_c=0.05`, had four CBFs in every one of 10,200
controller steps, with no QP failures. The maximum returned speed was
0.1 m/s, and the final target distance was approximately 0.026280 m.
These solver results do not assert post-clamp or continuous-time CBF safety;
returned-command residuals are recorded in `leader_cbf_violation`.
In this run the maximum returned-command CBF violation was approximately
10.2357, despite all QPs succeeding before clamping.

## Previous follower-position initialization experiment

Starting all four CBFs at time zero with `c_i=x_i(0)`, `g_i=0` produces
`h=[0.0329, -0.0235, 0.0513, -0.0942]` for the current main-script formation.
The initial hard CBF constraints are jointly infeasible, even without QP
input bounds. The controller reports the solver failure and returns zero
input. This initialization is outside the safe set for two followers; safe
initial conditions and feasible constraints need to be considered when
selecting the initial centers, formation, and safety distance.

The 102-second headless simulation completed successfully as a program run:
all 10,200 solves contained four CBF constraints, all reported failure and
used zero-input fallback, and the final target distance was 9 m. This is a
reported feasibility limitation, not a successful navigation result.
These values describe the previous always-on CBF experiment. Its data remains
in `event_free_simulation.mat` under
the experiment directory. The new run is saved separately as
`zero_init_simulation.mat`.

Focused checks are in `tmp/follower_memory_refactor/check_follower_memory.m`.
The headless runner is generated from the current `main.m` by
`tmp/follower_memory_refactor/prepare_headless.py` and saves separate results
without overwriting `simulation_data_CBF.mat`.

## Pre-refactor backups

Restore these three files together when reverting the interface change:

- `backups/leader_control_before_follower_memory_refactor_20261022_105921.m`
- `backups/main_before_follower_memory_refactor_20261022_105921.m`
- `backups/update_exponential_disturbance_centers_before_follower_memory_refactor_20261022_105921.m`

## Separate-controller verification (2026-10-22)

The standalone dynamic benchmark, heading selection, forward actuator limits,
velocity-change penalty, hard/soft QP, exponential memory and activation-center
checks passed. Headless runs generated from the current main script completed
102 s (10200 steps) in both modes, with zero QP fallbacks. Final goal distances
were 0.665367 m for the benchmark and 0.089928 m for exponential memory.
Outputs are `tmp/follower_memory_refactor/separate_ref_full.mat` and
`tmp/follower_memory_refactor/separate_memory_full.mat`. These runs saved
separately from the user's production simulation files.

The pre-change controllers/main are preserved in
`backups/*_before_separate_benchmark_20261022_154525.m`.

## Soft CLF verification (2026-10-26)

`check_soft_clf` passed: analytic unconstrained optimum, forward-actuator
conflict handled by CLF slack, equilibrium within solver tolerance, lambda=0,
active memory CBFs with independent relaxation, and preservation of hard-CBF
infeasibility. Pre-CLF full simulation results above are historical.

## Time-indexed leader reference (2026-10-26)

`main.m` now stores `p_ref` and `v_ref` as 2-by-num_steps sequences. The
reference-generation block starts at `leader_initial` and ends at `p_goal`.
The reference moves at constant speed `v_leader` without acceleration or
deceleration ramps. Its duration is `distance/v_leader`: the current 9 m
straight line takes 90 s at 0.1 m/s. `p_ref` advances along the segment, then
holds `p_goal`; `v_ref` is the constant directed velocity during motion and
zero at/after the endpoint. Zero-length paths hold position with zero velocity.
These two arrays may be replaced with another time-aligned position/velocity sequence.

At time index k, controllers receive `p_ref(:,k)` and `v_ref(:,k)`. Both
controllers use nominal velocity `v_ref-v_nom*e/max(norm(e),0.5)`: reference
feedforward plus the existing bounded tracking correction. Memory-method CLF
uses `V_dot=e'*(u-v_ref)` and the corresponding moving-reference right-hand
side. The benchmark accepts velocity as its final argument and retains its
independent CBF-only QP. Follower formation references still follow the actual
leader position and actual leader command.

Stopping requires completion of the reference duration AND arrival within
`goal_tolerance` of `p_goal`; reaching the current moving reference is not an
early-stop condition. The saved `p_ref`/`v_ref` arrays are trimmed to the same
time vector as the actual states. `p_goal` retains the fixed endpoint.

Previous cubic-sequence verification (before the constant-speed update): the stationary-target CLF regression and moving-reference
CLF/feedforward checks passed. Both full simulations stopped at 135.00 s after
completing the path. Final errors were 0.000197 m (memory) and 0.000123 m
(benchmark). Memory mode had one solver fallback at 96.55 s (quadprog exitflag
-2); benchmark had none. The memory fallback returned zero velocity, with zero
recorded hard-CBF and input residuals. The memory-run RMS command change per
sample was 0.000942 m/s, with maximum 0.085085 m/s. These results do not imply
that all command jumps have been eliminated. Verification outputs are stored
in tmp/follower_memory_refactor/reference_sequence_{memory,benchmark}.mat.
