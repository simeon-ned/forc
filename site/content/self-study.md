---
layout: course.njk
title: Nonlinear control and stability
permalink: /self-study/
---

Choose a question from a lecture and work through its example. The exercises on this page are part of the current course and use its notation. The linked archive notebooks (git tag `archive-2025`) use the old notation and are not required. The pendulum energy check in the first two sections needs no legacy notebook. The exercises assume the state-space and mechanical models from weeks 1–2.

## Why do pendulum trajectories follow curves?

For the unforced undamped pendulum, draw contours of kinetic plus gravitational potential energy. At the energy of the upright equilibrium, the separatrix divides rotation from oscillation. **Try:** add viscous damping and sketch the direction in which the solution crosses a contour. **Check:** the energy derivative is minus damping times squared angular speed. [Legacy phase-plane notebook](https://github.com/simeon-ned/forc/tree/archive-2025/_legacy/content/_sort/03_intro_to_nonlinear).

## Does decreasing energy prove convergence?

Damping makes the pendulum lose energy, but it momentarily stops losing energy at every turning point. Does it still settle at the bottom? Measure energy relative to the bottom equilibrium and use it as a local Lyapunov function. Its derivative vanishes whenever velocity is zero, including turning points. LaSalle's principle asks which trajectories can stay in that set. **Try:** release from rest at three angles. **Check:** a turning point leaves the zero-velocity set unless gravitational torque also vanishes. Limit the energy sublevel to exclude the upright equilibrium before claiming convergence to the bottom. Read Slotine & Li, chapters 3–4 [@slotine].

## When does feedback linearization work?

For a fully actuated arm, inverse dynamics can impose a desired joint acceleration under an accurate model. If there are fewer actuators than velocity coordinates, choose outputs and examine the remaining internal motion. **Try:** hold the cart at its target with the pole inverted and a small angular perturbation. **Check:** perfect cart-position tracking alone allows the unstable pole to fall. Read Slotine & Li, chapter 6 and the archived mechanical feedback-linearization lecture.

## What if the payload is unknown?

The acceleration law above relies on knowing the inertia. To see what happens when the model is wrong, use the P03 link-mass change with the controller's nominal model fixed. Let the filtered tracking error be $s=\dot e+\lambda e$. In a normalized scalar model $\dot s=d+u$ with $|d|\le D$, choose $u=-k\operatorname{sign}(s)$, $k>D$. Then $s\dot s\le -(k-D)|s|$. **Try:** smooth the switching term inside a narrow boundary layer and limit the actuator. **Check:** the ideal reaching inequality needs both sufficient control authority and the disturbance bound. Compare residual error and command variation. Read Spong, chapter 9 and Slotine & Li, chapter 7.

## Can a tracking controller learn the mass?

The switching law used a bound on the uncertainty. If the main uncertainty is a single persistent parameter, the measured error can also guide an estimate of it. For a horizontal mass with known reference acceleration, use a mass estimate in the feedforward force and update the estimate from a filtered tracking error. A constant reference at rest supplies little information about inertia. **Try:** compare a constant target with a sequence of accelerations. **Check:** small tracking error alone does not identify mass. Plot parameter error and tracking error separately. Read the legacy adaptive-control lecture and Slotine & Li, chapter 8.

## What makes a gait repeatable?

Choose an event such as right-front foot touchdown on Go2. Sample the state at each event to form a return map. In a scalar example $P(z)=z_*+0.7(z-z_*)$, a perturbation shrinks by 30% each cycle. **Try:** shift a trajectory in time by half a stride. **Check:** pointwise tracking error can grow while the orbit itself is unchanged. Compare corresponding touchdown events. Read Tedrake's simple walking models and limit-cycle chapters [@mit-underactuated].
