---
layout: course.njk
title: Source map and attribution
permalink: /sources/
---

Weeks 1–4 draw on the original FORC lectures. After modeling, linear control, nonlinear systems and mechanical feedback linearization, lectures 5–7 move from LQR to trajectory optimization and then MPC. The manipulator lab connects inverse dynamics to tool-pose feedback and a torque-space nullspace on the Franka Panda. The older nonlinear analysis, robust and adaptive lectures supply [self-study](../self-study/) exercises.

The G1 tracker, its reference clip, and the basis of the Go2 training environment come from Kevin Zakka's pinned [mjbatch examples](https://github.com/kevinzakka/mjbatch/tree/4cba7799b0e5265cdb96f6d520a491ace4dad9ae/examples). The course generated the tracked trajectory and trained the Go2 actor. The G1 stepping policy for lecture 12 comes from [Unitree RL Gym](https://github.com/unitreerobotics/unitree_rl_gym/tree/276801e46c5d433564f24658bac64f254b7d2d4b). Software and robot license notices accompany the practice sources.

## Lecture 01: the original FORC modeling lecture

[Robotic systems, models, and state space]({{ '/notes/01-modeling/' | url }}) adapts the archived `_sort/01_modeling/01_modeling_notes.md` (git tag `archive-2025`) and its companion notebook. Its structure follows the original progression: robotic system, dynamical systems, mathematical models, differential equations, state space, linear and nonlinear examples, generalized mechanics, other model classes, and simulation.

The eight original figures are copied unchanged into `modules/01-modeling/images/` and included in both the notes and slides. The [figure provenance record]({{ '/assets/lectures/01-modeling/README.md' | url }}) identifies the source paths. Captions translate archived symbols into the MuJoCo convention, and the surrounding text corrects the original cart-pole input placement and polar-coordinate generalized inertia/input pairing. No CMU or MIT figures have been added.

The lecture is the first module in the course navigation and has an [individual citation entry]({{ '/cite/#01-modeling' | url }}).

## CMU dynamics

[@cmu-dynamics] and [@cmu-dynamics-code] support the compact simulation and dynamics recap in lectures 1–5. They are companions, not a second dynamics course inside FORC.

## CMU optimal control and reinforcement learning

[@cmu-control] connects local feedback, optimal control, and learning. [@cmu-index] is a dated lecture index, with topics including LQR, MPC, trajectory optimization, rotations, and quadrotors. FORC lectures 5–8 develop local control and predictive control; lectures 9–11 introduce learning.

The current course index includes multiple editions. Topic alignment here does not imply that lecture numbering matches every linked playlist.

## MIT Underactuated Robotics

[@mit-underactuated-video] accompanies [@mit-underactuated]. The specific [@mit-lqr], [@mit-trajopt], and [@mit-multibody] chapters connect to the corresponding derivations and exercises. We translate their notation into the MuJoCo contract rather than mixing conventions silently.

## MIT Robotic Manipulation

[@mit-manipulation-video] is **Robotic Manipulation, Fall 2023**. [@mit-manipulation] and [@mit-pick] support differential kinematics, imitation, and policy-learning context for FORC P03 and lectures 9–10.

## MuJoCo and other algorithms

[@mujoco-computation] defines the engine's force decomposition; [@mujoco-api] supplies function-level links. MuJoCo 4's native `mujoco.batch.Batch` supports the CPU batching material. [@pinocchio] and [@drake-contact] are optional comparison references, not required engines for the core labs.

## Rights and reuse

New notes, code, and slides are authored within this repository and retain its existing Apache-2.0 license. Linked lectures, notes, images, and code remain governed by their owners' licenses. The legged practice directory identifies adapted programs and their source revisions. Lecture 01 reuses figures already present in the FORC archive, including their embedded imagery; original third-party rights remain unchanged. A citation is attribution, not permission to copy an entire source.

Each module lists its relevant references in module.yml. Use the references page for the complete linked records, and the citation page to cite this repository.

## Interactive lesson format

The prediction questions before running the labs draw on the teaching format of [Modern Robotics and Physical AI](https://modernrobotics.ru/).

## Textbook readings

Use [@spong] chapters 6, 8 and 9 for mechanics, feedback and uncertainty; [@siciliano] chapters 7–8 for arm dynamics and motion control; and [@lynch-park] chapters 2–6, 8 and 11 for frame conventions, Jacobians, dynamics and feedback. The optional stability and nonlinear-design collection uses [@slotine].

## Reading alongside the worked examples

| Lecture | Short reading | Question to bring back to the example |
| --- | --- | --- |
| 1–2 | MuJoCo's computation chapter on generalized coordinates and actuators, then Spong chapter 8 on independent joint control. [@mujoco-computation] [@spong] | Which measurement would distinguish a heavy joint from an actuator hitting its torque limit? |
| 3–4 | Slotine and Li §§2.1 and 3.3, followed by Siciliano §§8.5.2–8.5.3. [@slotine] [@siciliano] | Which assumptions turn a coupled nonlinear system into the simple error equation on the board? |
| 5 | Tedrake's LQR derivation and local stabilization example. [@mit-lqr] | What must be subtracted from the quadrotor state and input before applying the gain? |
| 6 | Tedrake's trajectory-stabilization lecture for moving error coordinates and iLQR, his planning chapter for shooting, and Kelly for collocation. [@mit-trajectory-stabilization] [@mit-trajopt] [@kelly-collocation] | Which term drops out when the nominal motion follows the dynamics? How would you check feasibility between knots? |
| 7 | Tedrake on receding-horizon control, Rawlings, Mayne and Diehl §1.5 for tracking, Boyd and Vandenberghe §§5.5–5.6 for multipliers, and the OSQP quadcopter implementation. [@mit-trajopt] [@rawlings-mpc] [@boyd-convex] [@osqp-mpc] | After a disturbance, which state, command and constraints enter the next solve? |
| 8 | Williams, Aldrich and Theodorou on importance sampling. [@mppi-paper] | Which quantities from a sampled trajectory change the weight of its input sequence? |
| 9–10 | MIT's archived visuomotor lecture and the DAgger paper, especially its data collection algorithm. [@mit-visuomotor] [@dagger-paper] | What did the learner observe, who chose the executed action, and who supplied the training label? |
| 11–12 | Schulman et al. §3 and MIT's box flip-up exercise. [@ppo-paper] [@mit-manipulation-rl] | Which probability ratio enters the clipped training objective, and which physical signal reaches the robot at evaluation? |

The plotted teaching experiments use the included Python models and saved trajectories. The lecture 1 robot comparison uses the same Menagerie assets as P01. The G1 planning and push-recovery figures use separate models and experiments, identified in the respective captions and notes.

## Robots and simulation scenes

The arm experiments use the six-joint UR5e. The flight experiments use the Skydio X2 rotor layout, mass, trim and thrust limits. The legged examples use Unitree Go2 and G1 visual meshes. The flip tracks a motion on mjbatch's reduced G1, and push recovery uses the 29-actuator Menagerie G1 with a twelve-action leg policy. The pendulum, cart-pole and reduced balance equations supply the small models used in board calculations. [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) · [Skydio X2](https://github.com/google-deepmind/mujoco_menagerie/tree/main/skydio_x2) · [mjbatch examples](https://github.com/kevinzakka/mjbatch/tree/4cba7799b0e5265cdb96f6d520a491ace4dad9ae/examples)

The blue studio adapts mjbatch’s flat sky, low-contrast checker floor and directional light. In the browser each robot mesh follows its MuJoCo body position and orientation. G1 playback uses recorded body poses; the translucent flip model follows the supplied reference clip. Orbit by dragging and zoom with the scroll wheel.
