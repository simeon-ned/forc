---
layout: course.njk
title: Seven-week syllabus
permalink: /syllabus/
---

In six weeks of lectures and a final guest and project week, you will model robots, implement feedback, plan constrained motion and evaluate learned policies. Bring familiarity with linear algebra, ordinary differential equations, rigid-body mechanics, and Python arrays. The first two practices refresh the modeling tools.

## Calendar

| Week | First lecture | Second lecture | Practice day |
| --- | --- | --- | --- |
| 1 | Robots and simulation | Linear systems and feedback | P01. Inspect the UR5e, Go2 and G1. |
| 2 | Nonlinear behavior and linearization | Inverse dynamics | Prepare selected P02 cells before class. Use P03 for arm tracking. |
| 3 | Linear quadratic regulation | Model predictive control | P04. Recover from a tilt and start TH1. |
| 4 | Trajectory optimization, collocation and iLQR | MPPI | P05. Plan cart-pole swing-up, inspect G1 flip tracking and finish TH1. |
| 5 | Behavior cloning | DAgger | P06. Start TH2 with paired imitation rollouts. |
| 6 | Reinforcement learning | Control architectures and evaluation | P07. Train a small policy and drive Go2. Finish TH2. |
| 7 | Guest session, speaker to be confirmed | Guest session, speaker to be confirmed | P08. Demonstrate and defend the project. |

## What to submit

Practices and progress checks count for 20%, each take-home counts for 25%, and the final project counts for 30%. TH1 extends the flight task with trajectory generation and constrained replanning. TH2 compares imitation and reward-based control. In the project exam, show one baseline, one method change, a paired comparison, and an explanation for a failure. [Assessment briefs]({{ '/assessments/' | url }}).

## Reading and experiments

Use the course home to open any chapter in reading or presentation mode. Follow the underlying model, observations, input units and constraints as you compare controllers. The practice notebooks use Python and MuJoCo. Lecture 4 introduces robustness through payload error and torque limits. Further nonlinear analysis, sliding modes and adaptation are [guided self-study]({{ '/self-study/' | url }}). [Practice setup]({{ '/setup/' | url }}).
