---
layout: course.njk
title: Seven-week syllabus
permalink: /syllabus/
---

In six weeks of lectures and a final project week, you will model robots, implement feedback, plan constrained motion and evaluate learned policies. Bring familiarity with linear algebra, ordinary differential equations, rigid-body mechanics, and Python arrays. The first two practices refresh the modeling tools.

## Calendar

| Week | First lecture | Second lecture | Practice day |
| --- | --- | --- | --- |
| 1 | Robots and models, sections 1–8 | Linear systems and feedback | Read lecture 1, sections 9–12, then P01. Inspect the UR5e, Go2 and G1. |
| 2 | Nonlinear behavior and linearization | Inverse dynamics | Prepare selected P02 cells before class. Use P03 for arm tracking. |
| 3 | Linear quadratic regulation | Trajectory optimization, collocation and iLQR | P04. Recover from a tilt and start TH1. |
| 4 | Model predictive control | MPPI | P05. Replay the swing-up, inspect replanning on G1 and finish TH1. |
| 5 | Behavior cloning | DAgger | P06. Start TH2 with paired imitation rollouts. |
| 6 | Reinforcement learning: backup, one worked update, one Go2 tick | Take-home 2 clinic: seeds, label budget, failures | P07. One PPO update on a CPU batch of Go2, then the saved policy. |
| 7 | Control architectures and the controller card | Project clinic, or a guest if one is booked | P08. Defend the project. |

## What to submit

Practices and progress checks count for 20%, each take-home counts for 25%, and the final project counts for 30%. TH1 starts from the practice 4 hover plant and adds a short rest-to-rest move with rotor limits and receding-horizon tracking. TH2 compares imitation and reward-based control on a pendulum or a cart-pole. Practice 7 is the Go2 PPO batch, not the take-home plant. In the project exam, show one baseline, one method change, a paired comparison, and an explanation for a failure. [Assessment briefs]({{ '/assessments/' | url }}).

Project milestones: a one-page proposal at the end of week 4, a baseline command at the end of week 5, paired trials at the end of week 6, and the defense on the week 7 practice day.

## Reading and experiments

Lecture 1 teaches sections 1–8. Read sections 9–12 before practice 1. Use the course home to open any chapter in reading or presentation mode. Follow the underlying model, observations, input units and constraints as you compare controllers. Paste the [controller card]({{ '/controller-card/' | url }}) into every practice report from practice 2 on. The practice notebooks use Python and MuJoCo. Lecture 4 introduces robustness through payload error and torque limits. Further nonlinear analysis, sliding modes and adaptation are [guided self-study]({{ '/self-study/' | url }}). [Practice setup]({{ '/setup/' | url }}).
