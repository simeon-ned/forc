---
layout: course.njk
title: Controller card
permalink: /controller-card/
---

Paste these five lines into every practice report from practice 2 on, and into both take-homes. Fill them for the controller you actually run.

- **Observation:** what the controller reads.
- **Action and units:** what it sends, and the units of that command.
- **Rates:** how often the controller updates, and the plant rate if they differ.
- **Not allowed:** quantities available in the simulator that this controller must not see.
- **Expected failure:** one failure you expect, and the measurement that would show it.

A missing card costs the reproducibility points on a practice or take-home. The [notation page]({{ '/notation/' | url }}) fixes coordinates and MuJoCo fields. This card fixes the loop around them. Lecture 12 fills one card for a 50 Hz walking policy and a 1 kHz servo.
