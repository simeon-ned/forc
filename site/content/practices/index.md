---
layout: course.njk
title: Practice schedule and earlier notebooks
permalink: /practices/
---

The current teaching edition has eight practices with runnable Python notebooks or reference experiments and submission guidance. The first labs are formative; the later weeks support the take-homes and project.

~~~bash
uv sync --locked --extra all
uv run --locked --extra all python scripts/run_practices.py
~~~

{% for p in coursePractices %}
<h2 id="{{ p.id }}">{{ p.title }}</h2>
<p>Week {{ p.week }} · {{ p.duration }} minutes</p>

[Open practice]({{ p.url | url }}). The corresponding source is practices/{{ p.id }}/. {% if p.entrypoint == "tutorial.ipynb" %}The notebook contains the implementation, parameters, and inline results.{% else %}The reference program records its configuration and metrics under outputs/.{% endif %}

{% endfor %}

## Assessments

[TH1: constrained quadrotor motion]({{ '/assessments/th1/' | url }}) starts from the practice 4 hover plant and adds a short constrained move with receding-horizon tracking. [TH2: learning]({{ '/assessments/th2/' | url }}) compares imitation and reward-based control on a pendulum or a cart-pole. Practice 7 is the Go2 PPO batch. The [final project]({{ '/assessments/project/' | url }}) requires a bounded new question and reproducible evidence.

## Legged practice extensions

The G1 and Go2 notebooks include saved results for class. The [reproduction environment]({{ '/legged-setup/' | url }}) provides training, replanning, and held-out evaluation. [Open the live and recorded experiments]({{ '/experiments/control/' | url }}).
