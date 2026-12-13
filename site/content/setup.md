---
layout: course.njk
title: Setup and reproducible workflow
permalink: /setup/
---
{{ setupGuide | safe }}

## Course website (instructors)

The site uses Eleventy with Reveal.js, KaTeX and in-browser MuJoCo. It needs Node.js 20 or newer. `make setup` installs the full Python environment and the website packages. `make dev` serves the course at http://localhost:8080/, and `make check` runs the tests, all practices and the site checks. Production uses the `/forc/` path prefix; set `COURSE_PATH_PREFIX` to host elsewhere.

The [legged reproduction guide]({{ '/legged-setup/' | url }}) covers the longer G1 and Go2 training and replanning programs.
