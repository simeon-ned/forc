# Students only need `uv sync` (add `--extra rl` for P07). These targets are
# for instructors; the website targets need Node.js >= 20 on PATH.
UV := uv run --locked --extra all --group dev

.DEFAULT_GOAL := help
.PHONY: help setup practices drafts test site build check dev p%

help:
	@printf '%s\n' \
	  'make setup       Install the full Python environment and website packages' \
	  'make practices   Run all eight practice notebooks headless' \
	  'make drafts      Also run the MPPI and SysID drafts' \
	  'make p05         Run one practice (p01 through p08)' \
	  'make test        Run the Python tests' \
	  'make build       Build the static course website' \
	  'make check       Run tests, practices, and website checks' \
	  'make dev         Serve the course at http://localhost:8080/'

setup:
	uv sync --locked --extra all --group dev
	npm --prefix site ci

practices:
	$(UV) python scripts/run_practices.py

drafts:
	$(UV) python scripts/run_practices.py --drafts

p%:
	$(UV) python scripts/run_practices.py --practice $@

test:
	$(UV) pytest

build:
	npm --prefix site run build

check: test practices build
	npm --prefix site run check
	npm --prefix site run test:lab

dev:
	COURSE_PATH_PREFIX= npm --prefix site run dev
