SHELL := /bin/bash
ROOT := $(CURDIR)
export PATH := $(ROOT)/.tools/node/bin:$(PATH)
COURSE_PATH_PREFIX ?=
NPM := PATH="$(ROOT)/.tools/node/bin:$$PATH" npm

.DEFAULT_GOAL := help

.PHONY: help setup setup-python setup-node site-deps practices drafts test build check dev p%

help:
	@printf '%s\n' \
	  'make setup       Install the shared Python, practice, and website environment' \
	  'make practices   Run all eight practice tutorials' \
	  'make drafts      Run the practices plus the MPPI and SysID drafts' \
	  'make p05         Run one practice (p01 through p08)' \
	  'make test        Run the Python tests' \
	  'make build       Build the static course website' \
	  'make check       Run tests, practices, and website checks' \
	  'make dev         Start the course at http://localhost:8080/'

setup: setup-python site-deps

setup-python:
	uv sync --locked --extra all --group dev

setup-node:
	python3 scripts/setup_node.py

site-deps: setup-node
	$(NPM) --prefix site ci

practices: setup-python
	uv run --locked --extra all --group dev python scripts/run_practices.py

drafts: setup-python
	uv run --locked --extra all --group dev python scripts/run_practices.py --drafts

p%: setup-python
	uv run --locked --extra all --group dev python scripts/run_practices.py --practice $@

test: setup-python
	uv run --locked --extra all --group dev pytest

build: site-deps
	$(NPM) --prefix site run build

check: test practices build
	$(NPM) --prefix site run check

dev: site-deps
	COURSE_PATH_PREFIX="$(COURSE_PATH_PREFIX)" $(NPM) --prefix site run dev
