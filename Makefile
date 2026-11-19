.PHONY: help test models check

help:
	@echo 'make test   — static and failure-detector checks (requires sourced ROS/Gazebo)'
	@echo 'make models — regenerate provisional Phase 1 SDF assets'
	@echo 'make check  — tests plus Python/shell syntax checks; no aircraft control'

test:
	python3 -m unittest discover -s tests -v

models:
	python3 simulation/generate.py

check: test
	python3 -m compileall -q infra interfaces simulation tests
	bash -n infra/provision_native.sh infra/provision_dds.sh
