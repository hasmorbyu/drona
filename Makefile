.PHONY: help test models phase2-models check

help:
	@echo 'make test   — static and failure-detector checks (requires sourced ROS/Gazebo)'
	@echo 'make models — regenerate provisional Phase 1 SDF assets'
	@echo 'make check  — tests plus Python/shell syntax checks; no aircraft control'

test:
	python3 -m unittest discover -s tests -v

models:
	python3 simulation/generate.py

phase2-models:
	python3 infra/build_gps_denied_model.py
	python3 simulation/phase2_scenarios.py

check: test
	python3 -m compileall -q infra interfaces simulation localization mapping navigation tests run_phase2.py run_phase3.py
	bash -n infra/provision_native.sh infra/provision_dds.sh infra/provision_phase2_flow.sh
