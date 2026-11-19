# Evaluator-only physics truth

This directory is permitted only for independent validation. Neither controls nor autonomy may consume these trajectories. `tests/evaluate_physics.py` subscribes to Gazebo pose JSON and publishes nothing. It requires an explicit partition, world and model, caps duration/rate/sample count, retains model-only stamped XYZ/yaw samples, and refuses output paths outside this directory.

Reports distinguish unavailable data from observed motion. Rise/XY/yaw/hover candidate metrics require flight-log context; model origin z is not clearance, and a geometric hover cannot establish arming, PX4 flight mode, safety or complete flight acceptance. No simulator truth is bridged into the ROS observation graph.

`stock-observer-probe` attempted attachment after stock02 had stopped: zero samples, UNAVAILABLE_OR_INVALID. This negative result is retained honestly.

`stock-flight-03`: actual 1089 pose samples across119.756s simulation; no lift/translation/yaw. Retained failure observation.

`stock-flight-06`: observer attached before PX4 test start,1087 model pose samples across119.792s simulation. Independently observed rise1.237075m, XY displacement0.459477m, yaw excursion0.647719rad, final model height initial+0.000000016m, and a stable geometric hover candidate. Combine with `evidence/environment/stock-flight-06/` mode/arming/flight telemetry; these observations alone do not certify aircraft safety. Raw full-world CLI format sample `stock-cli-format.json` is evaluator-only and never bridged.

No stock05 trajectory was collected: notifications arrived after completion. Do not cite nonexistent stock05 evaluator evidence.
