# Contributing to DRONA

Open a [GitHub issue](https://github.com/hasmorbyu/drona/issues/new) with the
world, policy, command, commit, runtime versions, observed outcome and expected
outcome. Include the relevant verdict or log excerpt for simulator failures.

Start with the [engineering documentation](docs/README.md) and run `make check`
in the provisioned ROS 2 Lyrical environment. Use a fresh run label for SITL
evidence. Keep simulator truth inside the evaluator and report failed as well
as accepted trials. Changes that affect flight behaviour need independent
simulator evidence.
