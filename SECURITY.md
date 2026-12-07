# Security Policy

## Scope

This repository is a PX4/Gazebo simulation project for drone navigation
research and development. It is not certified for real aircraft operation and
does not provide real-world flight safety guarantees.

Security-sensitive areas include:

- scripts that launch containers, Gazebo, PX4 SITL, or ROS 2 processes;
- files that may contain logs, bags, or generated simulator artifacts;
- configuration that affects offboard control or terminal behavior;
- dependency setup scripts that fetch external projects.
- tools that read a run's records (`log/runs/<run>/`): a run directory received
  from elsewhere (a report, a fork) is untrusted data, and the simulation
  container runs privileged with the repository mounted for writing.

## Reporting

Please report security concerns privately before public disclosure, through
GitHub's private vulnerability reporting: the repository's Security tab,
"Report a vulnerability". The report reaches the maintainer alone.

A reporter is credited by the name or handle they give, in the fix's commit,
in the changelog and in the advisory, unless they ask not to be named.

Do not include secrets, private logs, or sensitive environment details in a
public issue.

## Safety Notice

This project is intended for simulation. Running any part of this stack on real
hardware requires an independent safety review, hardware-specific failsafes,
controlled test procedures, and compliance with applicable laws and
regulations.
