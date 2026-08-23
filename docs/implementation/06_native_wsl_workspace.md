# Native WSL workspace

The canonical workspace path is `/home/环卫车` in Ubuntu 22.04. Windows can
open the same files through `\\wsl.localhost\Ubuntu-22.04\home\环卫车`, but ROS 2
commands should run inside WSL.

ROS 2 Humble's ROSIDL/CMake path handling can lose the non-ASCII parent portion
when generating interface dependencies. The source tree therefore stays in the
Chinese path, while the P1 gates place temporary `build` and `install` roots
under `/tmp/dg202604_p1_*` using ASCII names. This is a build-path workaround;
it does not change package names, ROS names, message definitions, or runtime
deployment boundaries.

Run from WSL:

```bash
cd /home/环卫车
bash scripts/run_p1_01_gate_wsl.sh
```

The existing PowerShell gate detects the WSL UNC path and delegates to the
same native script, so Windows and WSL entry points use one verification path.
