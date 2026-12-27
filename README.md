# Geometric ILC Transfer for Robotic Manipulation

Research code for iterative learning control (ILC) under unknown resistance, with geometric reuse of learned inputs for related manipulation trajectories.

The project uses two distinct experimental control architectures:

- **Serial manipulation / cutting:** a virtual-system reference-generation approach, implemented with OpenMANIPULATOR-X and a ROS 1 trajectory interface.
- **Two-finger grasped-object manipulation:** object-level force learning and geometric transfer, with visual/proprioceptive feedback and an EKF implementation.

This repository consolidates the historical code from the two hardware systems and their supporting ROS controllers. The experimental scripts are preserved as research artifacts rather than presented as a fully validated, turnkey deployment.

## Repository layout

| Path | Contents |
| --- | --- |
| `experiments/cutting/open_manipulator/` | Cutting-related ILC scripts, force estimation and historical transfer variants |
| `experiments/kuka/` | Earlier KUKA ILC prototype (not identified as the reported cutting hardware) |
| `grasp/` | Two-finger ROS package: ILC, geometric transfer, motor control, camera and EKF scripts |
| `advanced_robotics_control/` | Manipulator-X gravity compensation and impedance-control ROS package |
| `open_manipulator_controllers/` | Original custom ROS controllers |
| `analysis/legacy/` | Historical notebooks, plots and available data |
| `simulation/` | Reserved for standalone numerical validation |
| `legacy/` | Earlier motion examples, variant scripts, placeholders and unrelated trials |
| `docs/source_manifest.csv` | Original repository, commit, path and blob hash for relocated/imported files |

The original ROBOTIS submodules are pinned and retained at the repository root for ROS/catkin compatibility.

## Getting started

Clone the repository including its submodules. The original source layout is a catkin source tree, so use a dedicated ROS 1 workspace:

```bash
mkdir -p ~/ilc_ws
git clone --recurse-submodules https://github.com/Debojit-D/ILC-for-Manipulation-and-Grasping.git ~/ilc_ws/src
```

See [hardware notes](docs/hardware.md) before building or running any robot code, and [source provenance](docs/provenance.md) for original versions, known limitations, and naming decisions.

**Hardware execution is not validated after this reorganization.** The historical scripts may contain platform-specific paths, dependencies, calibration parameters, and motor commands. Do not execute them on hardware without checking configuration, interfaces, joint limits and safety procedures.

The standalone numerical validation, plot redesign and project website will be added separately. No new results or hardware runs are implied by this organization-only revision.
