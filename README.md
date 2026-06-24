# ERC Drone Simulation

Gazebo Harmonic + PX4 SITL setup for ERC drone documentation scenarios.

## Active PX4 folder
`/root/PX4-Autopilot-v116`

## Install assets into PX4
```bash
cd /root/erc-drone-sim
./tools/install_assets_to_px4.sh
```

## Launch simulation
```bash
cd /root/erc-drone-sim
./tools/launch_erc_sim.sh
```

## Run search + landing scenario
Open a second WSL terminal:
```bash
cd /root/erc-drone-sim
./tools/run_search_landing_demo.sh
```

## Current notes
- Use model: `gz_x500_mono_cam_down`
- World: `erc_cage`
- Scenario avoids hovering directly over probe coordinates.
- Landing is coordinate-based with tuned correction:
  - East: `+0.40`
  - North: `-0.20`
- Use `--use-action-land` so PX4 sends the final land command.
