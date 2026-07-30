# X5 / 15 m/s reproduction index

This work is based directly on `velocity_15ms@d817c7aace120350780a26df11f7ea6af5ad4850`
and was performed in a dedicated `YOPO_360_X5` working tree on branch
`feat/x5-level-rviz3d-15ms`.

## Records

- `docs/yopo360_15ms_2day_audit.md`
- `docs/yopo360_15ms_2day_plan.md`
- `docs/yopo360_15ms_2day_report.md`
- `results/yopo360_15ms_2day/summary.csv`

## Checkpoints

- Baseline: `YOPO/saved/YOPO_36/epoch20.pth`
  (`023e5398f47b31450f044fb70f45e0b4459b8aa0cc77d41926ee463c203e2e72`)
- Selected simulation candidate: `YOPO/saved/YOPO_52/epoch5.pth`
  (`26c056ef3208eac47b1276f50436ffaa5e8bbcdcd2b0075bf645444ca8e21331`)
- Selected config: `YOPO/config/x5_level_18m_a12.yaml`

Generated datasets, checkpoints, catkin build products, ROS logs and evaluation temporary files
remain untracked/ignored and are not committed.

## Environment and validation

- Container: `yopo360`
- Image: `dzp_yopo:sim-u2004-noetic-py38`
- GPU: NVIDIA GeForce RTX 5070 Ti, compute capability 12.0
- YOPO Python: `/opt/venv/bin/python` 3.10.14
- ROS/catkin Python: `/usr/bin/python3` 3.8.10
- PyTorch: 2.8.0+cu128
- Controller and Simulator full catkin builds: passed
- YOPO_36 forward smoke, leveled-depth runtime smoke, Goal3D and Marker smoke: passed
- Closed-loop pilot: E0/E2/E3/E4 × seeds 3/4/5, 10 seconds each

The Simulator has no collision-event topic in this test setup. All collision results are
therefore `UNKNOWN`; the reported goal-reach rate is not a collision-qualified success rate.
