# Pályatervezők összehasonlítása – KUKA KR 6 R900-2

ROS 2 Humble + MoveIt, szimulált robottal, RViz megjelenítéssel.

## Csomagok

| Csomag | Tartalom |
|---|---|
| `kr6_moveit_config` | MoveIt konfiguráció: tervezés és végrehajtás szimulált (mock) hardveren |
| `kr6_cell` | A cella (szerszámgép, munkadarab, futószalag) megjelenítése RViz markerekként |

## Indítás (a devcontainerben)

```bash
cd ~/ros2_ws
colcon build --packages-up-to kr6_moveit_config kr6_cell
source install/setup.bash

# MoveIt + RViz: a robot végén lévő gömböt húzva Plan / Execute
ros2 launch kr6_moveit_config demo.launch.py

# Csak a robot és a cella megjelenítése, csúszkákkal mozgatható csuklókkal
ros2 launch kr6_cell view_cell.launch.py
```

## Beállított pályatervezők

Három tervező pipeline van betöltve. Az RViz *Context* fülén, vagy kódból
(`setPlanningPipelineId()` + `setPlannerId()`) lehet választani közülük.

| Pipeline (`pipeline_id`) | Tervezők (`planner_id`) | Alapértelmezett | Pálya időzítése |
|---|---|---|---|
| `ompl` **(alapértelmezett pipeline)** | RRTConnect, RRT, RRTstar, TRRT, BiTRRT, LBTRRT, PRM, PRMstar, LazyPRM, LazyPRMstar, FMT, BFMT, KPIECE, BKPIECE, LBKPIECE, EST, BiEST, ProjEST, SBL, PDST, STRIDE, SPARS, SPARStwo, AnytimePathShortening | **RRTConnect** | TOTG (`joint_limits.yaml`) |
| `pilz_industrial_motion_planner` | PTP, LIN, CIRC | PTP | saját (`joint_limits.yaml` + `pilz_cartesian_limits.yaml`)  ( EZ VALAMIÉRT NEM MŰKöDIK)|
| `chomp` | CHOMP | CHOMP | TOTG (`joint_limits.yaml`) |

Ha a kérés nem ad meg tervezőt, **OMPL RRTConnect** fut.

Hol van beállítva:
- OMPL: [`kr6_moveit_config/config/ompl_planning.yaml`](kr6_moveit_config/config/ompl_planning.yaml)
  (a tervezők paraméterei a MoveIt beépített alapértelmezései, `moveit_configs_utils/default_configs/ompl_defaults.yaml`)
- Pilz, CHOMP: a MoveIt beépített alapértelmezései (`moveit_configs_utils/default_configs/`)

A pályaidőt a csuklók sebesség- és gyorsulási határai adják:
[`kr6_moveit_config/config/joint_limits.yaml`](kr6_moveit_config/config/joint_limits.yaml) (KUKA gyári értékek, 100% skálázás).

Ha az RViz nem tud megnyílni (`could not connect to display`), a hoston: `xhost +local:`
