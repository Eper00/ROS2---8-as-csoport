# Pályatervezők összehasonlítása – KUKA KR 6 R900-2

ROS 2 Humble + MoveIt benchmarking szimulált robottal, RViz megjelenítéssel.

## Package struktúra

```bash
kr6_benchmark                            # package gyökér
├── CMakeLists.txt                       
├── config                               # konfigurációs fájlok
│   ├── chomp_planning.yaml              
│   ├── joint_limits.yaml
│   ├── kinematics.yaml
│   ├── kr6_r900_2.srdf
│   ├── kr6_r900_2.urdf.xacro
│   ├── moveit_controllers.yaml
│   ├── moveit.rviz
│   ├── ompl_planning.yaml
│   ├── pilz_cartesian_limits.yaml
│   └── ros2_controllers.yaml
├── include                              # a Node által felhasznált utility segédfüggvények
│   └── kr6_benchmark
│       ├── cell.hpp                       # a cellát, mint MoveIT planning scene-t létrehozó és menedzselő programrészek 
│       ├── ik.hpp                         # a globális póz target-ek joint target-té alakításáért felelős programrész
│       └── kpi.hpp                        # a benchmark során mért KPI metrikák kiszámításáért és akkumulálásáért felelős programrészek
├── kr6_benchmark.csv                    # kimeneti fájl
├── launch                               # indító fájl
│   └── launch.py                        
├── package.xml
└── src                                  # a Node forráskódja
    └── kr6_benchmark.cpp
```

## Build és indítás

```bash
# hoston (RViz GUI megjelenítéséhez):
xhost +local:root

# devcontainer-ben:
cd ~/ros2_ws

# 1) build
colcon build --packages-up-to kr6_benchmark && source install/setup.bash

# 2) benchmark indítása RViz vizualizációval
ros2 launch kr6_benchmark launch.py use_rviz:=True run_motion_client:=True
```

## Elérhető pályatervezők

| Pipeline ID | Tervező ID | Pálya időzítése | Konfiguráció |
|---|---|---|---|
| `ompl` | RRTConnect, RRT, RRTstar, TRRT, BiTRRT, LBTRRT, PRM, PRMstar, LazyPRM, LazyPRMstar, FMT, BFMT, KPIECE, BKPIECE, LBKPIECE, EST, BiEST, ProjEST, SBL, PDST, STRIDE, SPARS, SPARStwo, AnytimePathShortening | TOTG | [`kr6_moveit_config/config/ompl_planning.yaml`](kr6_moveit_config/config/ompl_planning.yaml) |
| `pilz_industrial_motion_planner` | PTP, LIN, CIRC | saját | MoveIt beépített alapértelmezései |
| `chomp` | CHOMP | TOTG | [`kr6_moveit_config/config/chomp_planning.yaml`](kr6_moveit_config/config/chomp_planning.yaml) |

### Paraméterezés

A paraméterezéshez használt csukló sebesség- és gyorsulási határok: [`kr6_moveit_config/config/joint_limits.yaml`](kr6_moveit_config/config/joint_limits.yaml) (KUKA gyári értékek, 100% skálázás).

## Benchmark módszertan

A `launch.py` fájlban beállított pipeline-ok és tervezők a megadott számú iterációban kerülnek futtatásra. A metrikák minden ciklus után egy rekord formájában a kimeneti csv fájlba kerülnek, amely alapján ezután lehetséges a KPI alapú statisztikai elemzés. A feladatot fix útvonalpontok definiálják, a tervezőknek így több szakaszban kell megoldani a feladatot. A precíziós mozgást igénylő szakaszokon minden futtatás során determinisztikus (Pilz LIN) mozgástervező pipeline végzi a feladatot. A determinisztikusságnak köszönhetően a teljes mozgás összehasonlítható marad.

### A gyűjtött metrikák: 

- sikeresség
- tervezési idő
- tervezett ciklusidő
- valós ciklusidő
- TCP úthossz
- legnagyobb csuklósebesség
- simaság
- csuklóhatár-tartalék
