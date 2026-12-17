# Navegación Autónoma y Combate Multi-Robot — Crono Bot & Bot Royale (ROS 2)

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E.svg)](#requisitos)
[![Python 3](https://img.shields.io/badge/Language-Python%203-3776AB.svg)](#estructura-del-paquete)
[![CoppeliaSim](https://img.shields.io/badge/Sim-CoppeliaSim%20%2B%20LiDAR%202D-1B4D6E.svg)](#ejecución-paso-a-paso)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

Paquete en **Python para ROS 2 Jazzy** (`team_04`) desarrollado para el proyecto en equipo de *Control y Programación de Robots* (**CyPR · MAPIR — Universidad de Málaga**). Implementa dos agentes autónomos puramente reactivos sobre **CoppeliaSim** usando un LiDAR 2D y telemetría de escena en tiempo real:

* **`racer` (*Crono Bot — The Coin Chase*):** navegación de alta velocidad orientada a maximizar la recolección de monedas sin colisiones, combinando sectores LiDAR, máquina de estados seguidora de pared, predicción inercial de pose a `20 Hz` y gestión dinámica de batería.
* **`warrior` (*Bot Royale — Only One Survives*):** combate autónomo multi-robot mediante máquina de estados jerárquica de 7 estados, campos de potencial artificiales (APF), explotación de *power-ups*, memoria persistente de cargadores y recuperación anti-atasco.

| Crono Bot (`racer.py`) — Recolección y recarga autónoma | Bot Royale (`warrior.py`) — Combate autónomo (*self-play*) |
| :---: | :---: |
| ![Demostración de Crono Bot en CoppeliaSim](docs/cronobot-demo.gif) | ![Demostración de Bot Royale en CoppeliaSim](docs/botroyale-demo.gif) |

---

## Arquitectura ROS 2 y flujo de tópicos

Los nodos del paquete `team_04` se registran dinámicamente ante `rosgame_bridge` mediante el servicio `register_service` para obtener un código de sesión privado (`{code}`). A partir de ese momento operan en bucle cerrado con **CoppeliaSim** sobre tópicos aislados por jugador:

```mermaid
flowchart LR
  subgraph SIM["CoppeliaSim (Entorno base MAPIR)"]
    SC1["coin_chase.ttt\n(Crono Bot)"]
    SC2["survival_square_2026.ttt\n(Bot Royale)"]
  end

  BR["rosgame_bridge\n(Registro + aislamiento de tópicos)"]

  subgraph PKG["Paquete team_04 (ROS 2 Jazzy · Python)"]
    RC["team_04_racer (20 Hz)\nSectores LiDAR + Wall-Follower\nPredicción inercial + Batería"]
    WR["team_04_warrior (10 Hz)\nFSM de combate + APF LiDAR\nMemoria cargadores + Anti-atasco"]
  end

  SIM <-- "/RobotN/* · /controlRobotN/*" --> BR
  BR -- "/{code}/laser_scan\n/{code}/scene_info" --> RC
  RC -- "register_service\n/{code}/cmd_vel" --> BR
  BR -- "/{code}/laser_scan\n/{code}/scene_info" --> WR
  WR -- "register_service\n/{code}/cmd_vel" --> BR
```

| Interfaz ROS 2 | Dirección | Tipo | Descripción |
| :--- | :---: | :--- | :--- |
| `register_service` | Cliente | `rosgame_bridge/srv/RosgameRegister` | Registro del jugador y obtención del identificador privado `{code}` (reintento automático con sufijo numérico si el nick ya existe) |
| `/{code}/laser_scan` | Suscripción | `sensor_msgs/msg/LaserScan` | Lectura continua del LiDAR 2D embarcado para detección de muros, obstáculos y huecos libres |
| `/{code}/scene_info` | Suscripción | `std_msgs/msg/String` | Telemetría JSON de escena: pose global `(x, y, γ)`, batería, puntuación/vida, habilidades activas y entidades dentro del FOV |
| `/{code}/cmd_vel` | Publicación | `rosgame_msgs/msg/RosgameTwist` | Consigna de velocidad lineal y angular `(v, ω)` autenticada con `code` |

---

## Estrategia 1 — Crono Bot (`racer.py`)

El entorno evalúa el desempeño sobre mapas no vistos previamente con obstáculos, monedas y cargadores reubicados aleatoriamente (`+1` por moneda, `-1` por colisión, penalización de velocidad si la batería cae por debajo del `10%`). Toda la estrategia es 100 % reactiva y generalizable:

* **Control a `20 Hz` con predicción inercial de pose (`publicar_y_predecir`):** dado que `/scene_info` actualiza la pose global a `1 Hz`, el controlador integra `(x, y, γ)` cada `50 ms` mediante un filtro de inercia de primer orden (`α = 0.15`, factor de derrape angular `0.9`) sobre `(v_est, w_est)`, eliminando las oscilaciones entre correcciones globales.
* **Selección de moneda por coste combinado (`elegir_moneda`):** evalúa `coste = p + 0.2 · |θ_giro|` para priorizar monedas alineadas con el rumbo frente a monedas ligeramente más cercanas situadas detrás del robot.
* **Gestión dinámica de batería (`MONEDAS` ↔ `IR_A_CARGAR`):** activa la recarga cuando `battery ≤ 18 + 2.2 · dist_ch` (ajustando el margen según la distancia al cargador más próximo) y sale por histéresis al alcanzar `≥ 75%`. Al aproximarse (`< 0.8 m`) frena suavemente (`0.6 · p_obj`), y ya sobre la plataforma (`≤ 0.35 m`) detiene el avance (`v = 0`) mientras pre-orienta el chasis hacia la siguiente moneda.
* **Navegación reactiva en 9 sectores LiDAR + seguidor de pared (`lado_rodear = ±1`):**
  * Divide el semicírculo frontal `[-90°, +90°]` en `9` sectores y comprueba ventanas de `3` sectores (`d_segura = 0.80 m`) para garantizar holgura del chasis al doblar esquinas, permitiendo acercarse a monedas pegadas a muros (`p_obj < d - 0.2`).
  * Conmuta a **seguidor de pared** (manteniendo `0.55 m` con control proporcional-derivativo) cuando no existe sector libre frontal o hay un muro interpuesto hacia el objetivo (`desvío > 0.45 rad`, `d_obj < 0.95 m` y `p_obj > d_obj + 0.15`), saliendo automáticamente al recuperar espacio abierto (`> 1.5 m`), quedar el objetivo por el lado libre o despejarse la línea directa.
  * Combina control angular PD (`k_angular = 1.4`, `k_d = 0.35`), repulsión lateral (`< 0.52 m`, ganancia `2.6`) y perfil suave de velocidad `v_max · cos²(θ)` con reducción al `35%` en proximidad (`< 1.2 m`) para evitar orbitar monedas y frenado progresivo frontal (`< 1.0 m`, parada `< 0.45 m`).

---

## Estrategia 2 — Bot Royale (`warrior.py`)

Arena multi-robot con FOV limitado (`120°`, `5 m`), barra de salud (`100 HP`), batería y cajas de habilidades temporales (`Hammer`, `Shield`, `SpeedBoost`, `Bandage`). El nodo `WarriorNode` ejecuta a `10 Hz` una máquina de estados jerárquica acoplada a un navegador por campos de potencial:

| Prioridad | Estado | Condición de activación y comportamiento |
| :---: | :--- | :--- |
| **1** | `DEAD` | `health ≤ 0`: detiene inmediatamente el robot (`v = 0, ω = 0`). |
| **2** | `RECHARGE` *(crítico)* | `battery < 15%` con cargador conocido en memoria: cancela combate y acude al cargador más cercano. |
| **3** | `BERSERK` | Enemigo visible o recordado (`chase_ticks = 25`) con `HP ≤ 35` (y ventaja táctica): ejecuta ciclos de embestida frontal y retroceso táctico (`ram_retreat_ticks = 6` al bajar de `0.85 m`) para encadenar golpes manteniendo apuntado el frente. |
| **4** | `EVADE` | Enemigo armado con `Hammer` a `< 3.5 m` cuando no disponemos de martillo: calcula un vector de huida opuesto durante `20 ticks`. |
| **5** | `RECHARGE` *(preventivo)* | Histéresis de batería (`< 38%` activa recarga hasta superar `82%`) usando la lista de cargadores memorizados. |
| **6** | `ATTACK` | Persecución ofensiva al portar `Hammer`, frente a enemigos muy débiles (`HP ≤ 18`) o rivales desarmados a `< 3.0 m`. |
| **7** | `LOOT` | Recolección de la caja de habilidades más cercana detectada en el FOV. |
| **8** | `EXPLORE` | Navegación hacia direcciones despejadas del LiDAR (`≥ 2.0 m`, velocidad acotada a `0.75 m/s`) para descubrir enemigos, cajas y cargadores. |

* **Campos de Potencial Artificiales (APF):** `compute_go_to_goal()` combina atracción unitaria al objetivo (`k_att = 1.0`) con repulsión cuadrática normalizada de los rayos LiDAR en `±100°` (`influence_dist = 1.20 m`, `k_rep = 2.2`). En la fase final de ataque (`dist < 1.75 m`), desactiva temporalmente la repulsión (`ram_enemy = True`) para asegurar el impacto frontal.
* **Memoria espacial y robustez:** registra sin duplicados (`< 0.5 m`) cada estación de carga observada en el FOV, aplica evasión frontal de emergencia con histéresis (`0.65 / 0.95 m`) y monitoriza el desplazamiento cada `2.0 s` (`moved < 0.15 m`) para lanzar maniobras de escape hacia el flanco con mayor distancia media.

---

## Requisitos

* Ubuntu 24.04 / Linux con **ROS 2 Jazzy** y Python 3
* **CoppeliaSim Edu** (v4.x) con soporte ROS 2
* **Entorno base de la asignatura CyPR (MAPIR — Universidad de Málaga)** *(no incluido en este repositorio)*:
  * `rosgame_bridge` (puente de registro y reenvío de tópicos con CoppeliaSim)
  * `rosgame_msgs` (definición de `RosgameTwist` y `RosgamePoint`)
  * `rosgame_scenes` (escenas de simulación `coin_chase.ttt` y `survival_square_2026.ttt`)

---

## Instalación y compilación

Con los paquetes base (`rosgame_bridge`, `rosgame_msgs` y `rosgame_scenes`) ya presentes en `~/rosgame_ws/src/`, clona este repositorio como paquete `team_04` y compila el workspace:

```bash
cd ~/rosgame_ws/src
git clone https://github.com/chema282/rosgame-cronobot-botroyale-ros2.git team_04
cd ~/rosgame_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to team_04
source install/setup.bash
```

---

## Ejecución paso a paso

1. **Inicia CoppeliaSim** y carga la escena correspondiente (`coin_chase.ttt` para Crono Bot o `survival_square_2026.ttt` para Bot Royale), pulsando **Play** para iniciar la simulación.
2. **Lanza el puente y el jugador deseado** (solo uno por partida):

```bash
# Juego 1: Crono Bot (coin_chase.ttt)
ros2 launch team_04 racer_launch.py

# Juego 2: Bot Royale (survival_square_2026.ttt)
ros2 launch team_04 warrior_launch.py
```

Si `rosgame_bridge` ya se encuentra en ejecución (por ejemplo, en una arena multi-equipo o en pruebas *self-play* con múltiples instancias), lanza directamente el nodo:

```bash
ros2 run team_04 racer
ros2 run team_04 warrior
```

---

## Estructura del paquete

```text
rosgame-cronobot-botroyale-ros2/
├── docs/
│   ├── cronobot-demo.gif        # Demostración en CoppeliaSim (coin_chase.ttt)
│   └── botroyale-demo.gif       # Demostración self-play (survival_square_2026.ttt)
├── launch/
│   ├── racer_launch.py          # Lanza rosgame_bridge + team_04_racer
│   └── warrior_launch.py        # Lanza rosgame_bridge + team_04_warrior
├── resource/
│   └── team_04                  # Marcador de índice ament_python
├── team_04/
│   ├── __init__.py
│   ├── racer.py                 # Nodo RacerNode (Crono Bot · 20 Hz)
│   └── warrior.py               # Nodo WarriorNode (Bot Royale · 10 Hz)
├── package.xml
├── setup.cfg
├── setup.py
├── .gitignore
├── LICENSE
└── README.md
```

---

## Créditos y contexto

Proyecto en equipo (`team_04`) desarrollado en la asignatura **Control y Programación de Robots (CyPR)** del Grado en Ingeniería Electrónica, Robótica y Mecatrónica de la **Universidad de Málaga**. La infraestructura de simulación, el puente ROS 2–CoppeliaSim (`rosgame_bridge`, `rosgame_msgs`) y las escenas base pertenecen al grupo **MAPIR (UMA)**.

## Autor

**José María López Sánchez** — Ingeniería Electrónica, Robótica y Mecatrónica (UMA)  
Portfolio: [chema282.github.io](https://chema282.github.io) · GitHub: [@chema282](https://github.com/chema282)

## Licencia

Distribuido bajo licencia [MIT](LICENSE).
