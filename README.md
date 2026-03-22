# Pioneer 3-AT — Autonomous Rover (Aleph Hackathon 2026)

Autonomous sample-collection rover simulated in Webots R2025a.
Robot: **Pioneer 3-AT** (4WD all-terrain) with LIDAR, GPS, and InertialUnit.

---

## Environment Description

| Parameter | Value |
|---|---|
| Arena size | 60 m × 60 m (3 600 m²) |
| Wall height | 0.8 m |
| Floor | Sandy ground texture |
| Obstacles | 40 cylindrical pillars (radius 0.4 m / diameter 80 cm), randomized at startup |
| Sample (extraction rug) | 0.8 m × 0.8 m green marker, 1 active at a time |
| Sample min distance from start | ≥ 2 m from (0, 0) |
| Sample detection radius | 8.0 m |
| Sample collection radius | 0.5 m (50 cm) |
| Base zone | 1.5 m × 1.5 m red carpet at corner (-25, -25) |
| Collection goal | 3 samples → return to base |

**Bird's-eye view layout**

```
+------------------------------------------------------------+
|                    60 m × 60 m arena                       |
|   ●   ●     ●        ●    ●     ●       ●     ●      ●    |
|         ●       ●         ●        ●        ●             |
|  ●            ●     ●          ●       ●         ●        |
|      ●   ●         [G]    ●       ●        ●    ●         |
|  ●         ●    ●       ●       ●      ●        ●         |
|       ●       ●      [★]    ●        ●      ●             |
|  ●       ●        ●       ●     ●        ●      ●         |
|[B]  ●      ●         ●       ●      ●       ●             |
+------------------------------------------------------------+
● = obstacle (cylinder, ø 80 cm)
[G] = sample/goal — green rug (randomized, ≥ 2 m from start)
[★] = robot start (0, 0)
[B] = base zone — red carpet at corner (-25, -25)
```

---

## System Architecture

```
┌─────────────────────────────────────────────────────────┐
│                    SENSORS (Perceive)                    │
│                                                          │
│  Sick LMS 291 LIDAR ──► 180° range scan, 181 points     │
│       (obstacle detection, Braitenberg avoidance)        │
│                                                          │
│  GPS ──────────────────► own position (x, y) in metres  │
│                                                          │
│  InertialUnit ─────────► yaw angle (radians)            │
│                           heading error computation      │
└────────────────────────┬────────────────────────────────┘
                         │
┌────────────────────────▼────────────────────────────────┐
│                  DECISION (Decide)                       │
│                                                          │
│  5-state machine:                                        │
│  EXPLORE → NAVIGATE → AVOID → COLLECT → RETURN          │
│                                                          │
│  Perceive input → evaluate transitions → select state   │
└────────────────────────┬────────────────────────────────┘
                         │
┌────────────────────────▼────────────────────────────────┐
│                   ACTUATORS (Act)                        │
│                                                          │
│  4 × wheel motors ─────► differential-style speed cmd   │
│  Status LED ───────────► color encodes current state    │
└─────────────────────────────────────────────────────────┘
```

### LED State Encoding

| Color | State | Meaning |
|---|---|---|
| 🔵 Blue | EXPLORE | Searching for sample |
| 🟢 Green | NAVIGATE | Heading to detected sample |
| 🔴 Red | AVOID | Obstacle in path, evading |
| 🟡 Yellow | COLLECT | Stopped, extracting sample (10 s) |
| ⚪ White | RETURN | All samples collected, going to base |

---

## Control Loop — Pseudocode

```
FUNCTION main_loop():
  WHILE mission_active:

    ── 1. PERCEIVE ──────────────────────────────────────────
    distances  ← LIDAR.getRangeImage()           // 181 readings
    position   ← GPS.getValues()                 // (x, y)
    yaw        ← InertialUnit.getRollPitchYaw()  // heading (rad)
    obstacle   ← braitenberg_sum(distances)      // scalar threat level

    // Passive sample detection (simulates proximity sensor)
    IF known_goal = NULL AND dist(position, rug) < DETECTION_RANGE:
        known_goal ← rug.getPosition()
        PRINT "[DETECT] Sample found"

    ── 2. DECIDE — state machine ────────────────────────────
    state ← determine_state(obstacle, known_goal, position, state)

    ── 3. ACT ───────────────────────────────────────────────
    (left, right) ← select_action(state)
    motors.setVelocity(left, right)
    LED.set(state_color[state])

    WAIT(TIME_STEP = 32 ms)
```

---

## State Machine

```
                     startup
                        │
                        ▼
              ┌─────────────────┐
              │    EXPLORE      │◄──────────────────────────┐
              │  (blue LED)     │                           │
              │ random walk     │                           │
              └────────┬────────┘                           │
                       │ rug within 8 m                     │
                       ▼                                    │
              ┌─────────────────┐                           │
     obstacle │    NAVIGATE     │ obstacle                  │
    cleared   │  (green LED)    │ detected                  │
        ┌─────┤ GPS heading ctrl├─────┐                     │
        │     └────────┬────────┘     │                     │
        │              │ dist < 0.5 m │                     │
        │              ▼              ▼                     │
        │     ┌─────────────────┐ ┌──────────────┐         │
        │     │    COLLECT      │ │    AVOID     │         │
        │     │  (yellow LED)   │ │  (red LED)   │─────────┘
        │     │ stopped, 10 s   │ │ Braitenberg  │  obstacle
        │     └────────┬────────┘ └──────────────┘  cleared
        │              │ done
        │    ┌─────────┴──────────┐
        │    │  samples < MAX ?   │
        │    └────┬───────────────┘
        │    yes  │         no
        │         │          ▼
        └─────────┘  ┌───────────────┐
       (new rug, loop)│    RETURN     │
                      │  (white LED)  │
                      │ head to (0,0) │
                      └──────┬────────┘
                             │ dist < 0.5 m
                             ▼
                      MISSION COMPLETE
```

### Transition Table

| From | Condition | To |
|---|---|---|
| EXPLORE | `dist_to_rug < 8.0 m` (detected) | NAVIGATE |
| EXPLORE | `obstacle > 0.1 AND dist_to_goal > 4 m` | AVOID |
| NAVIGATE | `dist_to_goal < 0.5 m` | COLLECT |
| NAVIGATE | `obstacle > 0.1 AND dist_to_goal > 4 m` | AVOID |
| AVOID | obstacle cleared | NAVIGATE or EXPLORE |
| COLLECT | `10 s elapsed AND samples < 3` | EXPLORE (new rug) |
| COLLECT | `10 s elapsed AND samples >= 3` | RETURN |
| RETURN | `dist_to_base < 0.5 m` | MISSION COMPLETE |

---

## Action Logic

### EXPLORE
```
IF step >= next_turn OR obstacle > threshold:
    explore_heading ← random(-π, π)
    next_turn       ← step + 3 s worth of steps
err   = wrap_pi(explore_heading − yaw)
left  = CRUISE − K·err
right = CRUISE + K·err
```

### NAVIGATE / RETURN
```
heading_des = atan2(goal_y − y, goal_x − x)   // standard math convention
err         = wrap_pi(heading_des − yaw)
left        = CRUISE − K·err
right       = CRUISE + K·err
```

### AVOID (Braitenberg)
```
FOR each left-half LIDAR ray i:
    IF range[i] < threshold:
        left_sum  += gauss(i) × (1 − range[i]/max_range)
FOR each right-half ray j (mirrored):
    IF range[j] < threshold:
        right_sum += gauss(j) × (1 − range[j]/max_range)

speed_factor = (1 − 0.9·obstacle) × MAX_SPEED / obstacle
left  = speed_factor × left_sum
right = speed_factor × right_sum
```

### COLLECT
```
motors ← 0          // fully stopped
LED    ← YELLOW
WAIT 10 s (step counter — no sleep())
```

---

## Configuration Values (Team Report)

| Parameter | Value used |
|---|---|
| Área del mapa (m × m) | 60 × 60 (3 600 m²) |
| Cantidad de obstáculos | 40 |
| Tamaño de cada obstáculo | Cilindro, diámetro 80 cm (radio 40 cm) |
| Diámetro / tamaño del robot | Pioneer 3-AT: ~53 cm × 38 cm |
| Radio de recolección | 50 cm |
| Cantidad de muestras | 1 activa a la vez (3 por misión completa) |
| Distancia mínima muestra-inicio | ≥ 2 m desde (0, 0) |
| Tamaño de la zona base | 150 cm × 150 cm |
| Posición de la zona base | Esquina inferior-izquierda (-25, -25) |
| Plataforma de simulación | Webots R2025a |
| Sensores | Sick LMS 291 (LIDAR) + GPS + InertialUnit |
| Tiempo de extracción | 10 s |
| Distribución de obstáculos | Aleatorizada al inicio y con tecla R |

---

## Test Cases Coverage

| TC | Obligatorio | Descripción | Cómo se cumple | Métrica |
|---|---|---|---|---|
| TC-01 | ✅ | Navegación sin colisiones | LIDAR Braitenberg en estado AVOID desvía el robot ante cualquier obstáculo | colisiones = 0 |
| TC-02 | ✅ | Detección y recolección de muestra | Estado EXPLORE: robot no conoce posición de la muestra. La detecta cuando entra en radio de 8 m | muestras_recolectadas ≥ 1 |
| TC-03 | ✅ | Evasión de obstáculo en trayecto a objetivo | Con objetivo conocido (NAVIGATE), si hay obstáculo → AVOID; luego vuelve a NAVIGATE | colisiones = 0 y muestra_recolectada = true |
| TC-04 | ⭐ bonus | Recolección de múltiples muestras | El robot cicla automáticamente por 3 muestras antes de regresar a base | muestras_recolectadas ≥ 2 |
| TC-05 | ⭐ bonus | Regreso a zona base | Estado RETURN: navega a esquina (-25,-25) tras completar 3 muestras | distancia_final_a_base ≤ 50 cm |

---

## Source Code

```
pioneer3/
├── worlds/
│   └── pioneer3at.wbt              # Webots world (arena, obstacles, robot)
└── controllers/
    └── pioneer3at_obstacle_avoidance_with_lidar/
        └── pioneer3at_obstacle_avoidance_with_lidar.py   # Main controller
```

**Key constants** (top of controller):

| Constant | Value | Description |
|---|---|---|
| `TIME_STEP` | 32 ms | Simulation step |
| `MAX_SPEED` | 6.4 rad/s | Wheel speed limit |
| `CRUISING_SPEED` | 5.0 rad/s | Normal driving speed |
| `OBSTACLE_THRESHOLD` | 0.1 | LIDAR threat level to trigger AVOID |
| `DETECTION_RANGE` | 8.0 m | Rug detection radius |
| `GOAL_THRESHOLD` | 0.5 m | Considered "at" target |
| `HEADING_GAIN` | 3.0 | Proportional steering gain |
| `MAX_SAMPLES` | 3 | Samples before returning to base |
| `SAMPLE_WAIT_STEPS` | 312 steps (10 s) | Extraction duration |

---

## Running the Simulation

1. Open Webots R2025a
2. File → Open World → `pioneer3/worlds/pioneer3at.wbt`
3. Press Play
4. Watch the console for state transitions: `[EXPLORE]`, `[DETECT]`, `[NAVIGATE]`, `[COLLECT]`, `[RETURN]`
5. Press **R** at any time to reset: robot teleports to a random position, all obstacles re-randomize
