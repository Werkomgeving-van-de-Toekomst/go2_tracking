# SDK2 Tracking - UWB Tag Tracker

UWB tracking systeem voor de Unitree Go2 robot. De robot volgt automatisch een UWB tag.

## Project Structuur

```
sdk2_tracking/
├── CMakeLists.txt           # Build configuratie
├── README.md                # Deze documentatie
├── run_tracker.sh           # Start script
└── src/
    ├── uwb_subscriber.cpp   # UWB data uitlezen (debug)
    └── uwb_tracker.cpp      # Tracking controller
```

## Snel Starten

```bash
# Bouwen (eenmalig)
cd /home/unitree/sdk2_tracking
mkdir build && cd build
cmake ..
make

# Tracker starten
./run_tracker.sh
```

## Gebruik

### Tracker (robot volgt tag)

```bash
# Auto mode - start direct (aanbevolen)
./uwb_tracker enP8p1s0 --auto

# App mode - wacht op Unitree Go App
./uwb_tracker enP8p1s0
```

### Subscriber (alleen data bekijken)

```bash
./uwb_subscriber enP8p1s0
```

## Commando Opties

| Optie | Beschrijving |
|-------|--------------|
| `--auto` | Start tracking direct zonder app (aanbevolen) |
| geen | Wacht tot tracking in app is ingeschakeld |

## Tracking Configuratie

Parameters in `src/uwb_tracker.cpp` (regel 48-55):

| Parameter | Standaard | Beschrijving |
|-----------|-----------|--------------|
| `target_distance` | 1.5 m | Gewenste afstand tot tag |
| `distance_tolerance` | 0.2 m | Acceptabele afwijkingsmarge |
| `max_linear_speed` | 0.3 m/s | Max voor-/achterwaartse snelheid |
| `max_angular_speed` | 0.5 rad/s | Max rotatie snelheid |
| `linear_kp` | 0.3 | P-gain voor afstand |
| `angular_kp` | 0.8 | P-gain voor hoek |
| `data_timeout_ms` | 500 ms | Timeout voor veiligheidsstop |

## Veiligheidsfuncties

1. **Data timeout** - Stopt robot als >500ms geen UWB data
2. **Snelheidslimiet** - Alle commando's geclamped tot max waarden
3. **Balance stand** - Robot start in stabiele stand

## Controller Algoritme

```
vx   = kp_dist × (distance - target)    // Vooruit/achteruit
vy   = 0.1 × y                          // Lateraal centreren
vyaw = kp_angle × atan2(y, x)           // Rotatie naar tag
```

## UWB Data Velden

| Veld | Eenheid | Beschrijving |
|------|---------|--------------|
| `orientation_est` | rad | Azimut hoek (β) |
| `pitch_est` | rad | Elevatie hoek (α) |
| `distance_est` | m | Rechtlijnige afstand (r) |
| `yaw_est` | rad | Tag orientatie |
| `tag_roll/pitch/yaw` | rad | Tag IMU |
| `base_roll/pitch/yaw` | rad | Robot IMU |
| `enabled_from_app` | 0/1 | Tracking in app ingeschakeld |

## Coördinatensysteem

Bolcoördinaten → Cartesiaans:

```
x = r × cos(α) × cos(β)   // Voorwaarts
y = r × cos(α) × sin(β)   // Links
z = r × sin(α)            // Omhoog
```

## SportClient API

| Functie | Beschrijving |
|---------|--------------|
| `BalanceStand()` | Robot in balans stand |
| `Move(vx, vy, vyaw)` | Velocity commando sturen |
| `StopMove()` | Alle beweging stoppen |

## Network Interface

Zoek je interface:
```bash
ip addr
```

| Interface | IP | Gebruik |
|-----------|-----|---------|
| `enP8p1s0` | 192.168.123.x | Ethernet naar robot |
| `eth0` | - | Ethernet (alternatief) |
| `wlan0` | - | WiFi |

## Foutoplossing

### Library not found
```bash
export LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH
```

### Geen UWB data
- Controleer of UWB module is aangesloten
- Controleer network interface
- Controleer of tag is ingeschakeld

### Robot beweegt niet
- Gebruik `--auto` optie
- Controleer of robot in balance stand is
- Controleer SportClient verbinding

## Bestanden

### run_tracker.sh
Start script met library path ingesteld.

### uwb_tracker.cpp
Hoofdprogramma met:
- UWB subscriber
- SportClient voor beweging
- P-controller voor tracking
- Veiligheids timeout

### uwb_subscriber.cpp
Debug tool om UWB data te bekijken zonder robot te bewegen.

## Vereisten

- Unitree SDK2 geïnstalleerd
- DDS libraries (CycloneDDS)
- Unitree Go2 robot met UWB module
- UWB tag

## Versie

- Datum: 2025-02-20
- SDK: unitree_sdk2
- Robot: Go2
