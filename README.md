# tearVRdown-multiplayer

![tearVRdown-multiplayer](preview_mp.jpg)

A `#version 2` **VR & Co-op** gameplay mod for **Teardown** powered by **SteamVR / OpenXR**. Play solo or in multiplayer with physical VR hands, wall climbing, gravity gloves, physical melee, active-ragdoll body physics, interactive vehicle & crane cockpits, a bilingual 3D in-headset menu (**EN / RU**), an in-VR weapon calibrator, and a full **Mod SDK (API v6)** for third-party Teardown mods.

> **Requirement:** Requires the native OpenXR/D3D12 runtime bridge (**tearVRdown-Runtime**, Protocol v1) to connect Teardown to your VR headset.

---

## Features

### VR Rendering & Stereo
- **Multiple Stereo Modes**:
  - **Mono (0%)** *(default)* — maximum clarity and FPS with zero stereo jitter.
  - **Depth Stereo (75% / 100%)** — smooth Z-buffer 3D stereo.
  - **Alternate-Eye (65% / 100%)** — true geometric 3D stereo (recommended at 90+ FPS).
- **Adjustable FOV & Resolution**: FOV presets (`60°–150°`, default `98°`) and render scale presets (`100% / 85% / 75% / 65%`).
- **Crash-Safe Settings Recovery**: Automatically backs up Teardown graphics/input options on VR start and restores them on exit or after a crash.

### Physical Hands, Climbing, Grabbing & Melee
- **Two-Handed Grabbing & Throwing**: 1:1 wrist-locked carry for light/medium props (up to `120 kg`), force-limited lifting/dragging for heavy objects (up to `~3500 kg` solo / `~7000 kg` two-handed), and natural wrist-flick throwing.
- **Gravity Gloves**: Half-Life: Alyx-style remote telekinesis tether and flick/pull for props up to `10 m` away (`2500 kg` cap).
- **Physical Two-Handed Wall Climbing**: Grab static and heavy dynamic voxel surfaces, catch falls with 1-hand/2-hand wall-slide braking, fling/mantle onto ledges, and auto-release if voxels under your grip are destroyed.
- **Physical Melee & Tactile World Interaction**:
  - Swing the sledgehammer, 16 calibrated blunt tools/weapons, held props, or bare fists to smash voxels and knock objects around.
  - Tactile surface haptics, soft anti-clip palm stop, bare-hand pushing of doors/gates/drawers/levers, and direct touch/grip world interaction.
- **Active-Ragdoll Body & Full VR Ragdoll**: Analytical 2-bone IK arms, active-ragdoll pelvis & 2-link leg solver with voxel collision, plus toggleable **Full VR Ragdoll** mode.

### VR-Native Tools & Weapons
- **Zero-Lag 2-Layer Tool Alignment**: Locks both vanilla and Workshop tools tightly to your VR hand on every rendered frame.
- **Hand-Aimed Tools & Firearms**:
  - Firearms (`gun`, `shotgun`, `rifle`, `rocket`) with 3D barrel laser sights, procedural recoil, two-handed foregrip support, and diegetic on-weapon ammo counters.
  - Hand-aimed `spraycan`, `blowtorch`, `extinguisher`, `leafblower`, armed & throwable `pipebomb`, plus VR construction/explosive tools (`plank`, `wire`, `bomb` with remote detonation, `booster`, `explosive`).
- **Bare-Hands Mode**: Holster active tools at any time to climb, grab, push, and punch freely.
- **In-VR Tool & Weapon Calibrator (`F9`)**: Visually align `gripPos/gripRot`, `muzzlePos/muzzleRot`, `foregrip`, and `meleeTip` directly inside VR, save calibrations across sessions, and export ready-to-paste `vrSdk.registerTool()` Lua code.

### Interactive VR Vehicles, Cranes & Armed Vehicles
- **3D Voxel Cockpit Controls** (`vox/`):
  - Physical **3D steering wheel** (switchable between physical hand steering and stick driving).
  - Grabbable **gear shifter**, **handbrake**, **cabin exit handle**, **machinery lift/swing joystick**, **crane hook button**, and **pull-cord** for armed vehicles.
- **Vehicle Comfort & Visibility**:
  - **Horizon Lock** keeps your view level during rolls and flips.
  - **Clear Vehicle Glass** locally hides cabin glass in VR without modifying vehicles for flat-screen/MP teammates.
  - Extended window leaning and full co-op cockpit animation replication.

### Multiplayer Co-op
- **Synced VR Avatars**: Quantized pose replication with adaptive interpolation for head, hands, arms, body posture, and vehicle cockpit controls.
- **Replicated Tool FX**: Teammates see and hear your spraycan mist, blowtorch flame/sparks, extinguisher foam, leafblower stream, armed pipebomb sparks, firearm laser sights, and gravity-glove tether beams.
- **Co-op Utilities**: 4-second **3D World Ping** for teammates, multi-player grab conflict protection, and a host-only **Friendly Fire** toggle.

### 3D In-Headset Menu, Diegetic HUD & Comfort Suite
- **3D VR Settings Menu** (**EN / RU**): 4-tab in-world laser-pointer menu (Display/HUD, Comfort/Turn, Controls/Pose, System/Co-op/Mods), a **Comfort Setup Wizard**, and a dedicated `MODS (N)` page for third-party VR mods.
- **Diegetic HUDs**:
  - **Wrist Watch HUD**: Health, active tool, and mission timer on your off-hand wrist.
  - **Spatial HUD**: Peripheral damage, fire, and alarm indicators.
  - **Weapon Ammo Counter**: Live ammo readout mounted on weapons.
- **Comfort Options**: Smooth Walk or Arc Teleport, Snap Turn (`15°–90°`) or Smooth Turn (`70–180°/s`), configurable Comfort Vignette (movement, turning, vehicle crashes), Left-Handed mode, Seated/Standing mode, and Soft/Hard Ragdoll camera.

---

## Installation

1. Install and set up **tearVRdown-Runtime** (the native OpenXR/D3D12 bridge DLL).
2. Place this mod folder inside your Teardown mods directory:
   ```text
   Documents/Teardown/mods/tearVRdown-multiplayer/
   ```
3. Launch Teardown with **tearVRdown-Runtime** active, enable **tearVRdown-multiplayer** in the Mod Manager, and load any campaign, sandbox, or multiplayer level.

---

## Controls

*(Right-handed layout shown; Left-Handed mode in the VR Menu swaps dominant/off-hand controls and sticks.)*

### VR Controllers
| Input | Action |
| --- | --- |
| **Left Stick** | Move (Walk or Arc Teleport) / Click: Sprint |
| **Right Stick** | Snap or Smooth Turn / Click: Toggle Full Ragdoll (on foot) or Recenter View (in vehicle) |
| **Right Trigger** | Use / Fire Tool (or Drive Gas in vehicle) |
| **Left Trigger** | Interact (`E`) / Use Screens |
| **Left / Right Grip** | Grab Props, Gravity Gloves (aim + Grip), Climb Walls, Grab Cockpit Wheel & Levers |
| **A (Right Primary)** | Jump |
| **B (Right Secondary)** | Tap: Crouch / Hold: Toggle Map / Detonate Bomb & Booster |
| **X / Y (Left Primary / Secondary)** | Tap: Previous / Next Tool |
| **Hold Y** or **X + Y** | Toggle Bare-Hands Mode |
| **Left Menu Button** | Tap: Pause Menu / Hold: Toggle 3D VR Settings Menu |
| **Hold X** | Alternate Toggle for 3D VR Settings Menu (useful when SteamVR captures Left Menu) |

### Desktop Hotkeys
| Key | Action |
| --- | --- |
| `F2` | Toggle 3D VR Settings Menu |
| `F3` | Cycle VR FOV preset (`60°–150°`) |
| `F4` | Cycle Render Scale (`100% / 85% / 75% / 65%`) |
| `F5` | Cycle Stereo Mode (`Mono` / `Depth Stereo` / `Alternate-Eye`) |
| `F6` | Toggle Comfort Vignette |
| `F7` | Toggle Smooth Turn / Snap Turn |
| `F9` | Toggle In-VR Tool & Weapon Calibrator |

---

## Third-Party Mod SDK (API v6)

**tearVRdown-multiplayer** includes a drop-in Lua SDK ([vr_sdk.lua](vr_sdk.lua)) so third-party Teardown mods (custom weapons, bows, mechs, horror maps, giant vs tiny co-op, custom vehicles, 3D UIs, Zero-G, physguns, multi-crew cockpits) can integrate natively with VR while staying safe for flat-screen players.

- **Documentation**: [MOD_API.md](MOD_API.md) (English) · [MOD_API_RU.md](MOD_API_RU.md) (Русский)
- **Starter Examples** (`examples/`):
  - [01_vr_bow.lua](examples/01_vr_bow.lua) — Two-handed VR bow & arrows
  - [02_vr_holsters_and_gestures.lua](examples/02_vr_holsters_and_gestures.lua) — Body holsters & gesture triggers
  - [03_vr_3d_menu.lua](examples/03_vr_3d_menu.lua) — Interactive 3D UI panels, buttons, sliders & radial menus
  - [04_coop_giant_vs_tiny.lua](examples/04_coop_giant_vs_tiny.lua) — Asymmetric giant vs tiny co-op scaling
  - [05_custom_melee_and_cockpit.lua](examples/05_custom_melee_and_cockpit.lua) — Custom melee weapons & tagged vehicle controls

---

## Project Structure

```text
├── info.txt              # Teardown mod manifest (v2, Gameplay)
├── main.lua              # Core client/render loops, input dispatch & VR lifecycle
├── vr_sdk.lua            # Drop-in Mod SDK (API v6) for third-party mods
├── MOD_API.md            # Mod SDK documentation (English)
├── MOD_API_RU.md         # Mod SDK documentation (Russian)
├── examples/             # 5 ready-to-copy #version 2 VR mod templates
├── vox/                  # Custom voxel models for 3D vehicle & crane cockpits
└── vr/
    ├── config.lua        # Constants, tool mappings, stereo/FOV/comfort presets
    ├── math.lua          # Vector/quaternion math & pose quantization
    ├── server.lua        # Authoritative co-op sync, locomotion, grab & physics
    ├── hands.lua         # 1st-person IK arms, local hands & remote VR avatars
    ├── climb_grab.lua    # Physical grabbing, throwing, gravity gloves & climbing
    ├── tools.lua         # 2-layer tool attachment & native weapon alignment
    ├── melee_weapons.lua # Physical melee, firearms, pipebomb & leafblower
    ├── hand_tools.lua    # Hand-aimed plank, wire, bomb, booster & explosive
    ├── world_interact.lua# Tactile haptics, anti-clip palm stop & door/prop pushing
    ├── vehicle.lua       # 3D cockpit wheel/levers, cranes, horizon lock & clear glass
    ├── ragdoll.lua       # Active-ragdoll body/legs solver & full VR ragdoll
    ├── ui_comfort.lua    # 3D VR menu (EN/RU), wrist/spatial/ammo HUDs & teleport
    ├── coop_gfx.lua      # Co-op VFX/SFX replication & 3D world pings
    ├── calibrator.lua    # In-VR tool/weapon calibrator & SDK exporter (F9)
    ├── mod_api.lua       # Public Mod API bridge (Registry & overrides)
    └── mod_api_ext.lua   # API v6 extensions (sockets, controls, skeleton, net draw)
```
