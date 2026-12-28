# tearVRdown-multiplayer

![tearVRdown-multiplayer](preview_mp.jpg)

A **VR & Multiplayer Co-op** mod for **Teardown** powered by **SteamVR / OpenXR**. Play solo or with friends using physical VR hands, wall climbing, gravity gloves, physical melee, active-ragdoll body physics, interactive vehicle & crane cockpits, an in-headset 3D settings menu (**EN / RU**), and a **Mod SDK (API v6)** for third-party Teardown mods.

> **Requirement:** Requires **tearVRdown-Runtime** (the native SteamVR/OpenXR runtime) to play in VR.

---

## Installation

1. Subscribe to **tearVRdown-multiplayer** on the [Steam Workshop](https://steamcommunity.com/sharedfiles/filedetails/?id=3857265374).
2. Download and run **tearVRdown-Runtime** with SteamVR / OpenXR.
3. Launch **Teardown**, enable **tearVRdown-multiplayer** in the Mod Manager, and start any campaign, sandbox, or multiplayer map.

---

## Features

### Physical Hands, Grabbing, Climbing & Melee
- **Two-Handed Grabbing & Throwing**: Pick up light and medium objects naturally with one hand, lift or drag heavy objects with two hands, and throw props with a wrist flick.
- **Gravity Gloves**: Point at distant objects (up to 10 m) and pull them straight into your hand.
- **Two-Handed Wall Climbing**: Climb walls and heavy objects with both hands, catch falls with wall-slide braking, and fling yourself onto ledges.
- **Physical Melee & World Interaction**: Smash voxels and knock objects around by swinging the sledgehammer, tools, held props, or bare fists. Push open doors, gates, drawers, and levers directly with your hands.
- **Active-Ragdoll Body & Full Ragdoll Mode**: Physical body and leg simulation with voxel collisions, plus a toggleable **Full VR Ragdoll** mode.

### VR Tools & Weapons
- **Hand-Aimed Firearms & Tools**: Aim and fire guns, shotgun, rifle, rocket launcher, spraycan, blowtorch, extinguisher, leafblower, pipebomb, plank, wire, bomb, booster, and explosive directly from your VR hands — with laser sights, recoil, two-handed foregrip support, and on-weapon ammo counters.
- **Bare-Hands Mode**: Holster your active tool anytime to climb, grab, push, and punch freely.
- **Workshop Tool Support**: Works with both vanilla and Workshop tools.

### Interactive Vehicles, Cranes & Armed Vehicles
- **3D Voxel Cockpit Controls**: Grab and turn the 3D steering wheel (or switch to stick driving), pull the gear shifter, handbrake, cabin exit handle, machinery joystick, crane hook button, and weapon pull-cord.
- **Driving Comfort & Visibility**:
  - **Horizon Lock** keeps your view level during rolls and flips.
  - **Clear Vehicle Glass** hides cabin glass locally in VR for better visibility without affecting teammates.
  - Lean out of windows while driving.

### Multiplayer Co-op
- **Synced VR Avatars**: Teammates see your head, hands, arms, body posture, and cockpit actions in real time.
- **Synced Tool Effects**: Spraycan mist, blowtorch flame/sparks, extinguisher foam, leafblower stream, armed pipebomb sparks, laser sights, and gravity-glove beams are visible to everyone.
- **Co-op Tools**: Place 3D world pings for teammates and toggle **Friendly Fire** (host only).

### 3D In-Headset Menu, Diegetic HUD & Comfort
- **3D VR Settings Menu (EN / RU)**: Everything is configured right inside VR — FOV, render scale, stereo mode (**Mono** / **Depth Stereo** / **Alternate-Eye**), turn mode, comfort vignette, locomotion, left-handed mode, seated/standing mode, comfort setup wizard, and third-party mod options.
- **Diegetic HUDs**:
  - **Wrist Watch**: Health, active tool, and timer on your off-hand wrist.
  - **Spatial HUD**: Peripheral damage, fire, and alarm indicators.
  - **Weapon Ammo Counter**: Live ammo display mounted directly on weapons.
- **Comfort Options**: Smooth walking or arc teleport, snap or smooth turning, adjustable comfort vignette (for movement, turns, and crashes), left-handed mode, and seated/standing mode.

---

## VR Controls

*(Right-handed layout; Left-Handed mode in the VR menu swaps hands and sticks.)*

| Input | Action |
| --- | --- |
| **Left Stick** | Move (Walk / Arc Teleport) · Click: Sprint |
| **Right Stick** | Snap / Smooth Turn · Click: Toggle Full Ragdoll (on foot) or Recenter View (in vehicle) |
| **Right Trigger** | Use / Fire Tool (or Accelerate in vehicle) |
| **Left Trigger** | Interact / Use Screens |
| **Left / Right Grip** | Grab Props, Gravity Gloves (aim + Grip), Climb Walls, Grab Steering Wheel & Cockpit Levers |
| **A (Right Primary)** | Jump |
| **B (Right Secondary)** | Tap: Crouch · Hold: Map · Detonate Bomb / Booster |
| **X / Y (Left Primary / Secondary)** | Tap: Previous / Next Tool |
| **Hold Y** or **X + Y** | Toggle Bare-Hands Mode |
| **Left Menu Button** | Tap: Pause Menu · Hold: Open / Close 3D VR Settings Menu |
| **Hold X** | Alternate Toggle for 3D VR Settings Menu (if SteamVR captures Left Menu) |

---

## Mod SDK (API v6)

Third-party Teardown mods (custom weapons, bows, mechs, horror maps, custom vehicles, 3D menus, asymmetric co-op modes) can integrate with **tearVRdown-multiplayer** using [vr_sdk.lua](vr_sdk.lua) while staying completely safe for flat-screen players.

- **Documentation**: [MOD_API.md](MOD_API.md) (English) · [MOD_API_RU.md](MOD_API_RU.md) (Русский)
- **Examples** (`examples/`):
  - [01_vr_bow.lua](examples/01_vr_bow.lua) — Two-handed VR bow & arrows
  - [02_vr_holsters_and_gestures.lua](examples/02_vr_holsters_and_gestures.lua) — Body holsters & gesture triggers
  - [03_vr_3d_menu.lua](examples/03_vr_3d_menu.lua) — 3D UI panels, buttons, sliders & radial menus
  - [04_coop_giant_vs_tiny.lua](examples/04_coop_giant_vs_tiny.lua) — Giant vs tiny co-op scaling
  - [05_custom_melee_and_cockpit.lua](examples/05_custom_melee_and_cockpit.lua) — Custom melee weapons & tagged vehicle controls
