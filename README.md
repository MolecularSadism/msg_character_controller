# msg_character_controller

[![Crates.io](https://img.shields.io/crates/v/msg_character_controller.svg)](https://crates.io/crates/msg_character_controller)
[![Documentation](https://docs.rs/msg_character_controller/badge.svg)](https://docs.rs/msg_character_controller)
[![License](https://img.shields.io/crates/l/msg_character_controller.svg)](LICENSE-MIT)

An advanced 2D **floating rigidbody character controller** for the [Bevy](https://bevyengine.org) game engine with physics backend abstraction.

## Features

- **Floating rigidbody** - Hovers above ground using a spring-damper system rather than resting directly on surfaces
- **Physics backend** - Uses [Avian2D](https://github.com/Jondolf/avian) physics engine (formerly XPBD)
- **Movement system** - Walking with slope handling, flying/jetpack propulsion
- **Walking force** - Optional mass-based force cap, and a drive that scales with partial walk intent
- **Jumping** - With coyote time, input buffering, and variable height (hold to jump higher)
- **Wall mechanics** - Wall jumping and wall clinging with configurable dampening
- **Stair stepping** - Automatic step climbing with shapecast detection
- **Gravity-relative directions** - Supports non-standard gravity (e.g., spherical planets)

## Installation

```toml
[dependencies]
msg_character_controller = { git = "https://github.com/MolecularSadism/msg_character_controller", tag = "v0.10.0" }
avian2d = { git = "https://github.com/avianphysics/avian", rev = "b620b67121def1a88a9eb272763aa24e7d594ccc" }
```

## Quick Start

```rust
use bevy::prelude::*;
use avian2d::prelude::*;
use msg_character_controller::prelude::*;

fn main() {
    App::new()
        .add_plugins(DefaultPlugins)
        .add_plugins(PhysicsPlugins::default())
        .add_plugins(CharacterControllerPlugin::<Avian2dBackend>::default())
        .add_systems(Startup, spawn_character)
        .add_systems(Update, handle_input)
        .run();
}

fn spawn_character(mut commands: Commands) {
    commands.spawn((
        Transform::from_xyz(0.0, 100.0, 0.0),
        CharacterController::new(),
        ControllerConfig::default(),
        Collider::capsule(8.0, 4.0), // height, radius
        LockedAxes::ROTATION_LOCKED,
    ));
}

fn handle_input(
    keyboard: Res<ButtonInput<KeyCode>>,
    mut query: Query<&mut MovementIntent>,
) {
    for mut intent in &mut query {
        let walk = keyboard.pressed(KeyCode::KeyD) as i32
                 - keyboard.pressed(KeyCode::KeyA) as i32;
        intent.set_walk(walk as f32);
        intent.set_jump_pressed(keyboard.pressed(KeyCode::Space));
    }
}
```

## Core Components

| Component | Purpose |
|-----------|---------|
| `CharacterController` | Central hub for state: collision data, timers, gravity. Auto-inserts required physics components. |
| `ControllerConfig` | Tunable parameters: float height, speeds, jump settings |
| `MovementIntent` | Input abstraction: walk, fly, jump_pressed |
| `CasterDisabled` | Holds the character's shape casts off while its body keeps simulating |
| `CharacterSensors` | Per-character sensor cast requests and the backend's readings (inserted automatically) |

## Physics Backends

The controller talks to physics only through the `CharacterPhysicsBackend`
trait, so a backend can live outside this crate. Ground, wall, ceiling and
stair detection is backend-neutral (`msg_character_controller::sensors`): the
controller decides what to cast and what a hit means, and the backend only
sweeps shapes. A backend implements, besides the body accessors (velocity,
forces, mass, rotation, position, ...):

- `cast_shape(world, &ShapeCastQuery) -> Option<SensorHit>`: sweep a segment
  from a world-space origin along a direction, keep colliders whose
  memberships share a bit with the mask, skip the casting character, return
  the nearest hit (entity, distance, surface normal).
- optionally `get_collider_radius`, `get_collider_bottom_offset`,
  `get_collision_groups`, `is_body_disabled`, `is_rotation_locked`.

By default the controller calls `cast_shape` for every enabled cast each fixed
step (`SensorCastMode::Immediate`). The bundled `Avian2dBackend` instead keeps
persistent `ShapeCaster` child entities that Avian runs in parallel during its
physics step (`SensorCastMode::Persistent`).

## Configuration

The controller is highly configurable through `ControllerConfig`:

```rust
let config = ControllerConfig::default()
    .with_float_height(6.0)          // Height to hover above ground
    .with_spring(300.0, 13.0)        // Spring strength and damping
    .with_max_speed(150.0)           // Maximum walk speed
    .with_jump_speed(120.0)          // Jump impulse strength
    .with_coyote_time(0.15)          // Time after leaving ground where jump still works
    .with_wall_jumping(true);        // Enable wall jumping
```

## Gravity

The controller manages gravity internally through `CharacterController::gravity`:

```rust
// Standard downward gravity (default)
CharacterController::new()

// Custom gravity for spherical planets
CharacterController::with_gravity(Vec2::new(0.0, -500.0))
```

Use `set_gravity()` at runtime for dynamic gravity (e.g., spherical worlds):

```rust
fn update_gravity(mut query: Query<(&Transform, &mut CharacterController)>) {
    for (transform, mut controller) in &mut query {
        // Point toward planet center
        let to_center = -transform.translation.truncate();
        controller.set_gravity(to_center.normalize() * 980.0);
    }
}
```

## Examples

Run the examples with:

```bash
cargo run --example platform_box --features examples
cargo run --example spherical_planet --features examples
```

## Bevy Version Compatibility

| `msg_character_controller` | Bevy | `avian2d` | `rapier2d` |
|----------------------------|------|-----------|------------|
| 0.10                       | 0.19 | git main (`b620b67`) | -  |
| 0.9                        | 0.19 | git main (`b620b67`) | -  |
| 0.8                        | 0.19 | git main (`b620b67`) | -  |
| 0.5                        | 0.18 | 0.6       | -          |
| 0.3                        | 0.18 | 0.5       | -          |
| 0.2                        | 0.17 | 0.4       | 0.32       |
| 0.1                        | 0.16 | -         | 0.31       |

## License

Dual-licensed under either:

* MIT License ([LICENSE-MIT](LICENSE-MIT) or <http://opensource.org/licenses/MIT>)
* Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or <http://www.apache.org/licenses/LICENSE-2.0>)

at your option.
