# Project Notes for Claude

## Overview

`msg_character_controller` is an advanced 2D **floating rigidbody character controller** for the Bevy game engine with physics backend abstraction. The controller hovers above the ground using a spring-damper system rather than resting directly on surfaces.

**Key Features:**
- Floating rigidbody that hovers above ground
- Spring-damper system for ground detection and height maintenance
- Physics backend using Avian2D (formerly XPBD)
- Movement intent system for player/AI control
- Jump with coyote time and input buffering
- Wall jumping and wall clinging
- Stair stepping
- Slope handling
- Gravity-relative directions (supports non-standard gravity like spherical planets)

## Avian2D Physics Integration

Detection is backend-neutral (`src/sensors.rs`): each step the controller writes six cast requests per character into `CharacterSensors` (ground, left/right wall, ceiling, stair, stair-ground), a backend fills in readings, and `detect_surroundings` turns them into floor/wall/ceiling/step state. A backend either answers each cast through `CharacterPhysicsBackend::cast_shape` (`SensorCastMode::Immediate`, the default) or keeps persistent casters of its own (`SensorCastMode::Persistent`).

The Avian backend is persistent: it spawns `ShapeCaster` child entities per character (marker components `GroundCaster` etc.), copies the requests onto them in `SensorSystems::Submit`, and reads their `ShapeHits` back in `SensorSystems::Cast`. Its `cast_shape` also works (one-shot `SpatialQuery`) and is tested against the persistent casters.

The controller systems run in `FixedUpdate` and accumulate forces into `ConstantForce` and `ConstantTorque` components, which Avian processes in its physics schedule.

Avian offers no marker for switching a caster off — the only lever is the `enabled` field on `ShapeCaster`/`RayCaster`, and a disabled caster reports no hits rather than stale ones. Avian runs every *enabled* caster each step whatever the parent body does, so the flag must be written, not filtered.

`CasterDisabled` is that lever: a sparse-set marker on the character; the request system marks every cast `enabled = !(caster_disabled || body_disabled)` each Preparation step (body disabled = `CharacterPhysicsBackend::is_body_disabled`, Avian: `RigidBodyDisabled`), and the Avian backend copies the flag onto its `ShapeCaster`s. `RigidBodyDisabled` implies the hold, so hosts that disable a body need not remember it. Use `CasterDisabled` for a body that still simulates but whose contacts nothing reads — a scripted or transform-driven character.

## Architecture

### Core Components

| Component | Purpose |
|-----------|---------|
| `CharacterController` | Central hub for state: collision data, timers, gravity, force accumulation |
| `ControllerConfig` | Tunable parameters organized into substructs (see below) |
| `MovementIntent` | Input abstraction: walk, fly, jump_pressed |
| `StairConfig` | Optional stair stepping configuration |
| `CollisionData` | Stores raycast hit info (distance, normal, point, entity) |
| `CharacterSensors` | Required by `CharacterController`: per-kind `SensorCast` requests and `SensorReading`s (`src/sensors.rs`) |
| `FlightFrame` | Orthonormal `up`/`right` basis flying intent is expressed in (`src/flight.rs`) |
| `FlightOrientation` | Optional per-actor `{frame, confidence}` a host writes each tick to fly by a sampled up; actors without it keep the fixed-up path |

### Physics Backend Trait

`CharacterPhysicsBackend` (`src/backend/traits.rs`) abstracts physics engine operations:
- `get_velocity`, `set_velocity`, `apply_impulse`, `apply_force`
- `get_mass`, `get_principal_inertia`
- `get_rotation`, `get_angular_velocity`, `apply_torque`
- `cast_shape` (required), `sensor_cast_mode`, `get_collider_radius`, `get_collider_bottom_offset`, `get_collision_groups`, `is_body_disabled`, `is_rotation_locked`

All methods take `&World`/`&mut World` and run from exclusive systems on the main thread, so a backend may hold a `!Send` physics world. `tests/fake_backend.rs` is an engine-free implementation.

The Avian2D implementation is in `src/backend/avian.rs` behind the `avian2d` feature (default).

### System Phases

Systems run in `FixedUpdate` in six ordered phases via `CharacterControllerPhaseSystems`:

1. **Preparation** - Process jump state (edge detection), tick timers, remove expired jump requests
2. **Sensors** - Backend fills sensor readings (`SensorSystems::Cast`), then backend-neutral ground/wall/ceiling/stair detection (`SensorSystems::Detect`); requests are written in Preparation (`SensorSystems::Request`, then `Submit`)
3. **IntentEvaluation** - Update timers, determine jump type, evaluate intent flags
4. **ForceAccumulation** - Accumulate spring force, stair climb force, gravity, upright torque
5. **IntentApplication** - Apply fall gravity, jump impulse, walk impulse, fly impulse, wall clinging
6. **FinalApplication** - Apply accumulated forces to physics (runs in Avian backend plugin)

### ControllerConfig Substructs

`ControllerConfig` is organized into logical substructs accessed as `config.substruct.field`:

| Substruct | Fields | Purpose |
|-----------|--------|---------|
| `floating: FloatingConfig` | `float_height`, `grounding_distance`, `surface_detection_distance`, `grounding_strength` | Core hovering mechanics |
| `spring: SpringConfig` | `strength`, `damping`, `max_force`, `max_velocity`, `jump_filter_duration` | Spring-damper system |
| `walking: WalkingConfig` | `max_speed`, `acceleration`, `friction`, `air_control`, `air_friction`, `wall_clinging`, `wall_clinging_dampening`, `wall_clinging_dampen_upward`, `max_slope_angle`, `uphill_gravity_multiplier`, `max_force`, `intent_force_scaling` | Ground movement, wall clinging, slopes, walking force cap and intent scaling |
| `flying: FlyingConfig` | `max_speed`, `vertical_speed_ratio`, `acceleration`, `vertical_acceleration_ratio`, `gravity_compensation`, `damping` | Aerial propulsion; `thrust()`/`converged_axes()` drive `FlightOrientation` actors (per-axis accel to cap, isotropic as gravity confidence falls) |
| `jumping: JumpingConfig` | `speed`, `coyote_time`, `buffer_time`, `fall_gravity`, `cancel_window`, `fall_gravity_duration`, `recently_jumped_duration`, `max_ascent_duration`, `upward_velocity_compensation` | Core jump mechanics |
| `wall_jumping: WallJumpingConfig` | `enabled`, `angle`, `velocity_compensation`, `retain_height`, `movement_block_duration` | Wall jump specifics |
| `upright: UprightTorqueConfig` | `enabled`, `strength`, `damping`, `target_angle`, `max_torque`, `max_angular_velocity` | Rotation stabilization |
| `sensors: SensorConfig` | `ground_cast_multiplier`, `ground_cast_width`, `wall_cast_multiplier`, `wall_cast_height`, `ceiling_cast_multiplier`, `ceiling_cast_width` | ShapeCaster dimensions |

Top-level builder methods remain for convenience (e.g., `config.with_float_height(6.0)`).

## Key Files

| File | Description |
|------|-------------|
| `src/lib.rs` | Plugin definition, system set ordering, system registration |
| `src/config/mod.rs` | `CharacterController`, `ControllerConfig`, `StairConfig`, `JumpType` |
| `src/config/*.rs` | Config substruct definitions (`floating.rs`, `spring.rs`, `walking.rs`, etc.) |
| `src/flight.rs` | `FlightFrame`, `FlightOrientation` — gravity-independent flight basis |
| `src/intent.rs` | `MovementIntent`, `JumpRequest` |
| `src/systems.rs` | All controller systems (spring, gravity, movement, jump, etc.) |
| `src/backend/traits.rs` | `CharacterPhysicsBackend` trait |
| `src/sensors.rs` | Backend-neutral sensor requests, immediate casts, detection |
| `src/backend/avian.rs` | Avian2D backend implementation, persistent `ShapeCaster` sync/readback |
| `src/collision.rs` | `CollisionData` struct |

## Building & Running

```bash
# Run tests
cargo test

# Run examples (uses Avian2D physics)
cargo run --example platform_box
cargo run --example spherical_planet

# Build documentation
cargo doc --open
```

## Testing

Integration tests are in `tests/avian2d.rs`; `tests/fake_backend.rs` runs the detection on a scripted, engine-free backend (also with `--no-default-features`). `benches/sensors.rs` times a full step with 64/512 Avian characters. Tests use a minimal Bevy app with Avian2D physics:

```rust
fn create_test_app() -> App {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins);
    app.add_plugins(TransformPlugin);
    app.add_plugins(PhysicsPlugins::default());
    app.add_plugins(CharacterControllerPlugin::<Avian2dBackend>::default());
    app.insert_resource(Time::<Fixed>::from_hz(60.0));
    app.finish();
    app.cleanup();
    app
}
```

The controller manages gravity internally via `CharacterController::gravity`.

## Common Patterns

### Spawning a Character

```rust
commands.spawn((
    Transform::from_translation(position.extend(0.0)),
    CharacterController::new(),  // or ::with_gravity(custom_gravity)
    ControllerConfig::default(), // or ::player() / ::ai()
    Collider::capsule(8.0, 4.0), // height, radius
    LockedAxes::ROTATION_LOCKED, // Optional: lock rotation for simple platformers
));
```

### Handling Input

```rust
fn handle_input(
    keyboard: Res<ButtonInput<KeyCode>>,
    mut query: Query<&mut MovementIntent>,
) {
    for mut intent in &mut query {
        // Walking
        let walk = keyboard.pressed(KeyCode::KeyD) as i32 - keyboard.pressed(KeyCode::KeyA) as i32;
        intent.set_walk(walk as f32);

        // Jumping (controller handles edge detection, buffering, coyote time)
        intent.set_jump_pressed(keyboard.pressed(KeyCode::Space));
    }
}
```

### Ideal Directions

The controller uses gravity-relative directions via `CharacterController`:
- `ideal_up()` - opposite of gravity direction
- `ideal_down()` - same as gravity direction
- `ideal_right()` / `ideal_left()` - perpendicular to gravity

This enables spherical planet gameplay where "up" varies by position.

## Important Implementation Notes

1. **Force Isolation**: The controller tracks forces it applies to avoid interfering with external forces. Forces are subtracted at frame start and applied at frame end. Ground reactions (the negated upward spring force plus, while grounded, the character's weight, which the gravity systems withhold from it) go to dynamic floor bodies, characters included, and are tracked separately through `ReactiveForceApplied` messages: `clear_controller_forces` subtracts only a controller's own force, `clear_reactive_forces` the reactions, which it also keeps on a receiving character as `carried_load` for its spring to hold the next step.

2. **Jump Spring Filtering**: After jumping or flying up, downward spring forces are filtered for `spring.jump_filter_duration` to prevent counteracting the upward motion.

3. **Coyote Time**: Tracks time since last grounded/wall contact. Jump requests are valid during this window even when airborne.

4. **Jump Buffering**: Jump requests have a timer. If contact is made before the timer expires, the jump executes.

5. **Wall Jump Movement Blocking**: After a wall jump, movement toward the wall is temporarily blocked to help the player jump away correctly.

6. **Recently Jumped Protection**: A brief window after jumping prevents fall gravity from triggering due to velocity flicker and prevents coyote timer reset.

## Edition

This project uses Rust edition 2024.
