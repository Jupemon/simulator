# Walker Service

The walker service spawns a human walker in Gazebo Harmonic (gz-sim8) as a **model** named `walker_<n>`.

## Model structure

Each spawned walker is one Gazebo model:

```text
walker_0 (model)
├── visual_link
│   └── human_visual (DoctorFemaleWalk DAE mesh)
├── collision_link
│   ├── torso_collision (cylinder)
│   └── head_collision (sphere)
└── visual_fixed_joint (fixed, collision_link -> visual_link)
```

The collision geometry is a genuine Gazebo physics collision body (not visual-only). It is part of the same model and moves with the model every simulation update.

`collision_link` is **dynamic** (`kinematic=false`, `gravity=false`) so it can generate sustained contact impulses with dynamic bodies in DART+bullet. The movement plugin drives it with `WorldLinearVelocityCmd` / `WorldAngularVelocityCmd` (closed-loop from current pose each update), which preserves physical interaction while keeping path following stable.

## Movement / control

Movement is controlled by `gazebo_ros_actor_plugin::GazeboRosActorCommand` (gz-sim system plugin) attached to the model.

Preserved interfaces:

- `/actor/{ACTOR_ID}/cmd_vel` (`gz.msgs.Twist`) - velocity mode
- `/actor/{ACTOR_ID}/cmd_path` (`gz.msgs.Pose_V`) - path-following mode
- `/actor/{ACTOR_ID}/pose` (`gz.msgs.Pose`) - published world pose

The walker service HTTP API is unchanged:

- `GET /health`, `GET /state`
- `POST /move` with `{x,y}` or `{lat,lon}`

### Waypoint Z / ground following

Waypoint **Z is intentionally controlled by ground following**, not by incoming path Z. The plugin uses a downward raycast (`ground_ray_height/depth/offset`, `ground_ray_entity`) and applies the resulting ground Z every update. Incoming path poses provide X/Y targets and orientation; their Z value is ignored for terrain placement. `walker_service.py` publishes path points with `z: 0.0` for clarity.

## Animation limitation

The original DoctorFemaleWalk character used Gazebo `<actor>` skin/animation, which provides skeletal walking animation. **gz-sim8 does not provide skeletal animation playback for regular model visuals.** Actor skin/animation is an actor-only feature.

To satisfy the requirement that the walker is a physical model with collision geometry inside the same model, the walker is implemented as a model with a static DoctorFemaleWalk mesh visual. The model moves/turns/follows ground at simulation frequency, and collision geometry follows it continuously, but the mesh is not skeletally animated.

### Feasibility investigation (gz-sim8 / Harmonic)

- **Actor with collision links**: SDF allows `<link>` inside `<actor>`, but gz-sim8 physics does not register actor links as physics bodies. A quick empirical test (`actor` containing a `link`+`collision`) produced Physics warnings `Link's parent entity ... not found on model map` / `Collision's parent entity ... not found on link map`, and the collision was not created. Not viable in gz-sim8.
- **Model skeletal animation in gz-sim**: gz-sim8 has no built-in system that plays COLLADA skeletal animations on regular model visuals. The DoctorFemaleWalk DAE contains a skeleton/skin (49 joints, 51 animations, 1 skin/controller), so the asset is animatable in principle.
- **Custom rendering plugin (feasible, non-trivial)**: an OGRE2/gz-rendering plugin could drive the mesh skeleton at render time while keeping the physical model unchanged. Requirements: resolve the visual's Ogre2 skeleton node, map DAE animation channels to Ogre2 bones, advance animation time from sim time, and keep it in sync across clients. This keeps one physical model with collision and no separate top-level collision entity, but requires custom C++ rendering work and careful Ogre2 resource handling. **Not implemented** in this change because it is a significant rendering feature and was not validated end-to-end here.
- **Separate visual actor attached to model**: would introduce a separate actor entity and lifecycle coupling; conflicts with the "single model entity" intent and was not pursued.

**Status**: skeletal animation is **not implemented**. The current model uses a static DoctorFemaleWalk mesh visual with physical collision.

## Configuration

Collision dimensions are configurable in the SDF (`config/skins/DoctorFemaleWalk/model.sdf`):

- `collision_link/collision/torso_collision` - cylinder radius/length/pose
- `collision_link/collision/head_collision` - sphere radius/pose

Plugin parameters (SDF plugin args, also injected by `walker_service.py`):

- `follow_mode`, `vel_topic`, `path_topic`, `pose_topic`
- `linear_velocity`, `angular_velocity`
- `linear_tolerance`, `angular_tolerance`
- `animation_factor` (kept for config compatibility; no-op for static model visual)
- `default_rotation`
- `ground_follow`, `ground_ray_height`, `ground_ray_depth`, `ground_offset`, `max_ground_step`
- `ground_ray_entity` (defaults to `collision_link` when present)
