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

## Movement / control

Movement is controlled by `gazebo_ros_actor_plugin::GazeboRosActorCommand` (gz-sim system plugin) attached to the model.

Preserved interfaces:

- `/actor/{ACTOR_ID}/cmd_vel` (`gz.msgs.Twist`) - velocity mode
- `/actor/{ACTOR_ID}/cmd_path` (`gz.msgs.Pose_V`) - path-following mode
- `/actor/{ACTOR_ID}/pose` (`gz.msgs.Pose`) - published world pose

The walker service HTTP API is unchanged:

- `GET /health`, `GET /state`
- `POST /move` with `{x,y}` or `{lat,lon}`

## Animation limitation

The original DoctorFemaleWalk character used Gazebo `<actor>` skin/animation, which provides skeletal walking animation. **gz-sim8 does not provide skeletal animation playback for regular model visuals.** Actor skin/animation is an actor-only feature.

To satisfy the requirement that the walker is a physical model with collision geometry inside the same model, the walker is implemented as a model with a static DoctorFemaleWalk mesh visual. The model moves/turns/follows ground at simulation frequency, and collision geometry follows it continuously, but the mesh is not skeletally animated.

Possible future alternatives if skeletal animation is required:

1. **GUI/rendering-side skeletal animation plugin**: implement an OGRE2-based gz-gui plugin that drives the DoctorFemaleWalk skeleton for model visuals. This keeps one physical model but requires custom rendering work.
2. **Animated visual child entity**: spawn an actor entity as a child of the model for visuals only, while keeping collision in the model. This requires careful entity parenting/lifecycle handling and should be validated against the "one model entity" requirement.
3. **Actor with physics link support**: if gz-sim adds/has full physics support for links inside `<actor>`, the actor could carry collision links. sdformat14 allows links in actors, but gz-sim physics support must be verified.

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
