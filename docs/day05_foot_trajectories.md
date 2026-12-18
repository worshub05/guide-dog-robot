# Day 5: Foot trajectories (the shape of a step)

## Idea
Walking is not planned in joint angles but in **foot paths**. Each foot repeats a cycle described by a
phase p in [0, 1):

- **stance** (p < duty): the foot is on the ground and moves BACKWARD relative to the body at constant
  speed. That backward motion against the ground is what pushes the body forward.
- **swing** (p >= duty): the foot lifts, moves FORWARD and lands at the next spot.

Parameters: step_length L, step_height h, duty (fraction of the cycle on the ground).
Duty 0.75 means three feet are always down (a slow, very stable crawl). Duty 0.5 means feet are down half
the time (a trot, where diagonal pairs swing together).

## Shape of the curve (docs/day05_foot_path.png)
- Vertical: z = h * sin^2(pi * s). It is exactly 0 at both ends with zero vertical speed, so the foot leaves
  and lands gently, and it peaks at exactly h in the middle of the swing.
- Horizontal swing: cubic Hermite curve from -L/2 to +L/2 whose speed at both ends equals the stance speed.
  So the foot's velocity does not jump at lift-off or touch-down.
- Ground speed: with the body moving forward at v = L / (duty * T) (T = cycle time), a foot in stance is not
  moving relative to the ground. Matching the stance speed at touch-down means the foot lands without
  scuffing or dragging.
- Side effect: to land with that backward speed the foot overshoots the nominal front point slightly and then
  moves back (the small loops at the ends of the path, bigger for duty 0.5).

## Putting it on the leg
    foot position = nominal foot + (dx, 0, dz)      -> leg_ik_3d -> (hip, thigh, calf)
`leg_joints_at(leg, phase, ...)` does exactly this, reusing the Day 3 inverse kinematics.

## What we checked (49 tests in total)
- Stance is a straight line on the ground that covers exactly one step length.
- Swing starts at the back, ends at the front, peaks at h, and the foot never goes below the ground.
- The cycle is continuous and periodic; the velocity is continuous at lift-off and touch-down;
  vertical speed is zero there.
- Foot speed in stance equals minus the body speed.
- For duty 0.5 and 0.75, all four legs stay reachable and inside the URDF joint limits over the whole cycle.
- Invalid duty values are rejected.

## Run
    python3 -m pytest -q test
    python3 scripts/plot_foot_path.py docs/day05_foot_path.png   # needs python3-matplotlib

No simulator run today: the foot paths are tested in maths first. Day 6 sends them to the real legs.

## Interview questions
1. What is the duty factor? What gaits correspond to 0.75 and 0.5?
2. Why plan a gait in foot space instead of joint space?
3. Why must a foot be moving relative to the body during stance?
4. Why match the stance speed at touch-down? What happens if the foot lands with zero speed relative to the body?
5. Why does the vertical profile use sin^2 instead of sin?
6. How are step length, cycle time and walking speed related?
7. A Bezier curve is also common for swing paths. What are the trade-offs against the one we used?
