# VECTRA-3D Physics and Mathematics

Notation: `h` is a time step, `⊗` the Hamilton product, `^` marks unit vectors. All state is `Float64`.

## 1. Rotations

**Exponential map.** For a body-frame angular velocity ω held constant over `h`:

```
θ = |ω| h / 2          Exp = ( sin(θ)/|ω| · ω ,  cos θ )        q' = normalize(q ⊗ Exp)
```

For `θ < 1e-4`, `sin(θ)/|ω|` uses its Taylor series `h/2 · (1 − θ²/6)`. The update is exact for constant ω, so the
only drift is rounding; renormalisation bounds it. Invariant (tested over 100 000 compositions): `| |q| − 1 | < 1e-12`
and `|rotate(q, v)| = |v|` to `1e-9` relative.

**Attitude error.** `q_e = q⁻¹ ⊗ q_ref`. With `s = sign(q_e.w)` the rotation vector is
`e = 2 s · atan2(|v|, s·w) / |v| · v`, where `v = q_e.xyz`. Choosing `s` takes the short way round, which removes
unwinding. Euler angles are only produced for display; no control path uses them, so gimbal lock cannot affect flight.

**Rigid-body rotation.** In the body frame `I ω̇ = τ − ω × Iω`. Torque is applied explicitly, the gyroscopic term
implicitly with one Newton step. The linearisation leaves a tiny energy error of either sign, so ω is scaled back
whenever the rotational energy grew. The term does no work in reality, and here it can only dissipate, however
violently a crashed drone tumbles:

```
f(ω) = h · ω × Iω        J = I + h ([ω]× I − [Iω]×)        ω' = ω − J⁻¹ f(ω)
ω ← ω' · min(1, √(ω·Iω / ω'·Iω'))
```

## 2. Broadphase

**BVH.** Binary tree in flat arrays, one item per leaf, `Float64` bounds (bit-equal to the collider bounds, so
queries match brute force exactly). Built top-down with 16-bin SAH, falling back to a median split when all centroids
coincide:

```
cost(split) = A(L)·|L| + A(R)·|R|
```

Edits use insertion at the SAH-cheapest sibling (branch and bound on the inherited area increase) and removal with
refit; tree rotations on the way up keep the quality. Ray traversal is front to back with `t_max` pruning. Slab test
with `invDir`; a zero direction component yields ±∞ and is handled by testing containment explicitly, so `0 · ∞ = NaN`
cannot leak.

**Spatial hash.** Counting sort of `n` items into `m = 2^k ≥ 2n` buckets,
`bucket = (73856093 i ⊕ 19349663 j ⊕ 83492791 k) & (m−1)`. Each item is stored under its centre cell together with the
integer cell coordinates. Comparing those coordinates while scanning a bucket removes both foreign cells and the
double visits that hash collisions would otherwise cause.

## 3. Narrowphase

**OBB–OBB (SAT).** Fifteen axes: 3 + 3 face normals and 9 edge cross products. With `t` the centre offset:

```
overlap(L) = Σ aᵢ|Aᵢ·L| + Σ bᵢ|Bᵢ·L| − |t·L|      separated ⇔ some overlap(L) < 0
```

Cross products shorter than `1e-6` are skipped: the edges are parallel, and the face axes already cover that case.
The contact normal is the axis of least penetration, with face axes preferred by 5 % to avoid flicker. Face contacts
are clipped (Sutherland–Hodgman) against the reference face into at most 8 points; edge contacts use the closest
points of the two edges.

**Capsule–AABB.** Squared distance along the capsule axis is convex and piecewise quadratic, with breakpoints only
where a coordinate crosses a slab plane (at most 6). Its derivative is evaluated at the sorted breakpoints and the
sign change is solved linearly. The result is exact.

**Swept sphere (CCD).** Let `f(t) = dist(p + t d, box) − r`. Distance to a convex set is convex and composing with a
line keeps it convex, so Newton iteration started on the left,

```
t ← t − f(t)/f'(t),      f'(t) = n(t)·d,      n = unit vector from the closest point
```

approaches the first root monotonically and never passes it (a tangent lies below a convex function). If `f' ≥ 0`
while `f > 0` the sphere is moving away for good and there is no hit. This is a time of impact with no false miss and
no tunnelling, whatever the speed or the thickness of the box.

## 4. Contact resolution

Sequential impulses, accumulated and clamped, solved once per 240 Hz sub-step. Sweeps repeat until the largest
velocity change falls below 1e-5 m/s, at most 40 times: a single drone on a roof converges in a few sweeps, a stack
uses more. There is no warm starting, so the solver keeps no hidden state that a saved scene would have to carry.

```
K_n = 1/m₁ + 1/m₂ + n·[(I₁⁻¹(r₁×n))×r₁ + (I₂⁻¹(r₂×n))×r₂]
j_n = −(v_rel·n + e·v_rel⁰·n) / K_n          accumulated Σ j_n ≥ 0
|j_t| ≤ μ j_n                                 Coulomb cone, direction from the 2D tangential residual
```

Each contact is stored as three rows (normal and two tangents) of a 12-component Jacobian together with its product with
the inverse mass matrix, so one sweep is a handful of dot products per contact. Body 0 is the immovable world: its
inverse mass is zero, which removes every special case for static geometry.

Restitution applies only above 0.5 m/s of approach speed. Penetration is removed by a position projection that never
enters the velocities, so correcting overlap cannot add energy:

```
Δx = β · max(depth − slop, 0) / (1/m₁ + 1/m₂) · n        β = 0.4, slop = 5 mm
```

## 5. Quadrotor

X configuration, arm offset `a = L/√2`. Rotors: 0 front-left, 1 front-right, 2 rear-right, 3 rear-left, spinning
`+ − + −` about body Y.

```
Fᵢ = ηᵢ k_f ωᵢ²        τᵢ = σᵢ ηᵢ k_m ωᵢ²        ω̇ᵢ = (ωᵢ_cmd − ωᵢ)/τ_m   (integrated exactly)
```

| Symbol | Value | Symbol | Value |
| --- | --- | --- | --- |
| mass | 9.5 kg | arm `L` | 0.75 m |
| `I` | (0.42, 0.78, 0.42) kg m² | `τ_m` | 0.035 s |
| `k_f` | 2.076e-4 N s² (3200 rpm hover) | `k_m/k_f` | 0.022 m |
| max speed | 5200 rpm, thrust/weight 2.64 | `C_dA` | (0.28, 0.55, 0.28) m² |

Allocation, with `κ = k_m/k_f`:

```
⎡T ⎤   ⎡ 1  1  1  1⎤⎡F₀⎤
⎢τx⎥ = ⎢−a −a  a  a⎥⎢F₁⎥        rows are orthogonal, so the inverse is ¼ of the transpose with
⎢τy⎥   ⎢ κ −κ  κ −κ⎥⎢F₂⎥        a and κ inverted
⎣τz⎦   ⎣ a −a −a  a⎦⎣F₃⎦
```

**Forces.** World acceleration is `R(q)·(0, ΣFᵢ, 0)/m + g + F_drag/m`. Drag is quadratic in the air-relative velocity,
per body axis: `u = Rᵀ(v − w)`, `F = −½ρ |u| (C_dA ∘ u)`. Rotation is damped by `τ = −c_l ω − c_q |ω| ω`.

**Integration.** Semi-implicit Euler with 4 sub-steps per tick (240 Hz), each in the order inner loop → rotor lag →
forces and torques → velocities → contacts → positions. The outer loop and the air velocity are updated once per tick.
If a sub-step moves a drone by more than 5 cm near a wall, a sphere of 0.1 m inside the hull is swept first (section 3).

**Sleeping.** A drone with its motors off that touches something and stays below 0.05 m/s and 0.05 rad/s for 0.5 s is put
to sleep and costs nothing. Contact with another drone or a vehicle wakes it. While anything awake is near, a sleeper
still loads the boxes it lies on, otherwise it would drop through its floor in the tick in which it is woken.

### Cascaded control

Position loop (60 Hz), horizontal distance and height separately, `a = 3 m/s²`:

```
|v_ref| = min( v_max , K_pos e )                       e ≤ a / K_pos²
|v_ref| = min( v_max , √(2a (e − a / 2K_pos²)) )       beyond: always slow enough to stop in time, C¹ at the seam
```

A set-point that is NaN, infinite or further than 100 km away means "stay": `v_ref = 0`. The swarm layer (section 8)
replaces `v_ref` by its collision-free version.

Velocity loop (60 Hz):

```
a_cmd = K_v (v_ref − v) + I_v − K_d v̇_f               v̇_f from a first-order filter, 80 ms
F_y   = clamp( m (a_cmd,y + g) , 0.25 mg , 0.9 T_max )
F_xz  = m a_cmd,xz ,   |F_xz| ≤ min( F_y tan 45° , √((0.92 T_max)² − F_y²) )
T     = max(0, F · b_y)                               the force seen along the present rotor axis
q_ref = shortest rotation ŷ → F̂, times yaw            yaw slewed at 1.2 rad/s
```

Height has priority: the vertical part is met first, tilt and the remaining thrust go sideways. Losing track is harmless
over a city, losing height is not.

Attitude and rate loop (240 Hz):

```
ω_ref = clamp( K_att e(q, q_ref) )                    ±5 rad/s in roll and pitch, ±1.5 rad/s in yaw
α     = K_r (ω_ref − ω) + I_r − K_dr ω̇_f              ω̇_f filtered with 12 ms
τ     = I α + ω × I ω
```

Yaw is driven by rotor drag alone and has a tenth of the roll authority, so it runs on 0.35 × the attitude gain and
0.25 × the rate gains.

**Mixer.** Roll and pitch are scaled down together if their spread exceeds the rotor range, then collective thrust is
shifted into what is left, then yaw gets the smallest remaining margin of the four rotors.

**Anti-windup.** Every integrator is conditional: it freezes while its axis is saturated unless the error would lead it
back into range. For the horizontal velocity loop "back" means `(v_ref − v) · F_xz < 0`; for the rate loop the error and
the torque must have opposite signs. Hard limits (8 m/s², 80 rad/s², yaw 2 rad/s²) are a second line of defence.

**Touchdown.** Cutting the motors at first contact drops the drone onto three feet at whatever tilt the wind gave it. A
landing drone therefore comes down at 0.45 m/s, and once it touches, the commanded force fades for 0.6 s (sideways by 0.95,
vertically by 0.985 per tick) while the attitude loop keeps working. Weight takes over gradually, then the motors stop.

## 6. Wind

```
U(y) = U_ref · (clamp(y, 2, 400)/10)^0.28
σ    = U_ref · I_t · (1 + 1.5 W)
w    = U(y)·(1 − 0.65 W)·d̂ + σ·[0.86 c((p − s)/70 m) + 0.51 c((p − s)/18 m)] + gust
ṡ    = 1.6 U_ref d̂ + 0.4 ŷ
```

`c` is the curl of a three-component simplex potential, scaled to unit standard deviation per component, so the turbulence
is divergence free. σ does not grow with height: turbulence comes from the roofs, the mean wind from above them. The
displacement `s` of the eddies is integrated and saved with the scene. Writing it as `U·t` would make the whole field jump
whenever the user moves the wind slider.

`W ∈ [0,1]` is the building wake. A ray is cast upwind through the BVH; a hit at distance `d` gives
`W = exp(−d/40 m) · (1 − smoothstep(84, 140, d))`, which reaches zero exactly where the ray ends. Each drone low-passes it
with 0.4 s. Because the ray uses the live BVH, wakes follow editor changes at once.

Gusts use the `1 − cos` profile: `u(t) = A/2 · (1 − cos(2πt/T))`.

## 7. Ground vehicles

**Lane graph.** Lanes are 3.5 m wide. The stop line lies 7.5 m before the edge of the crossing street, which leaves room for
a corner radius of 7 m and a crosswalk. Connectors are cubic Bézier curves resampled by arc length. Curves limit speed to
`v ≤ √(2.8 m/s² / κ_max)`, approached with 1.5 m/s². Two connectors conflict if the areas swept by the largest vehicle
overlap; for each pair the table stores the arc length at which that vehicle has cleared the other path. The fleet ends at
7 m because a longer vehicle cannot turn right from a 3.5 m lane without swinging into oncoming traffic.

**Kinematic bicycle** about the centre, wheelbase `L`, slip angle β at the centre:

```
tan β = ½ tan δ        ψ̇ = 2v/L · sin β        ẋ = v sin(ψ+β)        ż = v cos(ψ+β)
```

The driver aims the *course* of the centre along the tangent of the path and closes a lateral offset `d` over a reach of
`r = clamp(1.4 + 0.35 v, 1.8, 6)` metres:

```
β_ref = −(ψ − ψ_path) − atan(d / r)                   δ limited to the vehicle's lock and to 1.2 rad/s
```

With `d = 0` the centre stays on the curve exactly and the rear axle cuts the corner as it does in reality. (Pure pursuit
was tried first and cut corners by 0.40 m.)

**IDM.** The acceleration is the minimum of a free-road term and one interaction per thing ahead:

```
a_free = a_max [1 − (v/v₀)⁴]                          v ≤ v₀
       = −b [1 − (v₀/v)^(4 a_max/b)]                  v > v₀: ease off instead of braking hard
a_int  = max( −8.5 , a_max [1 − (s*/s)²] )            s* = 2 m + max(0, vT + v Δv / (2√(a_max b)))
```

Things ahead are the leader in the lane, the last vehicle that turned off if its tail still sticks out, the last vehicle in
the exit lane once the junction is reserved, otherwise the stop line, and closed road sections.

**Hard limit.** On top of IDM the speed is capped by Gipps' condition with 80 % of the brakes, `b = 6.8 m/s²`:

```
v ≤ −b h + √( b²h² + 0.8 v_lead² + 2b (gap − 0.6 m) )
```

In normal traffic the cap never asks for more than the 8.5 m/s² a vehicle has. It does so only if something appears inside
the braking distance, which only the editor can cause. Not overlapping then wins over physics, and the vehicle stops
harder than it could.

**Lane changes.** The path is a smoothstep across one lane over `max(3 vehicle lengths, 2.8 s · v)`; anything shorter swings
a corner out of the two lanes. A change starts only if

1. it ends 3 m before the stop line and the target lane has storage left,
2. the gap ahead in the target lane suffices to *finish*, even if the vehicle there brakes to a stop,
3. the new follower's IDM braking stays below 3 m/s²,
4. it can pull out past whatever stands in its own lane, or would stand there if its leader braked to a stop,
5. the route needs it, or MOBIL finds it worthwhile: `ã − a + 0.2 (Δa_new + Δa_old) > 0.3 m/s²`.

During the change a vehicle occupies both lanes. It still follows the leader of the lane it leaves until its front corner
passes that leader with 0.3 m to spare, where `y(u) = w u²(3 − 2u)` is the lateral position after the fraction `u` and
`φ = atan(y') − ½ L y''` the heading:

```
y(u) + ½ (length · sin φ − width · cos φ) ≥ ½ width_other + 0.3 m
```

Without rule 2 and this test, vehicles stopped halfway behind a standing leader and blocked two lanes for up to 100 s.

**Signals.** 11 s green, 3 s yellow, 1.5 s all-red, offsets timed for a green wave at 10 m/s. The state is a pure function
of the tick: nothing to save, nothing to get out of step.

**Junctions.** A vehicle may cross the stop line only with a reservation. It asks for one when it is first in its lane and
within braking distance. The request is granted when all hold:

1. the signal is green, or yellow for a left turn that waits at the line and has 1.4 s left to get across;
2. the exit lane has storage: vehicles on it, vehicles heading for it and this one fit;
3. nobody is on, or holds, a conflicting connector where the two vehicles could touch;
4. no older conflicting request is waiting. Age counts from the moment the signal turned green, so waiting at a red light
   earns nothing, and left turns are handicapped by 4 s so that they yield to oncoming traffic.

Granting books the room in the exit lane at once. The connector stays held until the vehicle's
centre is 5.2 m into the exit lane, because its tail can touch crossing traffic up to there. A
reservation is given back when the signal changes, but only if the vehicle can still stop comfortably before the line.

*Why this cannot deadlock.* By 2 a vehicle inside a junction always has room beyond it that needs no further resource, so
junctions always clear and no circular wait can include one. What remains is a ring of full lanes. A vehicle that waits 6 s
for a full exit lane takes another connector, and the population is capped at 50 % of the storage of all lanes. The cap is
empirical: throughput per vehicle halves between 40 % and 70 %, and at 94 % the network locks up for good.

**Closed roads.** Every lane and connector is cut into slices of 0.5 m, 1.5 m to either side of a lane and 2 m of a
connector, where long vehicles cut the corner. A slice is blocked if a solid box between 0.1 m and 3.3 m above the ground
overlaps it, so sunken foundations and high bridges do not count. A segment stores the arc length at which each run of
blocked slices begins. Vehicles already past an obstacle drive on, everyone else stops 1 m before it, pulls out around it if
rule 4 allows, and routing avoids the segment. A vehicle that holds a reservation also watches its connector, because it can
no longer give the junction back.

Two cases need more than driving. A vehicle on which a building is dropped is removed. A vehicle that has stood for 20 s
with no way out, walled in on its own segment or on the connector it has reserved, is towed away. Both are counted and
reported as `VEHICLE_STATIC`, like the impact of a vehicle that had something put down inside its braking distance.

## 8. Airspace

### Voxels

**Octree.** A cube of side `leaf · 2^n` around the city, 4 m leaves, flight between 8 m and 320 m. A leaf-size voxel is
`OCCUPIED` when it overlaps a solid box or a no-fly zone grown by the clearance `c = 4 m`, or when it lies outside the
airspace. Everything else is `FREE`. Eight equal children merge, free ones only up to 32 m so that the planner has places to
choose from in open air.

- *Clearance.* A box grows along its own axes. A segment that stays in free voxels is therefore at least 4 m away from every
  wall. The axis-aligned bounds of a rotated box grow by up to `√2 · c`, which is the reach of an update.
- *Exact overlap.* A rotated box against a cube is a 2D separating-axis test on four axes and an interval test in height.
  There is no false "free" voxel, and none is occupied unless the grown box really reaches into it.
- *Canonical form.* Equal children always merge, and nodes are renumbered breadth first after every change. Content **and
  node numbers** depend on the boxes alone, not on the order in which they were edited. An incremental update must
  therefore equal a rebuild from nothing bit for bit, which is what the tests compare. It also keeps the planner, which
  breaks ties by node number, reproducible after undo and load.

**Segment test.** `segmentFree(a, b)` walks from leaf to leaf along the segment (exit face of the current cube, then the
leaf behind it). A segment that runs exactly along a face belongs to the leaf on its upper side. If the leaf on the other
side is occupied, the segment touches the grown box in there at most from outside, so it still keeps `c` from the wall.

### Planning

**Lazy Theta\*** over free leaves that share a face, plus the exact start and goal. Every vertex takes the parent of its
predecessor for granted; the line of sight is only tested when the vertex is expanded. If it fails, the best expanded
neighbour becomes the parent, and since the centres of two leaves with a common face always see each other, that fallback
needs no test.

```
c(p, q) = √( Δx² + (1.35 Δy)² + Δz² )               a norm: the straight-line estimate never overestimates
f = g + 1.12 · c(n, goal)                             slightly greedy
```

- *Shortening.* `pull` drops every point that its neighbours make superfluous. `tighten` then moves each corner towards the
  chord of its neighbours, six bisections, as far as the voxels allow. The final path is never longer than the best one
  through leaf centres (compared with Dijkstra), and less than 1 % of its corners could be moved by 0.4 m.
- *Pockets.* After 1 500 expansions a flood fill from the *goal* checks whether it lies in a closed pocket. An unreachable
  goal then costs little instead of a search through the whole city. 60 000 expansions are the hard end.
- *Budget.* Plans are made in the order in which they were asked for, at most about 6 000 expansions per tick. A drone that
  waits for its plan hovers.

**Edits.** Whatever is created, moved or removed updates colliders, voxels, pads and road closures at once. The flights are
checked at the start of the next tick, and only if the buildings and zones differ from those they were last checked against:
an edit that has been undone by then leaves no trace. A flight is planned again when a segment ahead is no longer free, when
its destination has gone, or when the roof there has risen above the end of the path. A drone inside a new zone, or in its
margin, first gets a leg to the nearest free voxel that it can reach without crossing anything solid.

### Following a path

The reference velocity points at a carrot `3 m + 0.35 s · v` ahead on the path. Its size is the smallest of

```
14 m/s                                                cruise; 6 m/s up, 4.5 m/s down
√( v_c² + 2 · 3.5 · max(0, s − 0.45 s · v) )          for each corner within 45 m, s = distance to it
v_c = max(1.5, √(4 m/s² · ρ)),  ρ = 1.5 m · cos(θ/2) / (1 − cos(θ/2))
approachSpeed(distance to the end)                    slow enough to stop there
v along the reference + 2.5 m/s                       limits the acceleration
```

`ρ` is the radius of the circle that cuts a corner of angle `θ` by 1.5 m. The actual speed trails the reference by 0.45 s
while braking. Without that term drones left the path by up to 3.4 m on sharp corners at 5 m/s of wind and by 5.2 m at
7 m/s, more than the clearance of 4 m. With it the figures are 1.0 m and 1.9 m.

### Avoiding each other

**ORCA in 3D.** For neighbour `j` with relative position `x`, relative velocity `v` and separation `R = 5.2 m`, the velocity
obstacle for the horizon `τ = 4 s` is a cone with a spherical cap. `w` leads from the centre of the relevant circle to `v`,
`r` is its radius:

```
cap    w = v − x/τ            r = R/τ
cone   w = v − s·x            r = R·s ,     s = ( x·v + R |x × v| / √(x² − R²) ) / x²
plane  n = w/|w| ,   n · v_i ≥ n · v_i,now + σ (r − |w|) ,     σ = 1 if r > |w|, else ½
```

- *Shares.* What is left of the margin is shared, but a conflict is resolved in full by **both** drones. The textbook share
  of one half relies on the other one reacting at once. Drones follow with a lag, and some do not react at all (landing,
  falling). With one half, 40 drones crossing in a ring came as close as 3.90 m; with the full share 4.49 m.
- *Lost separation.* Inside `R` the obstacle is the sphere for `τ = 0.6 s`: get out quickly.
- *Dead centre.* On an exact collision course `|w| = 0` and no side is nearer. Everybody passes on the right, which is the
  opposite direction for the other drone.
- *Neighbours.* The 20 nearest within 55 m.

**Velocity programme.** The new velocity is the point of the ball `|v| ≤ v_max` nearest to the wanted one that satisfies all
planes, found incrementally (Seidel) in three, two and one dimensions. If the planes contradict each other, the largest
violation is minimised. Walls and the vertical limits (7 m/s up, 6 m/s down) are *hard*: they allow standing still, so they
never contradict each other and always hold.

**Walls.** A sphere of 1.6 m is swept along the chosen velocity over the stopping distance. If it hits something faster than
`approachSpeed(d)` allows, the plane `−v · n ≤ approachSpeed(d)` is added and the programme solved again, up to four times.

| Mode | Used while | Counts as a wall |
| --- | --- | --- |
| `FULL` | cruising, holding, manual | solid boxes and no-fly zones |
| `COLUMN` | climbing, descending, delivering | the same, but only sideways |
| `ESCAPE` | on the leg out of a new zone | solid boxes only |
| `SINK` | in an emergency | solid boxes, only sideways; it does not react to other drones, they give way |
| `NONE` | on the last metres of a landing | nothing: the others give way |

`ESCAPE` depends on the *plan*, not on the position. The first version ignored a zone as soon as the drone overlapped it. A
gust that pushed a drone a few centimetres into the margin was enough for it to fly straight through.

### Missions

```
IDLE ─► CLIMB ─► CRUISE ─► DESCEND ─► DELIVER ─► CLIMB ─► CRUISE ─► DESCEND ─► LAND ─► IDLE
```

- *Levels.* Cruise heights start at 72 m, eight levels 8 m apart, one for each 45° sector of the course. Crossing traffic is
  separated in height before ORCA has to do anything.
- *Pads.* A pad is usable if a column of 2.6 m radius above it is free up to the ceiling, the voxels are free from 12 m above
  it, and there is room to turn below the ceiling. Pads are reserved, one drone each.
- *Battery.* Take-off from 50 %. Whatever a drone is doing, manual flights included, it flies home when its charge falls below

  ```
  17 % + 1 % · L / 100 m · e^( u · (1 − cos θ) / 24 m/s )
  ```

  `L` is the distance home, `u` the wind on the way and `θ` the angle between wind and way. Measured at 14 m/s without a
  parcel, 100 m cost 0.86 % in calm air; at `u = 15 m/s` 0.62 % with the wind, 1.4 % across and 3.0 % against it. Below 10 %
  the drone comes down where it is, at 4.5 m/s and slower as the ground comes near. From the ceiling to a street that takes
  6.8 % with a parcel in calm air and 9.3 % at a wind of 8 m/s, more than any in which drones take off.
- *Losses.* A drone is lost when it hits something at more than 6 m/s, tumbles for 0.4 s, has its centre inside or within 5 cm
  of something solid that was put there, runs empty or leaves the world. Its wreck falls, is removed after 5 s and replaced.
- *Commands.* A waypoint is accepted in every state but an emergency, a loss or a battery that is too low, and also while the
  drone stands on its pad or settles there. The drone never goes down first to get out of the column of a pad.
- *Weather.* Nobody takes off when the wind at 104 m, the middle cruise level, exceeds 18 m/s with two standard deviations.
