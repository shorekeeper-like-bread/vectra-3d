# VECTRA-3D Rendering: Contracts and Budget

Target: 60 FPS (16.6 ms) with 500+ buildings, 100+ vehicles and 30+ drones, fewer than **150 draw calls per frame
counting every pass** (shadow cascades, mirror, main pass, post-processing), not only the main pass.
`renderer.info.autoReset` is off and the counters are reset once per frame, so the number shown in the profiler and
asserted by the tests is that total.

## 1. Frame graph

| Pass | When | Target | Content | Calls (budget) |
| --- | --- | --- | --- | --- |
| City maps | city loaded or edited | 512², R16F / RGBA8 | roof heights, sky visibility, light of the street lamps | 3 |
| Sky view | sun moved by > 0.02° | 128 × 128, RGBA16F | radiance of the sky | 1 |
| Shadows × 3 | every frame | one 6144 × 2048 depth atlas | see section 5 | 24 |
| Mirror | every frame | half resolution, RGBA16F, mipmaps | city reflected in the plane y = 0, far tiers only | 12 |
| Main | every frame | RGBA16F, MSAA 4× | see section 2 | 40 |
| Light meter | every frame | 1 × 1, RGBA16F | mean of the logarithm of the brightness, blended over time | 1 |
| Bloom | every frame | 1/2 … 1/32 | prefilter, 4 downsamples, 4 upsamples | 9 |
| Composite | every frame | canvas | bloom, ACES, grading, vignette, dithering | 1 |
| Overlays | on demand | main pass | debug views, gizmo, selection | 20 |
| **Total** | | | | **≤ 111** |

Measured on an RTX 5050 Laptop with 40 drones and 260 vehicles in 14×14 blocks (about 1 030 buildings): 40 to 57 calls
and 1.2 to 1.3 million triangles over all passes, 61 to 67 calls with every debug view switched on. Drawing takes 0.3 to
1.4 ms of the main thread. A whole frame under steady load, tick included and waited for, takes 5.5 to 6.0 ms at
1600 × 900. At 2560 × 1440 it took 50 to 55 ms with MSAA while other programs held 7.1 of the 8.1 GB of video memory, and
6.5 ms without MSAA in the same situation. The production build with free video memory takes 2.9 to 3.5 ms and 4.8 to 5.5 ms.

`ResolutionGovernor` lowers the resolution in steps (1, 0.8, 0.65, 0.5) while 45 frames on average take longer than 24 ms
and the main thread is not the reason. It starts again at full size when the window changes. The picture never has more
than 2560 × 1440 pixels.

All materials are `RawShaderMaterial`s in GLSL ES 3.00 that share one library (`glsl.ts`) and one set of uniform
objects (`shared.ts`): a value is written once per frame and every program sees it. Nothing uses the built-in lights,
fog, shadow maps or tone mapping of three.js; it supplies the WebGL state, buffers and the scene list.

## 2. Layers of the main pass

| Layer | Technique | Calls |
| --- | --- | --- |
| Building boxes, machinery, pads, masts | one instanced box; facades, roofs and markings in the shader | 1 |
| Streets, sidewalks, parks | merged geometry; markings in the shader | 1 |
| Water around the city | one quad with a hole | 1 |
| Trees | instanced, near and far tier | 2 |
| Lamps, signals | instanced, near and far tier | 3 |
| Vehicles | near: one instanced mesh per type; far: one instanced mesh for all types | ≤ 6 |
| Drones | airframe near and far, rotor discs | 3 |
| Sky | full-screen triangle behind everything else | 1 |
| No-fly zones | instanced translucent boxes | 1 |
| Ground light | instanced quads: contact shadow (alpha) and head-light pool (additive) in one blend | 1 |
| Glow | camera-facing additive quads: static, signals, moving | 3 |
| Rain | instanced streaks around the camera | 1 |

Boxes are the same boxes the physics uses (`StaticWorld`), including role, style and seed. There is no second description
of a building that could drift away from the colliders.

Traffic lights are computed in the vertex shader from the tick and the phase offset of the junction, exactly as
`TrafficLightSystem` does, so nothing is uploaded for them.

## 3. Level of detail

| Asset | Near | Far |
| --- | --- | --- |
| Facades | recessed windows, interior mapping, blinds, per-room light | pixel footprint > ½ window: analytic mean, so no moiré |
| Trees | trunk and three leaf clusters, ~250 triangles | one 20-sided crown and a trunk, beyond 140 m |
| Vehicles | ~400 triangles, turning and steering wheels | two tapered boxes, beyond 120 m |
| Drones | ~600 triangles | ~60 triangles, beyond 90 m |
| Lamps | ~70 triangles | one thin box, beyond 110 m |

Moving things are sorted into near and far for every frame, trees and lamps whenever the camera has moved by 5 m, by
rewriting the instance buffers in place. Instances outside the view are not removed: with one call per layer the vertex
shader is not the bottleneck, and the shadow maps need them anyway.

## 4. Light

### 4.1 Atmosphere

Rayleigh, Mie and ozone with the constants of Hillaire (2020), planet radius 6 360 km, atmosphere 100 km. For a view ray
with direction **v** from the observer and the sun in direction **s**

$$L(v) = \int_0^{D} T(0,t)\,\Big[E\,T_s(t)\,V_s(t)\,\big(\beta_R P_R(\theta) + \beta_M P_M(\theta)\big) + E\,\Psi(t)\,(\beta_R+\beta_M)\Big]\,dt$$

- `T` is the transmittance along the ray, `T_s` that from the sample to the sun, `V_s` the shadow of the planet.
- `P_R = 3/(16π)(1+cos²θ)`, `P_M` is the Cornette-Shanks function with g = 0.8.
- `Ψ` is the light scattered more than once, from the infinite geometric series `L₂/(1 − f_ms)`.

`T_s` and `Ψ` do not depend on the time of day. `atmosphere.ts` integrates them once on the CPU into two small tables;
the sky shader and the CPU both read those, so there is a single model:

- the **shader** fills the sky-view table (elevation: square-root mapping around the horizon; azimuth relative to the sun,
  squared so that the glow around the sun gets most of the texels),
- the **CPU** evaluates the same integral for a fixed set of directions and projects it to nine spherical harmonics, which
  is the ambient light, and takes the colour of the sun from `T_s`.

An end-to-end test reads the table back from the GPU and compares it with the CPU.

The moon stands opposite the sun and lights the sky by the same integral. The eye adapts: a gain that depends only on the
elevation of the sun multiplies all natural light, so twilight and night stay readable.

### 4.2 Surfaces

GGX with the height-correlated Smith term, Schlick's Fresnel term and Lambert for the diffuse part. Per pixel:

1. sun or moon × cascaded shadow,
2. ambient light (spherical harmonics) × sky visibility,
3. reflection of the sky table, plus a skyline of silhouettes for directions close to the horizon; roads and water use the
   mirror pass instead,
4. light of the street lamps from the lamp map, falling off with height,
5. emission,
6. aerial perspective: `mix(colour, sky(direction, just above the horizon), 1 − exp(−β d))` with a density that falls off
   with height, integrated along the ray.

### 4.3 City maps

- **Heights**: roofs drawn from above with `MAX` blending.
- **Sky visibility**: for four heights above the ground, the part of the sky that is not hidden by buildings, from 16
  horizon scans of the height map. Shaders interpolate between the four channels. This darkens street canyons and the feet of
  buildings.
- **Lamp light**: one additive splat per lamp.

## 5. Shadows

One key light (sun, or moon at night), three cascades side by side in one depth atlas.

- Splits blend logarithmic and uniform partitions (λ = 0.7) between the nearest surface in view and the shadow distance.
- Each cascade fits the bounding sphere of its slice of the view frustum, so its size does not change with rotation; its
  centre snaps to whole texels, so edges do not shimmer.
- Casters between the light and the slice are flattened onto the near plane, which keeps the depth range short.
- The receiver chooses the first cascade that contains the point, not the one its depth suggests. Near the edge of a
  cascade a dither pattern mixes in the next one, so every pixel reads a single cascade.
- Filter: 5 × 5 tent from nine bilinear comparisons. Bias: along the normal by the size of a texel, plus slope-scaled offset.

| Cascade | Casters | Calls |
| --- | --- | --- |
| 0 | buildings, trees, lamps, signals, vehicles near and far, drones near and far | ≤ 12 |
| 1 | buildings, trees, vehicles, drones | 4 |
| 2 | buildings, trees, vehicles | 3 |

## 6. Facades

The shader works on the side of a box in metres. The number of windows and storeys is rounded to a whole number per side,
so no window is ever cut. Style, district and seed select one of six facade systems (curtain wall, ribbon windows, piers,
punched windows, shop front, louvres).

**Interior mapping**: the view ray enters the room behind the window and is intersected with its box analytically. Colour,
depth, blinds and furniture come from a hash of building, storey and room. A room lights up as soon as the darkness exceeds its own random threshold, so windows come on one after another as the
sun sets.

**Filtering**: with `f` the size of a pixel in windows, everything that depends on the position within a window fades to
its exact mean between `f = 0.25` and `f = 0.6`.

## 7. Bloom

Opaque materials write a weight to the alpha channel of the HDR target: 0 for ordinary surfaces, up to 1 for lit windows,
lamps, beacons and signals. The prefilter multiplies the colour by that weight, so a white wall in full sun never glows
and no second geometry pass is needed. Additive layers add to both.

## 8. Debug views and overlays

`overlay.ts` draws lines of a width in pixels as quads that the vertex shader turns towards the camera, with ends behind
the camera clipped to the near plane, and boxes as twelve such lines per instance. What is hidden behind something can
stay visible as a faint line (second mesh, depth test reversed).

| View | Content | Gathered |
| --- | --- | --- |
| BVH | nodes to depth 6 everywhere, all within 170 m | edit, or focus moved 14 m |
| Octree | occupied and free leaves within 95 m | edit, or focus moved 14 m |
| Paths | rest of every path in the colour of the drone's state | every frame |
| LiDAR | 3 rings of 72 rays, 60 m, in the frame of the drone | every frame |
| Vectors | thrust, velocity, commanded force without weight | every frame |
| Roads | lanes, connectors, closed lanes; stop lines in the colour of the light | edit; lights every frame |
| Wind | 13 × 13 × 3 arrows around the focus, wakes included | a quarter per frame |

## 9. Resources

- Everything that belongs to one city is created by `CityLayers` and disposed as one unit.
- Buffers that can grow double and dispose their predecessor.
- Dynamic buffers upload the live range only.
- After a lost graphics context the city is built anew and the sky is drawn again.
- `renderer.info.memory` must return to the same numbers after every change of the city; the end-to-end suite asserts it for
  five seeds.
