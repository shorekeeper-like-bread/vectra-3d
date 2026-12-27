import type { Octree } from '../../src/engine/ai/octree';
import { FREE } from '../../src/engine/ai/octree';
import type { Rng } from '../../src/engine/core/math';
import { AABB } from '../../src/engine/core/math';
import type { BuildingSpec } from '../../src/engine/procedural/building';
import { placeBuilding } from '../../src/engine/procedural/building';
import type { CityPlan } from '../../src/engine/procedural/cityGenerator';
import { GROUND, NO_FLY, SOLID, StaticWorld } from '../../src/engine/physics/staticWorld';

/** Ground plus all buildings of a plan; building k is owner k. */
export function cityWorld(city: CityPlan): StaticWorld {
  const world = new StaticWorld();
  world.bulkLoad(() => {
    world.addBox(0, -5, 0, 2000, 5, 2000, 0, SOLID | GROUND, -1);
    city.buildings.forEach((b, i) => placeBuilding(world, b, i));
  });
  return world;
}

/** Bounds of everything an owner has in the static world. */
export function ownerBounds(world: StaticWorld, owner: number): AABB {
  const out = new AABB().makeEmpty();
  for (const id of world.boxesOf(owner)) out.union(world.boundsOf(id, new AABB()));
  return out;
}

export function randomBuilding(rng: Rng, half: number): BuildingSpec {
  return {
    x: rng.range(-half, half), y: rng.chance(0.2) ? rng.range(0, 30) : 0, z: rng.range(-half, half),
    yaw: rng.chance(0.5) ? 0 : rng.range(-Math.PI, Math.PI),
    w: rng.range(8, 45), h: rng.range(5, 90), d: rng.range(8, 45),
    style: rng.int(0, 6), seed: rng.int(0, 1e9), district: rng.int(0, 4),
  };
}

/** Solid boxes and no-fly zones at any heading, `count` of them, owners from 0. */
export function clutter(rng: Rng, count: number, half: number): StaticWorld {
  const world = new StaticWorld();
  world.addBox(0, -5, 0, 2000, 5, 2000, 0, SOLID | GROUND, -1);
  for (let k = 0; k < count; k++) {
    world.addBox(
      rng.range(-half, half), rng.range(0, 40), rng.range(-half, half),
      rng.range(1, 12), rng.range(1, 20), rng.range(1, 12),
      rng.chance(0.3) ? 0 : rng.range(-3, 3), rng.chance(0.25) ? NO_FLY : SOLID, k,
    );
  }
  return world;
}

export function freeLeaves(tree: Octree): number[] {
  const out: number[] = [];
  for (let n = 0; n < tree.count; n++) if (tree.child[n] === FREE) out.push(n);
  return out;
}
