# Diverse traffic feedback update

User-requested update on 2026-12-04: vary the mostly white traffic, include bus/van/truck, keep roughly20–30 vehicles, and distribute traffic across directions, roads and lanes. Implement these requested changes directly on the existing physical intersection demo; retain its crossing-intruder accident and60-second horizon.

## Concrete behavior

- Default20 vehicles; maximum30. New CLI preparation uses multidirectional layout and30Hz as additionally requested by the user. Expose --fps20/30, persist step=1/fps, and retain the existing legacy20Hz bundles unchanged. Keep legacy scene/bundle loading and reproduction of the already verified two-route demo.
- Assign a persisted saturated RGB palette to each actor, with at least six distinct nonwhite colors. Keep ego blue and intruder red; distribute other colors across traffic instead of a single gray/white default.
- New scenes contain all four categories: car, van, truck, bus, with more than one car blueprint when available. Use actual installed blueprint library and recolorable variants. Measure each selected blueprint's dimensions and bbox offsets before planning; do not borrow Tesla dimensions for buses/trucks.
- Capture at least four distinct inbound lane keys across at least three approach directions at the same real junction. Distinct turns from the same entry lane do not count as independent inbound lanes. Distribute vehicles among these routes, with no more than half the total on one inbound lane.
- Use actual connected routes, full initial lane footprint and mutual overlap validation with each actor's measured dimensions. Respect long-vehicle capacity and assign a long vehicle only where its full footprint fits. Reject insufficient topology/fleet capacity without silently dropping the requested categories/count.
- Maintain the primary ego/intruder conflict and seed-based variation. Background vehicles physically follow their own lane routes, and stop at route boundaries. No teleportation or target-velocity forcing during movement.
- Reserve two measured car followers behind ego and exclude stationary background bodies from the swept initial approach of ego/intruder. Live review found that a wide staged bus can otherwise block the intruder before its intended crossing.
- On Town10, measured Fusorosa bbox is10.27m long and3.94m wide, exceeding the3.5m individual lanes. Capture separate actual same-direction adjacent Driving-lane corridor geometry/provenance; wide buses may use a recorded physical NPC lane offset there. Keep normal bodies on nominal lane centerlines. Validate offset-aware full footprints and mutual SAT; brake wide bodies before measured corridor narrowing. Never widen lane metadata artificially or include opposing/sidewalk space.
- Export each actor's category, blueprint, color and measured bbox; runtime verifies actual spawned blueprint/dimensions/colors. Retain source routes, lane identity and approach group for auditing.

## Implementation approach

Extend the existing demo contracts and builder, rather than creating a second traffic engine. Add a dedicated fleet-capture module and multidirectional scene planner; reuse junction sampling, NPC controllers, collision sensors and evaluator. Do not use arbitrary Traffic Manager spawning because it would bypass prepared routes and evidence controls. Fixed probe remains unchanged.

Additive defaults preserve old bundles: model layout defaults to legacy_two_route when absent; new prepare CLI explicitly selects multidirectional. Optional actor color/category and route lane/approach metadata have legacy defaults. Existing bundles must regenerate the same old XML. The old bundle does not gain new traffic merely by rerunning it: prepare/build a fresh scene/bundle.

## Validation

Tests cover20/30 count bounds, palette/category persistence, measured blueprint selection and cleanup, direction/lane diversity, long-vehicle packing and overlap rejection, category/color XSD output, runtime verification and legacy bundle loading. Run full suite and independently review. A real CARLA preparation and run must validate the new fleet/layout before any live-success claim; preserve old results separately.
