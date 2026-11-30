# Real2Sim N3-09B design

## Goal
Local Windows CPU app: read nuScenes metadata, preview two vehicles in 2D, generate speed/gap variants, export OpenSCENARIO ZIP, import CARLA result ZIP and evaluate trajectories.

## Approved decisions
- Python 3.10, Streamlit/Plotly UI; no hosting, REST API or GPU requirement on the authoring machine.
- CARLA 0.9.16 and ScenarioRunner v0.9.16 on a separate machine.
- OpenSCENARIO XML 1.0, built-in ScenarioRunner controllers, no custom/teleport replay fallback.
- MVP: ego and one leading car, straight road, no intersections. Relocate the situation onto an existing CARLA road with one rigid coordinate transform, never claim reconstruction of the original map.
- nuScenes mini first; metadata only; no sensor processing, object detection or tracking.
- Default clip 5s, allowed 3-10s, 20Hz linear position interpolation and unwrapped heading, no extrapolation, maximum annotation gap 0.75s.
- Default variants: speed factors [0.8,1.0,1.2], bumper gap offsets [-5,0,5] metres. Shared supported time horizon. Reject initial overlap, gap <2m, speed outside 0-30m/s, |acceleration| >6m/s², lateral acceleration >3m/s² or off-road footprint.
- Keep source-labelled samples, interpolated samples, mapping distortion and replay error separate.
- Exchange files with portable relative paths, hashes, provenance, target versions, road profile and actual blueprint bounding boxes.
- Report offline-valid, runtime-success, coverage and replay-pass separately. Never fit time/space to hide replay error; never imply rarity from TTC alone.

## Binding runtime gate
Before expanding the exporter or implementing Tasks 2-8, run a two-car probe on actual CARLA 0.9.16 + ScenarioRunner v0.9.16: 5m/s, 20m bumper gap, 5 seconds, synchronous 20Hz, coverage >=95%, ADE per actor <=1m, complete trajectory without initial overlap.
If no target is reachable, prepare the runnable probe kit and stop at this gate. A fake client or synthetic result does not satisfy runtime acceptance.

## Target road profile
Capture an existing CARLA driving lane, no junction, total heading deviation <=5 degrees. Include sampled centreline, lane widths, surface elevation, actor origins and actual bounding boxes for both selected blueprints. Check full footprint, not only actor origin.

## Delivery
One independently testable task at a time, RED/GREEN tests and task commits. CMD instructions. Do not modify third-party ScenarioRunner source.
