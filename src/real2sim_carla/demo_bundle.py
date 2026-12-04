"""Immutable, integrity-checked offline artifacts for the physical demo."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

from real2sim.demo_exporter import export_demo_xml
from real2sim.demo_models import DemoScene
from real2sim.exporter import validate_xml


def build_demo_bundle(scene: DemoScene, output: Path) -> Path:
    """Write a new bundle; refuse to overwrite any existing output directory."""
    scene = DemoScene.model_validate(scene.model_dump())
    scene_bytes = scene.model_dump_json(indent=2).encode("utf-8")
    xml = export_demo_xml(scene)
    payloads = {"scene.json": scene_bytes, "demo.xosc": xml}
    manifest = {
        "schema_version": 1,
        "offline_valid": True,
        "runtime_status": "not_run",
        "requires_runtime": "real2sim_carla.demo_runtime",
        "standalone_openscenario": False,
        "target": {"carla": "0.9.16", "scenario_runner": "v0.9.16", "openscenario": "1.0"},
        "controller": "npc_vehicle_control",
        "files": {name: hashlib.sha256(value).hexdigest() for name, value in payloads.items()},
    }
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    for name, value in payloads.items():
        (output / name).write_bytes(value)
    (output / "manifest.json").write_text(
        json.dumps(manifest, indent=2, allow_nan=False), encoding="utf-8")
    return output


def load_demo_bundle(path: Path) -> DemoScene:
    """Validate hashes, scene contracts, XSD, and XML/source agreement."""
    path = Path(path)
    manifest = json.loads((path / "manifest.json").read_text(encoding="utf-8"))
    if (not isinstance(manifest, dict) or manifest.get("schema_version") != 1
            or not isinstance(manifest.get("files"), dict)
            or set(manifest["files"]) != {"scene.json", "demo.xosc"}):
        raise ValueError("Unsupported demo manifest or missing reference files")
    payloads = {}
    for name, digest in manifest["files"].items():
        payloads[name] = (path / name).read_bytes()
        if hashlib.sha256(payloads[name]).hexdigest() != digest:
            raise ValueError(f"File hash mismatch: {name}")
    scene = DemoScene.model_validate_json(payloads["scene.json"])
    validate_xml(payloads["demo.xosc"])
    if payloads["demo.xosc"] != export_demo_xml(scene):
        raise ValueError("XML differs from regenerated demo reference")
    return scene
