# EasyEDA Pro PCB Placement & Routing Skill

An agent skill for designing, reviewing, optimizing and routing printed circuit boards (PCBs) in **EasyEDA Pro**. It combines a structured PCB design workflow with a reusable offline placement and routing-estimation engine written in Python.

The goal is to improve electrical performance and routability while respecting mechanical and manufacturing constraints, and to reduce repetitive geometry calculations performed by AI coding agents.

## Features

- **PCB design review:** inspect the board outline, layer stack, footprints, pads, nets, tracks, vias, copper areas and design rules.
- **Functional placement:** organize components by circuit function, signal flow, return-current paths and mechanical constraints.
- **Pad-aware optimization:** search component translations and rotations using actual pad geometry rather than component centers alone.
- **Electrical priorities:** optimize analog networks before logic and power networks, subject to mandatory constraints and critical return paths.
- **Parallel passive placement (V4.9):** detect nearby two-terminal passive components connected across the same two nets, align matching pads and optimize the resulting pairs as rigid blocks.
- **Rotation optimization:** evaluate orthogonal orientations, including up to 16 combinations for eligible neighboring passive pairs.
- **Routing assessment:** estimate trace lengths, routing coverage, congestion, detours and via requirements.
- **Layout verification:** check connectivity, copper continuity, dangling tracks, orphaned vias, electrical clearances and manufacturing constraints. Run the actual EasyEDA DRC when available.
- **Reversible editing:** preserve fixed or locked objects, back up the initial board, apply changes in controlled batches and compare before/after metrics.

## Getting started

Clone the repository:

```bash
git clone https://github.com/dbrouste/SKILL-PCB-EASYEDA.git
```

Use the repository as an agent skill by importing or registering its directory with a skill-capable assistant, following that application's skill installation procedure. Keep `SKILL.md`, `references/` and `scripts/` together.

Example prompts for an agent with the skill installed:

> Use the easyeda-pcb skill to optimize the placement of my existing two-layer PCB without routing it.

> Review my mixed-signal PCB layout, identify critical analog loops and propose placement improvements before routing.

> Detect nearby parallel passive components, optimize their relative orientations and preserve the aligned pairs during subsequent placement passes.

### Requirements

- EasyEDA Pro and an accessible PCB project for exporting geometry and applying board changes.
- A supported EasyEDA Bridge or documented CLI/API integration for automated interaction with the editor.
- Python 3 for the offline optimization scripts. The supplied workflow uses the Python standard library.
- Project-specific geometry, mechanical constraints, net classifications and electrical design requirements.

The offline Python scripts do not need a running EasyEDA instance once the input data has been exported.

## Design workflow

| Stage | Description |
| --- | --- |
| 1. Inspect and back up | Confirm the target board, copper layer count, netlist, units and fixed objects. Save the original state. |
| 2. Functional placement | Position mechanical anchors, connectors and functional blocks; prioritize sensitive and critical circuits. |
| 3. Export and prepare | Export pad and physical geometry; build project-specific configuration files and a clean working model. |
| 4. Optimize placement | Evaluate translations, rotations, electrical groups and parallel passive blocks. Compare admissible candidates. |
| 5. Assess routability | Estimate routes, lengths and transitions; inspect congestion and critical connections. |
| 6. Apply and route | Apply verified changes through EasyEDA, route critical nets first and rebuild copper areas. |
| 7. Verify | Compare metrics, check connectivity, inspect return paths and run DRC before manufacturing. |

## Placement engine V4.9

The engine is located in [`scripts/pcb-placement/`](scripts/pcb-placement/). It separates numerical optimization from editing the PCB.

### Parallel passive optimization

For eligible movable, same-side, two-pad resistors, capacitors, inductors and ferrite beads sharing the same two distinct nets, the engine:

1. Detects nearby candidates (default search radius: 3.5 mm).
2. Matches local, disjoint pairs and keeps distant components independent.
3. Tests aligned orientations with matching-net pads on the same side.
4. Preserves successfully aligned pairs as rigid blocks during compatible subsequent optimization passes.

Alignment is not mandatory when it violates a geometry or electrical constraint or worsens a higher-priority metric. The objective is improved connectivity and routability, not simply a visually regular layout.

### Example offline workflow

Export the board using the included JavaScript exporters and prepare the project-specific configuration files described in the [V4.9 technical guide](references/placement-v49.md).

From a separate working directory, set the path to the engine. The following example uses a POSIX shell:

```bash
ENGINE=/path/to/SKILL-PCB-EASYEDA/scripts/pcb-placement

python "$ENGINE/enrich_geometry.py" geometry-raw.json physical.json --out geometry-enriched.json

python "$ENGINE/prepare_unrouted.py" geometry-enriched.json config.json electrical.json --out-dir clean

python "$ENGINE/optimize_parallel.py" \
  clean/geometry.json clean/config.json groups.json \
  clean/electrical.json routing.json classes.json \
  --out placement.json --rounds 2 --trials 18

python "$ENGINE/audit_routing.py" \
  clean/geometry.json clean/config.json routing.json \
  --proposal placement.json --out audit.json
```

The initial optimization mode assumes an existing, valid functional placement. It is not a complete placer starting from an unpositioned netlist. For refinement of compatible V4.7/V4.8 routed simulation proposals, see the technical guide.

## Repository structure

```text
SKILL-PCB-EASYEDA/
├── README.md
├── SKILL.md                        # Main agent instructions (French)
├── agents/
│   └── openai.yaml                 # Agent skill metadata
├── assets/
│   └── icon.svg
├── references/
│   ├── conception.md               # PCB design guidance
│   └── placement-v49.md            # Detailed engine workflow (French)
└── scripts/
    └── pcb-placement/
        ├── cadmust/                 # Included placement engine
        ├── examples/                # Minimal synthetic configuration
        ├── export_geometry.js
        ├── export_physical_geometry.js
        ├── enrich_geometry.py
        ├── prepare_unrouted.py
        ├── optimize_parallel.py
        ├── optimize_alternating.py
        ├── optimize_rotations.py
        ├── audit_routing.py
        ├── extract_via_plan.py
        └── ...                      # Additional optimization and routing scripts
```

## Limitations

- The placement search is bounded and does not guarantee a global optimum.
- The current offline geometry model assumes rectangular board outlines and simplified keepout constraints; unsupported geometry must be reviewed separately.
- The routing simulator uses two signal faces and simplified routing rules. It does not validate multilayer routing, controlled impedance or manufacturer-specific DRC requirements.
- Estimated route lengths and via plans are proposals, not verified physical routes. The scripts do not write directly to EasyEDA.
- Copper-plane continuity, critical return paths, thermal performance, mechanical fit and manufacturability must be checked on the actual PCB.
- The sample configuration is illustrative, not a production-ready rule set.

## Documentation and third-party code

- [Skill instructions](SKILL.md)
- [PCB design guidance](references/conception.md)
- [Placement engine V4.9 — technical guide](references/placement-v49.md)
- [EasyEDA Pro documentation](https://prodocs.easyeda.com/en/)

The repository includes **CadMust-Neo** by Remi Blokker ([MIT license](scripts/pcb-placement/cadmust/LICENSE)) and EasyEDA exporters adapted from **lceda-pcb-automation** by Soren Qin ([MIT license](scripts/pcb-placement/LICENSE-LCEDA)). Their respective license notices are preserved. No repository-wide license for the remaining code has been specified.
