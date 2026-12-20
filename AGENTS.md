## Agent skills

### Issue tracker

GitHub Issues on `112ab0058/ros2_racecar` via `gh` CLI (PRs as a request surface: no). See `docs/agents/issue-tracker.md`.

### Triage labels

Default five canonical labels (`needs-triage`, `needs-info`, `ready-for-agent`, `ready-for-human`, `wontfix`). See `docs/agents/triage-labels.md`.

### Domain docs

Single-context layout (`GLOSSARY.md` + `docs/adr/` at repo root). See `docs/agents/domain.md`.

### Coding & reference discipline

All subagents writing or reviewing code must read [docs/agents/coding-guide.md](docs/agents/coding-guide.md) and cross-check authoritative constants against [docs/REFERENCE.md](docs/REFERENCE.md) and [docs/PHYSICAL_DEFECTS.md](docs/PHYSICAL_DEFECTS.md). Decoupled follow-up enhancements live in [docs/BACKLOG.md](docs/BACKLOG.md).

## R550 Clean-Slate Safety & Architecture Rules

1. **Vocabulary & ADRs**: Always use the canonical domain terms in [GLOSSARY.md](GLOSSARY.md) (never the `_Avoid_` synonyms, e.g., use **操作控制台** / **唯讀監看台** instead of `統一控制台`) and respect [docs/adr/0001](docs/adr/0001-sibling-runtime-workspace-and-var-under-srv.md)–[0005](docs/adr/0005-reeds-shepp-and-known-free-corner-reverse-maneuver.md).
2. **Zero cross-package internal imports**: Packages (`r550_base`, `r550_lidar`, `r550_sim`, `r550_navigation`, `r550_mission`, `r550_web`, `r550_vlm`, `r550_hsv`, `r550_fusion`, `r550_bringup`) must NEVER import each other's internal Python modules or C++ headers. Communicate exclusively via `r550_msgs`, standard ROS 2 topics/services/actions, Parameter Service, and `ament_index` `settings_schema.yaml` manifests.
3. **Zero `cv_bridge`, zero `gradio`**: All image pipelines use `sensor_msgs/CompressedImage` with Pillow/NumPy (`numpy<2` in `/opt/venv`). Never introduce `cv_bridge` or `gradio`.
4. **Pure Docker & sibling runtime workspace isolation**: Deployment targets pure Docker (`orin` on JetPack 7.2 / L4T `r39.2` / CUDA `13.2.1` and `sim` on desktop Gazebo). Host `repo`/`ws`/`var` paths may live in any user directory (keeping overlap checks and `/root` rejection), with `/srv/projects/{repo,ws,var}` as fixed container-internal mounts. Staging via `tools/sync_and_build.sh` reads `tools/runtime_packages.txt` and must always exclude `r550_sim`.
5. **Traceable constants & `Why` comments**: Never leave unnamed physical/environment magic numbers in code or configs. Extract named constants with `# Ref: docs/REFERENCE.md#<ID>` or `# Ref: docs/PHYSICAL_DEFECTS.md#PHY-xx` comments, and explain the **Why** behind non-obvious guards and concurrency/timing logic.
6. **Real-car hardware safety invariants**:
   - `r550_base` defaults to `enable_commands: false` and enforces the bottom-most **安全閘** (E-stop, auth timeout, `0.3 s` cmd timeout, `0.5 s` feedback timeout, filtered low-voltage hysteresis, and no spot-turning).
   - C30D power-on requires a **10 s stationary window** for firmware single-sample gyro zeroing; never connect host USB to the C30D right-side flashing port (use the middle USB-C port, fixed by-id `0002`).
   - Orin power is wired directly from the battery split (independent of the chassis motor switch).
   - Always run a wheels-off air test before any floor run.
   - `/sim/ground_truth` is strictly for automated verification and must never feed control or localization nodes.
