## Agent skills

### Issue tracker

GitHub Issues on `112ab0058/ros2_racecar` via `gh` CLI (PRs as a request surface: no). See `docs/agents/issue-tracker.md`.

### Triage labels

Default five canonical labels (`needs-triage`, `needs-info`, `ready-for-agent`, `ready-for-human`, `wontfix`). See `docs/agents/triage-labels.md`.

### Domain docs

Single-context layout (`GLOSSARY.md` + `docs/adr/` at repo root). See `docs/agents/domain.md`.

## R550 Clean-Slate Safety & Architecture Rules

1. **Vocabulary & ADRs**: Always use the canonical domain terms in [GLOSSARY.md](GLOSSARY.md) (never the `_Avoid_` synonyms) and respect [docs/adr/0001](docs/adr/0001-sibling-runtime-workspace-and-var-under-srv.md)–[0004](docs/adr/0004-schema-driven-web-console-and-readonly-vlm-sidecar.md).
2. **Zero cross-package internal imports**: Packages (`r550_base`, `r550_lidar`, `r550_sim`, `r550_navigation`, `r550_mission`, `r550_web`, `r550_vlm`, `r550_bringup`, and future vision packages) must NEVER import each other's internal Python modules or C++ headers. Communicate exclusively via `r550_msgs`, standard ROS 2 topics/services/actions, Parameter Service, and `ament_index` `settings_schema.yaml` manifests.
3. **Zero `cv_bridge`, zero `gradio`**: All image pipelines use `sensor_msgs/CompressedImage` with Pillow/NumPy (`numpy<2` in `/opt/venv`). Never introduce `cv_bridge` or `gradio`.
4. **Sibling runtime workspace isolation**: Never bind tools or runtime paths to `$HOME`, `/home/*`, or `/root`. Staging via `tools/sync_and_build.sh` reads `tools/runtime_packages.txt` and must always exclude `r550_sim`.
5. **Real-car hardware safety invariants**:
   - `r550_base` defaults to `enable_commands: false` and enforces the bottom-most **安全閘** (E-stop, auth timeout, `0.3 s` cmd timeout, `0.5 s` feedback timeout, filtered low-voltage hysteresis, and no spot-turning).
   - C30D power-on requires a **10 s stationary window** for firmware single-sample gyro zeroing; never connect host USB to the C30D right-side flashing port (use the middle USB-C port, fixed by-id `0002`).
   - Orin power is wired directly from the battery split (independent of the chassis motor switch).
   - Always run a wheels-off air test before any floor run.
   - `/sim/ground_truth` is strictly for automated verification and must never feed control or localization nodes.
