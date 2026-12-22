# Scripts Directory

Utility scripts organized by purpose for Rob Box development and operations.

## 📂 Structure

### [build/](build/)
Docker image building and CI/CD utilities
- `local-build.sh` - Local Docker builds
- `set-docker-tags.sh` - Manage Docker tags based on git branch
- (`patch_*_workflows.sh` удалены по ADR-0166: разовые патчи 2025 года)
- 📖 See [build/README_DOCKER_MANAGEMENT.md](build/README_DOCKER_MANAGEMENT.md) for detailed Docker documentation

### [dialogue/](dialogue/)
Console for the robot's dialogue v2 turn — no ROS2, no robot required
- `run.ps1` / `run.sh` - Start the console (picks the repo `.venv`, forces UTF-8)
- `chat.py` - REPL around the dry stand `scripts/dialog/dry_stand.py` (real turn engine, fake tool owners)
- 📖 See [dialogue/README.md](dialogue/README.md) — what matches the robot and what doesn't

### [dialog/](dialog/)
Dialogue v2 without the robot: dry marathon (`dry_marathon.py`), dry stand (`dry_stand.py`), log metrics
- `understanding_measure.py` - code-vs-model understanding measurement (variants A/B/C, corpus in `understanding_corpus/`)

### [diagnostics/](diagnostics/)
System diagnostic and troubleshooting tools
- `diagnose_data_flow.sh` - Camera data flow Vision→Main
- `monitor_system.sh` - Robot system monitoring
- `check_links.py` - Broken links in `*.md` files
- `vesc_can_plot.py` - Wheel speed, motor current and duty from a CAN log (no ROS)
- `vesc_battery_log.py` - Battery voltage from the CAN bus: a recorder that survives power loss and a discharge report

### [maintenance/](maintenance/)
Project maintenance utilities
- `generate_apriltags.py` - AprilTag generation

### [setup/](setup/)
Raspberry Pi setup and configuration
- `setup_main_pi.sh` - Main Pi configuration
- `setup_vision_pi.sh` - Vision Pi configuration
- `install_aliases.sh` - Install development aliases

### [testing/](testing/)
Testing and validation scripts
- `test_monitoring_config.py` - Monitoring validation
- Zenoh router addresses of all three Pis are checked in CI by `tests/unit/docker/test_common_zenoh_config.py`

## 🚀 Quick Examples

```bash
# Chat with the robot's dialogue system locally (no ROS2)
./scripts/dialogue/run.sh

# Build Docker image locally
./scripts/build/local-build.sh voice-assistant

# Monitor robot system
./scripts/diagnostics/monitor_system.sh

# Setup new Raspberry Pi
./scripts/setup/setup_vision_pi.sh

# Validate the monitoring configuration
python3 scripts/testing/test_monitoring_config.py
```

## 📚 Related Documentation

- [Docker Management Guide](build/README_DOCKER_MANAGEMENT.md) - Comprehensive Docker documentation
- [CI/CD Pipeline](../docs/CI_CD_PIPELINE.md)
- [Docker Standards](../docs/development/DOCKER_STANDARDS.md)
- [Agent Guide](../docs/development/AGENT_GUIDE.md)
