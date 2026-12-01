"""hw/ — hardware layer (CORE, shipped in every build): real flight controller, UDP mesh radio, onboard vision.
Everything here has a no-hardware fallback so tests/run_all.py runs on a laptop: DryRunBackend, loopback UDP, numpy vision."""
