# Bench results

`python tools/bench.py run <device>` writes one folder per run here:
`bench_results/<device>/<date-time>/` with `report.md`, `report.json`, `session.log`
and one CSV per data stream. Run folders are git-ignored by default; commit the ones
you want to keep as evidence (`git add -f bench_results/baro/20261117-104033`).
