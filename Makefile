.PHONY: bench bench-quick bench-ur5e bench-plots bench-compare bench-compare-quick

bench:
	bash scripts/bench.sh all

bench-quick:
	bash scripts/bench.sh quick

bench-ur5e:
	bash scripts/bench.sh ur5e

bench-plots:
	bash scripts/bench.sh plots

bench-compare:
	bash scripts/bench_compare.sh

bench-compare-quick:
	bash scripts/bench_compare.sh quick
