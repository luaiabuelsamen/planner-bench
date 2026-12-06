"""planner-bench's CLI with the tracks' disk floor set to 8 GB (T7 resumption, docs/runs.md); arguments as the CLI's."""
import runpy
import sys

import planner_bench.tracks.common as c

c.MIN_FREE_GB = 8.0
sys.argv = ["planner-bench"] + sys.argv[1:]
runpy.run_module("planner_bench.cli", run_name="__main__")
