# pstack model configuration. One line per role. Delete a line to fall back to the skill default.
# `inherit-parent` or `auto` as a value: the role runs on the parent chat model (omit Task `model` and spawn `generalPurpose`). Alias entries in a panel list still count toward its fan-out.
# `sol` or `astra` as a value: spawn that `subagent_type`, omit Task `model`, and pass the level as Task `effort`.
# defaults: 3
# budget: medium (high)
feature, refactoring: opus medium
bug-fix: opus medium
perf-issue: opus medium
hillclimb: opus medium
judgment and prose: opus medium
arena runners: fable medium, opus medium, sol medium
arena cross-judge pool: sol medium, astra medium
swarm workers: sol medium
interrogate reviewers: fable medium, opus medium, astra medium
