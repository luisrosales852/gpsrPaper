# Revised manuscript

`main_revised.tex` rebuilds the review copy ("Interleaving Service-Robot
Commands under Execution Failure", 5-page PDF) with the review's changes
applied. The repo's `main.tex` is an older draft and was left untouched.

- Blue text is new or changed; red `[TODO: ...]` / `TBD` needs a number from a
  benchmark rerun on the paper branch. `\finaltrue` hides both.
- Fig. 1 is included as `fig_recovery_sweep.pdf` if present, else a placeholder.
- `main_revised_preview.pdf` was compiled with a stand-in for IEEEtran.cls (CTAN
  was unreachable), so its layout is approximate. Build with the real class.
- Text was transcribed from the PDF; diff it against your source before merging.
