# Lab 3 report

`main.tex` holds the preamble, the title and the appendix; the content is split per part:

| File | Content |
|---|---|
| `chapters/Part1-1.tex` | Exercise 1, DC motor |
| `chapters/Part1-2.tex` | Exercise 2 (optional), feedback linearisation of the motor |
| `chapters/Part2-1.tex` | Exercises 3 to 5, AERO 2 passivity, PD + gravity, damping and integral action |
| `chapters/Part2-2.tex` | Exercise 6, experimental validation on the AERO 2 |
| `chapters/Conclusion.tex` | What we learned, what worked, lessons for a next experiment |

Build from this folder (twice, for the references):

```sh
pdflatex -interaction=nonstopmode -halt-on-error -jobname=lab3_report main.tex
pdflatex -interaction=nonstopmode -halt-on-error -jobname=lab3_report main.tex
```

All figures in `images/` are written by the scripts: `part1_*` by `Part1Simulation/`, `part2_*` by `Part2Simulation/`. The block diagrams were exported from the current models with Simulink's `print -s`.
