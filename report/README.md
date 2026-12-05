# Lab 3 report

[Compiled PDF](lab3_report.pdf) · [LaTeX entry point](main.tex)

The report follows Lab 2's compact title, bold inline answer labels, and
part-specific equation and figure numbering. The shared style lives in
`preamble.tex`. Edit the question or subquestion file and its figures
together. Build local previews under the ignored `results/` directory.
Regenerate the checked-in PDF after the section changes have been combined.

| Location | Content |
| --- | --- |
| [sections/part1/](sections/part1/) | Paul's DC motor derivations, Simulink runs, and optional feedback linearization |
| [sections/part2/](sections/part2/) | Lars's controller design, simulations, eight recorded AERO 2 runs, and comparison |
| [appendices/](appendices/) | Motor and AERO 2 block diagrams, supporting analysis, and additional bench traces |
| [images/](images/) | Report figures, including Paul's `figures/` subfolder and Lars's AERO 2 plots |

## Build

From the repository root, with pdfLaTeX and TikZ installed:

```sh
mkdir -p results/latex-report
cd report
pdflatex -interaction=nonstopmode -halt-on-error -jobname=lab3_report -output-directory=../results/latex-report main.tex
pdflatex -interaction=nonstopmode -halt-on-error -jobname=lab3_report -output-directory=../results/latex-report main.tex
```

Open `results/latex-report/lab3_report.pdf` from the repository root.
For publication, copy it to `report/lab3_report.pdf`.

## Evidence

- Part I figures use [Paul's two Simulink models and initializer](../matlab/Part1/). The separate [Part I scripts](../Part1Simulation/) cover the earlier experiment settings.
- Part II figures and the run summaries come from [Lars's simulation analysis](../Part2Simulation/) and [device Scope records](../Part2HardwareRun/output_figures/). Q6 labels the full-profile runs with the gains used on the bench. The `Part2HardwareRun/lin_feedback_simplified.slx` file contains a simulated plant.

## Simulator releases

The primary Part I models in `matlab/Part1/` and the Part II simulation
model in `Part2Simulation/` were saved with R2025b. This report build
checks the supplied LaTeX and figures. The primary models were not run in
native R2021a during report reconciliation.
