# Lab 3 report

The [compiled report](lab3_report.pdf) accompanies the editable [LaTeX source](main.tex). From this folder, run:

```sh
pdflatex -interaction=nonstopmode -halt-on-error -jobname=lab3_report main.tex
pdflatex -interaction=nonstopmode -halt-on-error -jobname=lab3_report main.tex
```

To regenerate the tracking figure, run `setup_project; part2_aero2` from the MATLAB repository root and export `layout` to `report/images/part2_tracking_errors.png`.
