# Lab 3 report

The [compiled report](lab3_report.pdf) accompanies the editable [LaTeX source](main.tex). From this folder, run:

```sh
pdflatex -interaction=nonstopmode -halt-on-error -jobname=lab3_report main.tex
pdflatex -interaction=nonstopmode -halt-on-error -jobname=lab3_report main.tex
```

To regenerate the tracking figure, run `setup_project; part2_aero2` from the MATLAB repository root and export `layout` to `report/images/part2_tracking_errors.png`.

## Diagram sources

Appendix A includes direct Simulink exports of the DC motor, the Lab 3 PD yaw loop, and the two Lab 3 simulation models. The Lab 2 QUARC diagram comes from the [model used in the earlier lab session](https://github.com/MatiasGarciaGutierrez/control-iii-aero2-lab/blob/a898f4f3f239a150ff195541e73c3f83bba4f257/real_hardware/lin_feedback_Lars_Matias.slx). It is included as a hardware wiring reference for Lab 3.
