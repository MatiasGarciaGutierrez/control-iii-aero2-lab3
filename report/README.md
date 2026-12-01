# Lab 3 report

[Open the compiled report](lab3_report.pdf). The source uses the Lab 2
format: a compact title and author line, Part I and Part II divisions, run-in bold answer labels, and part-specific equation and figure numbering. The individual answers remain in separate files. Open
[main.tex](main.tex) as the root document in your LaTeX editor.

## Where to write

| Location | Content |
| --- | --- |
| [main.tex](main.tex) | Title block, Part I and Part II headings, question headings, and the order of included files |
| [preamble.tex](preamble.tex) | Document style, numbering, and shared macros |
| [sections/part1/](sections/part1/) | Q1 model setup and separate files for Q1(a–d), plus optional Q2 |
| [sections/part2/](sections/part2/) | Separate files for Q3(a–b), Q4(a–d), Q5(a–b), and Q6 procedure, results, discussion, and optional comparison |
| [Q6 hardware results](sections/part2/q6_hardware_results.tex) | Response areas for the three required bench stages |
| [appendices/](appendices/) | Captions and layout for the exported Simulink diagrams |
| [images/](images/) | Report-ready figure assets |

Write prose directly in your section's \`.tex\` file. The section files
contain LaTeX body content and compile through \`main.tex\`. Retain the course
question headings. Replace visible “Response pending” prompts with your answers, and use section-specific labels for new references, such
as \`fig:q6-stage2-pitch\`. Give new figures descriptive names under
\`images/part1/\` or \`images/part2/\` so two edits can add figures independently.

## Work in parallel

- Agree on who edits each question or subquestion. For example, one person
  can work in \`q4c_simulation.tex\` while the other adds bench data to
  \`q6_hardware_results.tex\`.
- Start each branch from the latest \`main\` and commit the section source and
  its figures together. Coordinate edits to the shared preamble and master
  file when changing report-wide formatting or order.
- Build local previews into the ignored \`results/\` directory. After the
  section changes are merged, one person rebuilds the published PDF in a
  separate commit. This keeps the generated binary out of parallel section
  edits.

## Build a local preview

From the repository root:

\`\`\`sh
mkdir -p results/latex-report
cd report
pdflatex -interaction=nonstopmode -halt-on-error -jobname=lab3_report -output-directory=../results/latex-report main.tex
pdflatex -interaction=nonstopmode -halt-on-error -jobname=lab3_report -output-directory=../results/latex-report main.tex
\`\`\`

Open \`results/latex-report/lab3_report.pdf\` from the repository root.
For the publication commit, copy that file to \`report/lab3_report.pdf\`.

## Figure sources

To regenerate the tracking figure, run \`setup_project; part2_aero2\` from the
MATLAB repository root and export \`layout\` to
\`report/images/part2_tracking_errors.png\`.

Appendix A contains the DC motor export. Appendix B contains the PD yaw
loop, both Lab 3 AERO 2 simulation models, and the QUARC wiring reference. The Lab 2 QUARC diagram comes from
the [model used in the earlier lab session](https://github.com/MatiasGarciaGutierrez/control-iii-aero2-lab/blob/a898f4f3f239a150ff195541e73c3f83bba4f257/real_hardware/lin_feedback_Lars_Matias.slx).
It is included as a hardware wiring reference for Lab 3.
