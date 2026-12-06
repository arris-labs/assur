# Provenance

| Design question | Source and use |
| --- | --- |
| How is agent work planned and verified? | The sibling Estema repository supplied the graded workflow, review and session tools, docs lifecycle and Git-hook structure. Assur adapts these to rigid-body solves and the baseline gate. |
| What does the assembly library own? | The [Assur charter](SEED.md#3-the-assembly-boundary) assigns placement solving and diagnostics to Assur and geometric selection and repair to consumers. |
| Which family practices inform verification? | The [heritage section of the charter](SEED.md#8-heritage) identifies Laman's solver/checker separation, Arris's fixture reduction, and Estema's caller-owned integration records. |
