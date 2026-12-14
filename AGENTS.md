# Workspace Rules (`PBL5_Remake`)

- **MATLAB/Simulink tasks:** Follow `AGENT.md` (always use MATLAB R2026b at `C:\Program Files\MATLAB\R2026b\bin\matlab.exe`, single source of truth `plant/tricopter_params.m`, never `addpath('legacy')`).
- **Report writing, tables, captions, and graph commentary:** Whenever drafting, editing, or reviewing report text (`Thuyết minh/`), tables, or plot commentary (`figures/`), ALWAYS read and follow `Thuyết minh/RULES_OF_REPORT.md` (and `docs/THESIS_GUIDELINES.md` for plot grouping/figure mapping):
  - All data tables default to full grid borders on every cell (`Table Grid` / `All Borders`, `single`, `sz=4`, `#000000`, no shading); bold header row only, regular data rows; set `w:tblHeader`. Never modify `1x1` MATLAB code tables.
  - Keep report header `PBL 4: Thiết kế hệ thống cơ điện tử`.
  - Ground every parameter and metric in actual project code/simulation outputs (`tricopter_params.m`, `compare_controllers.m`, `README.md`) and inspect target PNGs in `figures/` before commenting. Never fabricate numbers or references.
  - Use impersonal academic Vietnamese, hedging, decimal `.`, no `!`, no spaces around `/`, lowercase after `:`, concise captions without analysis, and explicit `Hình X.Y` / `Bảng X.Y` references.
- **Protected files:** Do NOT edit `Thuyết minh/main_report.docx` or `GEMINI.md` unless the user explicitly instructs to modify them.
