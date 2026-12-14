---
trigger: model_decision
description: "Mandatory rules when writing, editing, formatting, or reviewing thesis/report content, tables, captions, or graph commentary in this project (Thuyết minh/, figures/)."
---

# Report Writing & Graph Commentary Rule

Before drafting or editing any report section, table, caption, or graph commentary:
1. Read `Thuyết minh/RULES_OF_REPORT.md` (and `docs/THESIS_GUIDELINES.md` when referring to figures or Fuzzy PD).
2. Inspect actual PNG files in `figures/` and pull exact metrics from `plant/tricopter_params.m`, `README.md`, or MATLAB R2026b outputs — never fabricate numbers or citations.
3. Format all data tables with default all-cell borders (`Table Grid`, `top/bottom/left/right/insideH/insideV = single sz=4 #000000`, no shading), header row Bold, data rows Regular, `w:tblHeader` enabled. Exclude `1x1` MATLAB code blocks.
4. Keep content header as `PBL 4: Thiết kế hệ thống cơ điện tử`.
5. Enforce impersonal academic Vietnamese, no `!`, no spaces around `/`, lowercase after `:`, decimal `.`, non-breaking space before units (except `%`, `°`), concise captions (no commentary), explicit `Hình X.Y` / `Bảng X.Y` cross-references.
6. Do NOT modify `Thuyết minh/main_report.docx` unless the user explicitly asks to edit it.
