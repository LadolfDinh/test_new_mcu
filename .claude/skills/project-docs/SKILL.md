---
name: project-docs
description: Create or refresh the project's documentation set in docs/ (codebase summary, overview, code standards, architecture, etc.) and the Project context section of AGENTS.md. Use when docs/ does not exist yet, when docs are out of sync after changes, or when asked to "document the project", "tạo tài liệu dự án", "cập nhật docs".
argument-hint: "init | update"
---

# Project Docs

Other skills (`specs`, `impact-analysis`) read `docs/codebase-summary.md`, `docs/code-standards.md` and `docs/system-architecture.md` when they exist, so keeping these current makes every agent cheaper and more accurate.

## Choose the mode

- `docs/` does not exist, or the user says `init` → follow `references/docs-init.md`.
- `docs/` exists, or the user says `update` → follow `references/docs-update.md`.

## Adjustments to the reference files

- **Repomix:** prefer `npx repomix` (no global install). Install it globally only if the user agrees. Delete `repomix-output.xml` when you are done and do not commit it.
- **AGENTS.md:** the references mention creating an `AGENTS.md`. In this setup `AGENTS.md` lives at the repo root and is shared by all agents. Only update its `## Project context` section; never edit the block between `<!-- ai-kit:start -->` and `<!-- ai-kit:end -->`.
- Write the docs in English unless the user asks otherwise; report to the user in their language.
