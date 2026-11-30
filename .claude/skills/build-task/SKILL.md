---
name: build-task
description: Implement the next ready task of a spec in specs/<feature>/, verify it, and record progress so other agents can pick up the rest. Use after the specs skill has produced task files, or when the user says "implement next task", "build <feature>", "làm task tiếp theo", "làm hết các task".
argument-hint: "<feature> [task-id] [--all]"
---

# Build Task

Turns one task file from `specs/<feature>/tasks/` into working, verified code. Follow the multi-agent rules in `AGENTS.md`.

## 1. Find the spec

- With a `<feature>` argument: use `specs/<feature>/spec.json`.
- Without one: list `specs/*/spec.json`. If exactly one has `status: in_progress`, use it; otherwise ask which feature.
- If `ready_for_implementation` is `false`, say what is missing (unapproved phase, pending validation) and suggest the `specs` skill. Continue only if the user explicitly says to go ahead anyway.

## 2. Pick a task

- With a `task-id` argument: use that task.
- Otherwise pick the first task in `task_registry` that is `pending`, whose `dependencies` are all `done`, and that has no `owner` or is owned by you.
- Skip tasks another agent holds `in_progress`. If nothing is ready, report what is blocking and stop.

## 3. Claim it

In `spec.json.task_registry`, set `status: in_progress`, `owner` (your agent name: `claude`, `codex` or `gemini`), `started_at` and `last_updated_at` (ISO 8601 with timezone). Set `current_phase: develop`.

## 4. Load context

Read the whole task file, the requirements it references in `requirements.md`, and the relevant sections of `design.md`, especially **Canonical Contracts & Invariants**, which must be followed verbatim. Read the existing code in Related Files before editing it.

## 5. Implement

- Work through Implementation Steps in order and tick each checkbox (`- [x]`) as it is done.
- Stay within the task's scope and Related Files. If the task turns out to be wrong or incomplete, note it in the Progress Log rather than silently expanding scope; ask the user if it changes the design.

## 6. Verify

- Run every command listed under **Verification & Evidence**.
- Run the project's tests, lint and typecheck (see `AGENTS.md` → Project context, `package.json` scripts, `pyproject.toml`, etc.).
- On failure: read the output, fix, re-run. After 3 failed attempts on the same problem, mark the task `blocked` with the error in `blocker` and report.
- Check every **Completion Criteria** item; do not mark done on partial work.

## 7. Record and commit

- Task file: append to `## Progress Log` (create the section if missing): date, agent, what changed, how it was verified, anything left.
- `task_registry`: `status: done`, `completed_at`, `last_updated_at`.
- If the repo uses git: commit only the files for this task, message `<type>(<task-id>): <title> [<agent>]`. Do not push.

## 8. Report and continue

Report in the user's language: task done, files changed, verification evidence, next ready task.

- With `--all` (or "làm hết"): loop back to step 2 until no task is ready or one is blocked.
- When every task is `done`: set `progress.develop: done` if present, and suggest `impact-analysis` then `code-review` for the feature.
