---
name: code-review
description: Review code changes (working tree, staged, a branch or a feature's commits) for bugs, security, performance and maintainability, and report findings ranked by severity. Use before committing or merging, after build-task finishes a feature, or when asked to "review", "kiểm tra code", "soát lỗi".
argument-hint: "[base-branch | commit-range | files]"
---

# Code Review

## 1. Decide the scope

- Argument given: review that branch diff, commit range or file list.
- Otherwise: uncommitted changes (`git diff HEAD`); if there are none, the current branch against its base (`git diff main...HEAD`, or `master`).
- If a spec exists for this work (`specs/<feature>/`), read its requirements and Canonical Contracts so you can check the code against them.

## 2. Read with context

Read each changed hunk together with the surrounding function and its callers. Do not review the diff in isolation.

## 3. Check

**Correctness**
- Logic errors, off-by-one, null/undefined paths, unhandled promise rejections, race conditions.
- Behavior matches the requirement or task; edge cases (empty, large, concurrent, offline) handled.

**Security**
- No hardcoded secrets, keys or tokens.
- Input validated at boundaries (Zod, Pydantic, etc.); output escaped.
- No string-built SQL or shell commands; authorization checked on every protected route.

**Performance**
- No N+1 queries, unbounded loops over remote calls, or work repeated on every render.
- React: stable keys, `useMemo`/`useCallback` only where they matter; images optimized; long lists virtualized.

**Maintainability**
- No `any` in TypeScript without a reason; meaningful names; no duplicated logic.
- Business logic outside UI components; external services wrapped in a service module.
- Comments explain why, not what.

**Tests**
- Changed behavior has tests; tests assert outcomes, not implementation details.
- Run the test suite and report its result.

## 4. Report

List findings most severe first. For each: **severity** (critical / major / minor / nit), `file:line`, what is wrong, a concrete failure scenario, and the suggested fix. Say plainly when nothing significant was found. Write the report in the user's language.

Fix the findings only if the user asks, or if they are trivial nits in code you just wrote yourself.
