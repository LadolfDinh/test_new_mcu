---
name: quick-change
description: Fast track for small bug fixes, minor UI tweaks and simple refactors that do not need a spec (roughly under an hour, a few files). Use for "fix", "sửa lỗi", "đổi", "chỉnh nhẹ", or a pasted error/stack trace.
argument-hint: "<what to change or the error>"
---

# Quick Change

For small, well-understood changes. If the work grows beyond a few files, needs a design decision, or touches auth, payments, data migration or a public API, stop and suggest the `specs` skill instead.

## Steps

1. **Understand**
   - Read the files involved and the error or request. For a bug, reproduce it first (run the failing test, command or page) so you can prove the fix.
   - Find the root cause, not just the symptom. Check for other call sites with the same problem.

2. **Change**
   - Make the smallest change that fixes the cause. Match the surrounding code style.
   - Add or update a test that would have caught the bug when it is practical.

3. **Verify**
   - Re-run the reproduction, then the project's tests, lint and typecheck.
   - Review your own diff (`git diff`) for leftovers: debug prints, commented-out code, unrelated edits.

4. **Finish**
   - If the repo uses git, commit with a descriptive message (`fix: ...`, `feat: ...`, `refactor: ...`). Do not push.
   - Report in the user's language: cause, fix, how it was verified, and any follow-up worth doing.
