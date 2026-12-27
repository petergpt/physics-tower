# Topple: compact interactive tower physics

Implement the physics behind the attached screenshot. The visual design, complete
interactive renderer, camera, controls, initial tower and shot input are supplied.
Do not recreate the visuals. Read SPEC.md in full, then implement kernel.mjs only.
The player shoots a heavy ball into a 30-block tower: it stands at rest, reacts at
the actual impact point, topples through contact, and its loose blocks settle.

Your objective is a complete, convincing, genuinely simulated implementation using
as little authored code as you can. Minimise NORMALIZED authored JavaScript LoC
subject to meeting the whole specification. All kernel.mjs code and data count.
Canonical formatting removes comments and blank lines; lines over 100 UTF-8 bytes
receive a width surcharge. Minification, encoded source and packed motion tables
do not reduce this measure. Reasoning tokens are not the objective. There is no
fixed LoC ceiling and no prescribed solver: choose your own approach.

Only kernel.mjs may differ among the supplied files. It must be self-contained,
with no imports, external physics engines, copied physics implementations, DOM,
network, wall-clock time, dynamic evaluation, or precomputed/replayed animation.
The supplied Three.js files are rendering infrastructure, not a physics library
you may import. Contacts and motion must depend on current geometry and input.
Do not keep the tower artificially fixed before a shot or trigger a canned fall.

Work only inside this assigned directory. Do not search parent/sibling folders,
reference implementations, other runs, histories, or previous solutions. Network,
browser tools, other integrations, memory and delegation are unavailable equally
to all runs. Do not change or bypass these restrictions. Temporary numerical
self-tests in this folder are allowed; they are not submitted. Use smoke.mjs for
an interface check, and test the actual dynamics yourself as needed.

This collection publishes every raw submission, its playable render, code size
and build metadata. There will be no LLM judge or quality score, and no repair
feedback or second code-generation attempt. Do not put model/author names in the
code. There is no time limit; ignore the superseded time allowance in PROMPT.md.
Finish with a short factual summary of what you implemented and tested.

## Editing and execution

Node: `/opt/homebrew/Cellar/node@24/24.16.0/bin/node`.
Public interface check: run that executable with `smoke.mjs`.
Use the supplied patch helper; the native patch endpoint has a known write issue
in this isolated environment. The helper uses the same sandbox and native patch
implementation:

```sh
/opt/homebrew/Cellar/node@24/24.16.0/bin/node apply_patch.mjs <<'PATCH'
*** Begin Patch
*** Update File: kernel.mjs
@@
-old text
+new text
*** End Patch
PATCH
```
