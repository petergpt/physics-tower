# What the benchmark measures

Each model wrote one `kernel.mjs` to simulate the same tower. It received the [original untimed prompt](PROMPT.md), [specification](SPEC.md), [reference image](reference.png), [blank kernel](blank-kernel.mjs), scene, renderer and interface check. The executable path in the delivered prompt reflects the original environment. The viewer works offline without that executable.

## Selection

We checked each launch record for the effective time policy, delivered prompt hash, model identity and effort. We kept completed submissions with a verified response identity, a known release name and an unchanged shared scene. Public model names and IDs follow the project’s release mappings. Some Astra runs predate the release names used here. The original source and measurements are unchanged. Each public run ID identifies the model and effort.

Every run started without a benchmark deadline. Both the delivered task and the copy in the starter folder had to match the untimed prompt byte for byte. We excluded runs if either copy specified a deadline, even when a later instruction cancelled it. The 14 shared input files match across all included runs. Only the local patch helper varied between starter folders. Provider context windows, service interruptions and individual tool or request timeouts can still affect a build.

## How we selected the 39 results

Of 47 eligible runs, 31 covered settings tested once and 16 covered eight settings tested twice. For each model and reasoning level we kept the submission with the fewest normalized lines. Its original kernel, playback and measurements stay together. The CSV records the number of eligible attempts and the chronological position of the selected one.

- **GPT-6.3-Astra** contributed six settings. The shorter Persistent submission has 165 lines.
- **GPT-6.2-Astra** contributed five settings. The October run was shorter at High. The December runs were shorter at Low, Medium, Xhigh and Max.
- **Claude Fable 5.1** contributed its earlier Low and Medium runs and its Arena API runs at High, Xhigh and Max.
- **Particle One** exposes three distinct reasoning levels here. Medium and Xhigh map to High.

Client versions, tools, system prompts, numbers of attempts and concurrent workloads varied. The results describe the shortest observed submissions for this task.

| Collection | Client | Included runs |
| --- | --- | ---: |
| topple-claude-fable-v1 | 2.1.282 (Claude Code) | 2 |
| topple-claude-sonnet-v1 | 2.1.284 (Claude Code) | 5 |
| topple-particle-pi-v1 | 0.84.2 | 3 |
| topple-codex-astra62-early-v1 | codex-cli 0.166.0 | 1 |
| topple-codex-astra63-v1 | codex-cli 0.174.0 | 5 |
| topple-codex-astra62-v1 | codex-cli 0.174.0 | 4 |
| topple-claude-arena-fable-v1 | 2.1.336 (Claude Code) | 8 |
| topple-codex-astra63-persistent-v2 | Codex desktop | 1 |
| topple-claude-arena-opus56-v1 | 2.1.357 (Claude Code) | 5 |
| topple-codex-sol62-v1 | codex-cli 0.180.0 | 5 |

## Lines and size

The frozen v3.0.0 scoring method removes comments, formats the JavaScript with the bundled Babel implementation and ignores blank lines. Every nonblank line counts once per 100 UTF-8 bytes or part of 100, including indentation. A line with 101 bytes counts twice. Only the submitted kernel contributes to the score.

- **Average line length** counts Unicode characters including indentation, divided by nonblank formatted lines before the width adjustment. Line breaks are excluded.
- **Formatted bytes** count the UTF-8 bytes in the same comment-free, formatted JavaScript used to score lines. We trim the outer whitespace once, then count every byte, including indentation and internal line breaks. There is no trailing newline. The line width adjustment only affects the line score. It adds no bytes. The CSV uses `canonical_bytes` and the JSON uses `canonicalBytes`.
- **Source bytes** count the original file with comments and whitespace intact. Multiply either byte count by eight to get its size in bits.
- **Output tokens** cover the whole build, including reported reasoning. Claude Code uses the terminal usage for each phase, Codex the final cumulative usage and Pi the sum of reported assistant turns. The optional `usageAudit` object retains additional reported counts. Tokenizers and tool accounting vary across clients.
- **Elapsed seconds** span the first start to the final completion. **Active seconds** include tool work and automatic retries. Recorded interruptions are shown separately. Elapsed time equals active time plus interruptions. A missing retry count means the client did not report it.

Opus 5.6 Max, Fable 5.2 Xhigh and Particle One High resumed their original sessions. All phases belong to one result per run. A stalled test stopped inside Particle One Max and the same session continued. Reported interruptions, retries and phase totals are in [data.json](../data.json).

## Reading the films

The [Opus film](../media/opus-max.mp4) compares the Max submissions. The [Fable film](../media/fable-high.mp4) compares High. Each uses the same submissions as the results table. The extra collision test in the second film illustrates a shared physics error and carries no points.

- The [draft index](evidence/opus-drafts.csv) lists 105 distinct versions of Opus’s code, including diagnostic variants. Only the final submitted file appears in the results.
- The [test ledger](evidence/opus-tests.csv) counts 13,056 completed simulations in 327 groups. Each fresh world that produced a result counts once, even if it contained several shots. The first column identifies the build phase, command and report. Running the same test in a fresh world counts again. Rereading a report, an unconfirmed run or a replay for the film does not count.
- The [line breakdown](evidence/opus-astra-lines.csv) maps each operation to one-based rows of the formatted Max submissions. The widths of those rows determine the normalized totals. Opus has 59 formatted rows and one 151-byte row, giving 60 normalized lines. Astra has 154 rows and three over 100 bytes, giving 157 normalized lines.

## Verification

Run `node verification/verify.mjs` from the repository root with Node.js 22 or newer. It checks files against SHA-256 digests, rebuilds the viewer payloads and CSV in memory, and recomputes measurements from the kernels. The verifier checks the published metadata for consistency. The original conversation logs and private session records are excluded. Compare `prompt_sha256` with `starter_prompt_sha256` in [data.csv](../data.csv) to check that both match the [shared prompt](PROMPT.md) for each result. The 14 input hashes are in `method.sharedInputSha256` in [data.json](../data.json). The same prompt is used for new runs. It explicitly states that there is no time limit. The setup command verifies its hash before creating a working folder. It creates the supplied inputs, without launching a model. The original prompt names a local Node.js executable. If needed, use your local Node.js path and put the Codex CLI on PATH for the patch helper.

To inspect the exact bytes used for scoring a submission, pass its `id` from the CSV to the verifier. It checks the collection before writing only the formatted kernel to standard output. For example, this command prints `3206` on macOS or Linux.

```sh
node verification/verify.mjs --formatted claude-opus-5.6-max | wc -c
```

The [interface check](../viewer/runtime/smoke.mjs) exercises the API and checks that poses remain finite. To try it, copy the contents of [viewer/runtime](../viewer/runtime/) into an empty working directory outside the repository, add one submitted file named `kernel.mjs` and run `node smoke.mjs` there. This step executes the selected code. The comparison measures compactness. No physics-quality score is assigned.
