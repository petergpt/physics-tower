# Physics Tower

How little JavaScript does it take to simulate a collapsing tower? Eight models wrote the physics for the same 30 blocks. Each tower had to stand on its own, respond where the ball hit and settle after the fall. The renderer, camera, layout and controls were supplied.

**[Open the offline viewer](index.html)** after downloading or cloning the repository. No server, API key or package installation is required. Choose a bar in **Charts** to play that submission. Use **Source** to see exactly what the model wrote.

## 39 untimed submissions

Each number links to the original source and gives the normalized line count. Lower means less code. Try the simulations to judge the motion.

| Model | Low | Medium | High | Xhigh | Max | Persistent |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Claude Opus 5.6 | [266](submissions/claude-opus-5.6/low/kernel.mjs) | [245](submissions/claude-opus-5.6/medium/kernel.mjs) | [208](submissions/claude-opus-5.6/high/kernel.mjs) | [238](submissions/claude-opus-5.6/xhigh/kernel.mjs) | [60](submissions/claude-opus-5.6/max/kernel.mjs) | — |
| Claude Fable 5.2 | [163](submissions/claude-fable-5.2/low/kernel.mjs) | [144](submissions/claude-fable-5.2/medium/kernel.mjs) | [110](submissions/claude-fable-5.2/high/kernel.mjs) | [103](submissions/claude-fable-5.2/xhigh/kernel.mjs) | [103](submissions/claude-fable-5.2/max/kernel.mjs) | — |
| GPT-6.3-Astra | [192](submissions/gpt-6.3-astra/low/kernel.mjs) | [181](submissions/gpt-6.3-astra/medium/kernel.mjs) | [186](submissions/gpt-6.3-astra/high/kernel.mjs) | [160](submissions/gpt-6.3-astra/xhigh/kernel.mjs) | [157](submissions/gpt-6.3-astra/max/kernel.mjs) | [165](submissions/gpt-6.3-astra/persistent/kernel.mjs) |
| Claude Fable 5.1 | [186](submissions/claude-fable-5.1/low/kernel.mjs) | [170](submissions/claude-fable-5.1/medium/kernel.mjs) | [269](submissions/claude-fable-5.1/high/kernel.mjs) | [192](submissions/claude-fable-5.1/xhigh/kernel.mjs) | [127](submissions/claude-fable-5.1/max/kernel.mjs) | — |
| Claude Sonnet 5.5 | [209](submissions/claude-sonnet-5.5/low/kernel.mjs) | [190](submissions/claude-sonnet-5.5/medium/kernel.mjs) | [175](submissions/claude-sonnet-5.5/high/kernel.mjs) | [195](submissions/claude-sonnet-5.5/xhigh/kernel.mjs) | [204](submissions/claude-sonnet-5.5/max/kernel.mjs) | — |
| GPT-6.2-Astra | [215](submissions/gpt-6.2-astra/low/kernel.mjs) | [239](submissions/gpt-6.2-astra/medium/kernel.mjs) | [240](submissions/gpt-6.2-astra/high/kernel.mjs) | [208](submissions/gpt-6.2-astra/xhigh/kernel.mjs) | [230](submissions/gpt-6.2-astra/max/kernel.mjs) | — |
| Particle One | [470](submissions/particle-one/low/kernel.mjs) | — | [363](submissions/particle-one/high/kernel.mjs) | — | [468](submissions/particle-one/max/kernel.mjs) | — |
| GPT-6.2-Sol | [365](submissions/gpt-6.2-sol/low/kernel.mjs) | [287](submissions/gpt-6.2-sol/medium/kernel.mjs) | [403](submissions/gpt-6.2-sol/high/kernel.mjs) | [379](submissions/gpt-6.2-sol/xhigh/kernel.mjs) | [412](submissions/gpt-6.2-sol/max/kernel.mjs) | — |

Each setting shows its shortest completed submission. A dash means there is no separate qualifying submission. Particle One maps Medium and Xhigh to High.

Every model received the [same untimed prompt](benchmark/PROMPT.md) in both the request and its starter folder. For eight settings tested twice, we kept the run with fewer normalized lines. Its source, playback, time and tokens stay together. The [method](benchmark/METHOD.md) describes the selection and scoring.

![The 30-block tower in the shared scene](benchmark/reference.png)

## Try the benchmark

Run `node tools/prepare.mjs ../tower-attempt` with Node.js 22 or newer. It prepares a fresh directory with the [same untimed prompt](benchmark/PROMPT.md), blank kernel, image, specification, renderer, patch helper and interface check. Give the model that prompt and image in an isolated workspace with no benchmark deadline, token budget or turn cap. The prompt preserves the original Node.js path. On other systems, use the local Node.js executable and make Codex CLI available to the patch helper.

## Inspect the evidence

- The [data table](data.csv) and [full metadata](data.json) include source and formatted sizes, output tokens, timing, effort and checksums.
- The [specification](benchmark/SPEC.md) and [starting kernel](benchmark/blank-kernel.mjs) describe the task and interface.
- [Submissions](submissions/) contains each unchanged kernel. The [shared scene](viewer/runtime/) and [reference simulation](viewer/reference/) supply the interactive viewer. The reference is unscored.

With Node.js 22 or newer, run `node verification/verify.mjs` from the repository root. The check compares all packaged files to [their checksums](SHA256SUMS.txt), recomputes code sizes and confirms that the offline viewer embeds exactly the submitted files. It does not execute the submissions.

Third-party notices are included for [Three.js](viewer/runtime/vendor/THREE-LICENSE.txt), [Rapier](viewer/reference/vendor/RAPIER-LICENSE.txt) and the [formatter](verification/ThirdPartyNotices.txt). [Model logos](viewer/logos/provenance.json) belong to their respective owners.
