# Physics Tower

**Can a model spend more tokens to write less code?**

We asked eight models to [simulate a tower of 30 blocks](benchmark/PROMPT.md) in as few lines of JavaScript as possible. We supplied the scene and controls. The tower had to stand on its own, react where the ball hit and settle after the fall.

At Max, Claude Opus 5.6 used **47× as many output tokens** as GPT-6.3-Astra. After we removed comments and formatted both submissions identically, Opus finished with **62% fewer lines** and **47% fewer bytes**.

| [How Opus got to 60 lines](benchmark/evidence/opus-astra-lines.csv) | [Fable and Astra at High](media/fable-high.png) |
| :---: | :---: |
| [![The 30-block tower falling](media/opus-max.png)](media/opus-max.png) | [![Two ways to find where blocks touch](media/fable-high.png)](media/fable-high.png) |

[Download the ZIP](https://github.com/petergpt/physics-tower/archive/refs/heads/main.zip), extract it and open [`index.html`](index.html) in a browser. Pick a bar to play that simulation, then choose **Source** to read the original code. The viewer works offline.

## What did 60 lines take?

| Model at Max | Normalized lines | Formatted bytes | Output tokens | Active time |
| :--- | ---: | ---: | ---: | ---: |
| [Claude Opus 5.6](submissions/claude-opus-5.6/max/kernel.mjs) | **60** | **3,206** | 2,206,956 | 19h 48m |
| [Claude Fable 5.2](submissions/claude-fable-5.2/max/kernel.mjs) | 103 | 4,997 | 1,012,780 | 6h 02m |
| [GPT-6.3-Astra](submissions/gpt-6.3-astra/max/kernel.mjs) | 157 | 6,083 | 46,761 | 19m 11s |

At [High](submissions/claude-opus-5.6/high/kernel.mjs), Opus used 56,955 output tokens and finished with 208 lines. At Max, it wrote [105 drafts](benchmark/evidence/opus-drafts.csv) and ran [at least 13,056 test simulations](benchmark/evidence/opus-tests.csv).

One saving came from tracking contacts between blocks. Opus used one map for the whole tower. Astra kept a cache per body. The loop that collects and solves contacts took [2 lines in Opus and 12 in Astra](benchmark/evidence/opus-astra-lines.csv).

More tokens didn’t always produce smaller code. Fable 5.2 tied at 103 lines on [Xhigh](submissions/claude-fable-5.2/xhigh/kernel.mjs) and [Max](submissions/claude-fable-5.2/max/kernel.mjs). Xhigh used fewer tokens and came in **392 bytes smaller** (4,605 vs. 4,997).

## All 39 results

Of 47 completed, untimed runs, we kept the submission with the fewest normalized lines for each model and reasoning level. The score measures code size. Play the simulations to judge the motion.

![Normalized lines for every model and reasoning level on a shared axis](media/lines.png)

We remove comments and run every submission through the same formatter. Each nonblank line counts once per 100 UTF-8 bytes, rounded up. A 101-byte line counts twice. **Formatted bytes** count the same code directly, including indentation and line breaks.

![Formatted UTF-8 bytes for the same 39 submissions](media/formatted-bytes.png)

**Output tokens** cover the entire build, including reported reasoning. Tokenizers and tool accounting vary by model. **Active time** includes tool use and retries and excludes recorded pauses.

[Results CSV](data.csv) · [Run metadata](data.json) · [Scoring and selection](benchmark/METHOD.md) · [Original submissions](submissions/)

<details>
<summary>Open any of the 39 submissions by normalized line count</summary>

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

A dash means there was no separate qualifying run. Particle One maps Medium and Xhigh to High.

</details>

## Reproduce the benchmark

Use Node.js 22 or newer. No package installation is required.

```sh
# Check every file and recompute all 39 code sizes
node verification/verify.mjs

# Count the exact formatted bytes for Opus Max (3,206)
node verification/verify.mjs --formatted claude-opus-5.6-max | wc -c

# Prepare the same untimed task in a new folder
node tools/prepare.mjs ../tower-attempt
```

Give the model the [prompt](benchmark/PROMPT.md) and [reference image](benchmark/reference.png) in that folder. It should edit only `kernel.mjs`. The [specification](benchmark/SPEC.md) defines the physics and the [method](benchmark/METHOD.md) explains how to check a run.

## License

Physics Tower is available under the [MIT License](LICENSE). [Three.js](viewer/runtime/vendor/THREE-LICENSE.txt), [Rapier](viewer/reference/vendor/RAPIER-LICENSE.txt) and the [formatter](verification/LICENSE) retain their original licenses. See the [formatter notices](verification/ThirdPartyNotices.txt) for bundled dependencies. [Model logos](viewer/logos/provenance.json) belong to their respective owners.
