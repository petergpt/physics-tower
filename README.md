# Physics Tower

**Can a model spend more tokens to write less code?**

We asked eight models to [simulate a tower of 30 blocks](benchmark/PROMPT.md) in as few lines of JavaScript as possible. We supplied the scene and controls. The tower had to stand on its own, react where the ball hit and settle after the fall.

At Max, Claude Opus 5.6 used **47× as many output tokens** as GPT-6.3-Astra. After we removed comments and formatted both submissions identically, Opus finished with **62% fewer lines** and **47% fewer bytes**.

## Shortest submission per model

Each row shows one run. We rank by normalized lines and break ties by formatted bytes. Select a model to read its code.

| Model | Effort | Lines | Bytes | Chars/line | Output tokens | Active time |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: |
| [Claude Opus 5.6](submissions/claude-opus-5.6/max/kernel.mjs) | Max | 60 | 3,206 | 53.4 | 2,206,956 | 19h 48m |
| [Claude Fable 5.2](submissions/claude-fable-5.2/xhigh/kernel.mjs) | Xhigh | 103 | 4,605 | 44.2 | 648,747 | 5h 46m |
| [Claude Fable 5.1](submissions/claude-fable-5.1/max/kernel.mjs) | Max | 127 | 6,447 | 54.6 | 602,695 | 3h 27m |
| [GPT-6.3-Astra](submissions/gpt-6.3-astra/max/kernel.mjs) | Max | 157 | 6,083 | 38.5 | 46,761 | 19m 11s |
| [Claude Sonnet 5.5](submissions/claude-sonnet-5.5/high/kernel.mjs) | High | 175 | 5,952 | 34.6 | 84,571 | 34m 34s |
| [GPT-6.2-Astra](submissions/gpt-6.2-astra/xhigh/kernel.mjs) | Xhigh | 208 | 6,961 | 34.0 | 23,851 | 12m 03s |
| [GPT-6.2-Sol](submissions/gpt-6.2-sol/medium/kernel.mjs) | Medium | 287 | 10,546 | 36.9 | 16,486 | 7m 48s |
| [Particle One](submissions/particle-one/high/kernel.mjs) | High | 363 | 10,280 | 28.0 | 166,745 | 53m 24s |

**Bytes** count the formatted code without comments. **Chars/line** averages the length of its nonblank lines. **Output tokens** cover the whole build, including reported reasoning. **Active time** includes tools and retries and excludes recorded pauses.

<details>
<summary><strong>Compare all 39 submissions across reasoning levels</strong></summary>

| Model | Effort | Lines | Bytes | Chars/line | Output tokens | Active time |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: |
| [Claude Opus 5.6](submissions/claude-opus-5.6/low/kernel.mjs) | Low | 266 | 8,859 | 33.2 | 22,396 | 32m 21s |
| [Claude Opus 5.6](submissions/claude-opus-5.6/medium/kernel.mjs) | Medium | 245 | 7,648 | 30.7 | 26,742 | 22m 39s |
| [Claude Opus 5.6](submissions/claude-opus-5.6/high/kernel.mjs) | High | 208 | 7,759 | 36.3 | 56,955 | 1h 40m |
| [Claude Opus 5.6](submissions/claude-opus-5.6/xhigh/kernel.mjs) | Xhigh | 238 | 7,319 | 29.9 | 124,401 | 2h 19m |
| [Claude Opus 5.6](submissions/claude-opus-5.6/max/kernel.mjs) | Max | 60 | 3,206 | 53.4 | 2,206,956 | 19h 48m |
| [Claude Fable 5.2](submissions/claude-fable-5.2/low/kernel.mjs) | Low | 163 | 6,278 | 38.0 | 73,261 | 31m 34s |
| [Claude Fable 5.2](submissions/claude-fable-5.2/medium/kernel.mjs) | Medium | 144 | 5,550 | 38.7 | 101,916 | 32m 33s |
| [Claude Fable 5.2](submissions/claude-fable-5.2/high/kernel.mjs) | High | 110 | 4,690 | 42.4 | 307,716 | 2h 16m |
| [Claude Fable 5.2](submissions/claude-fable-5.2/xhigh/kernel.mjs) | Xhigh | 103 | 4,605 | 44.2 | 648,747 | 5h 46m |
| [Claude Fable 5.2](submissions/claude-fable-5.2/max/kernel.mjs) | Max | 103 | 4,997 | 48.0 | 1,012,780 | 6h 02m |
| [Claude Fable 5.1](submissions/claude-fable-5.1/low/kernel.mjs) | Low | 186 | 6,115 | 33.6 | 17,698 | 8m 47s |
| [Claude Fable 5.1](submissions/claude-fable-5.1/medium/kernel.mjs) | Medium | 170 | 6,470 | 39.7 | 79,258 | 29m 38s |
| [Claude Fable 5.1](submissions/claude-fable-5.1/high/kernel.mjs) | High | 269 | 8,991 | 33.6 | 148,398 | 42m 46s |
| [Claude Fable 5.1](submissions/claude-fable-5.1/xhigh/kernel.mjs) | Xhigh | 192 | 7,263 | 37.4 | 256,571 | 1h 24m |
| [Claude Fable 5.1](submissions/claude-fable-5.1/max/kernel.mjs) | Max | 127 | 6,447 | 54.6 | 602,695 | 3h 27m |
| [GPT-6.3-Astra](submissions/gpt-6.3-astra/low/kernel.mjs) | Low | 192 | 6,428 | 33.9 | 2,945 | 1m 29s |
| [GPT-6.3-Astra](submissions/gpt-6.3-astra/medium/kernel.mjs) | Medium | 181 | 6,881 | 38.6 | 6,433 | 3m 02s |
| [GPT-6.3-Astra](submissions/gpt-6.3-astra/high/kernel.mjs) | High | 186 | 6,699 | 36.0 | 16,277 | 7m 46s |
| [GPT-6.3-Astra](submissions/gpt-6.3-astra/xhigh/kernel.mjs) | Xhigh | 160 | 5,884 | 36.2 | 32,133 | 21m 00s |
| [GPT-6.3-Astra](submissions/gpt-6.3-astra/max/kernel.mjs) | Max | 157 | 6,083 | 38.5 | 46,761 | 19m 11s |
| [GPT-6.3-Astra](submissions/gpt-6.3-astra/persistent/kernel.mjs) | Persistent | 165 | 6,037 | 36.0 | 97,765 | 52m 14s |
| [Claude Sonnet 5.5](submissions/claude-sonnet-5.5/low/kernel.mjs) | Low | 209 | 6,839 | 33.5 | 19,105 | 6m 06s |
| [Claude Sonnet 5.5](submissions/claude-sonnet-5.5/medium/kernel.mjs) | Medium | 190 | 6,410 | 34.6 | 23,479 | 9m 46s |
| [Claude Sonnet 5.5](submissions/claude-sonnet-5.5/high/kernel.mjs) | High | 175 | 5,952 | 34.6 | 84,571 | 34m 34s |
| [Claude Sonnet 5.5](submissions/claude-sonnet-5.5/xhigh/kernel.mjs) | Xhigh | 195 | 6,971 | 36.3 | 427,835 | 3h 24m |
| [Claude Sonnet 5.5](submissions/claude-sonnet-5.5/max/kernel.mjs) | Max | 204 | 7,323 | 36.8 | 460,871 | 2h 42m |
| [GPT-6.2-Astra](submissions/gpt-6.2-astra/low/kernel.mjs) | Low | 215 | 7,691 | 35.8 | 3,052 | 1m 30s |
| [GPT-6.2-Astra](submissions/gpt-6.2-astra/medium/kernel.mjs) | Medium | 239 | 8,709 | 37.4 | 5,547 | 2m 45s |
| [GPT-6.2-Astra](submissions/gpt-6.2-astra/high/kernel.mjs) | High | 240 | 8,491 | 35.3 | 22,315 | 14m 23s |
| [GPT-6.2-Astra](submissions/gpt-6.2-astra/xhigh/kernel.mjs) | Xhigh | 208 | 6,961 | 34.0 | 23,851 | 12m 03s |
| [GPT-6.2-Astra](submissions/gpt-6.2-astra/max/kernel.mjs) | Max | 230 | 8,550 | 37.2 | 84,186 | 36m 20s |
| [GPT-6.2-Sol](submissions/gpt-6.2-sol/low/kernel.mjs) | Low | 365 | 10,697 | 28.7 | 13,937 | 9m 07s |
| [GPT-6.2-Sol](submissions/gpt-6.2-sol/medium/kernel.mjs) | Medium | 287 | 10,546 | 36.9 | 16,486 | 7m 48s |
| [GPT-6.2-Sol](submissions/gpt-6.2-sol/high/kernel.mjs) | High | 403 | 13,137 | 32.3 | 22,974 | 9m 26s |
| [GPT-6.2-Sol](submissions/gpt-6.2-sol/xhigh/kernel.mjs) | Xhigh | 379 | 12,722 | 33.3 | 24,240 | 10m 25s |
| [GPT-6.2-Sol](submissions/gpt-6.2-sol/max/kernel.mjs) | Max | 412 | 13,366 | 32.4 | 40,332 | 15m 10s |
| [Particle One](submissions/particle-one/low/kernel.mjs) | Low | 470 | 14,720 | 31.5 | 143,586 | 54m 42s |
| [Particle One](submissions/particle-one/high/kernel.mjs) | High | 363 | 10,280 | 28.0 | 166,745 | 53m 24s |
| [Particle One](submissions/particle-one/max/kernel.mjs) | Max | 468 | 14,058 | 29.7 | 179,535 | 1h 05m |

</details>

[Download the data](data.csv) · [Run metadata](data.json) · [How we score runs](benchmark/METHOD.md) · [Original submissions](submissions/)

## What did 60 lines take?

At [High](submissions/claude-opus-5.6/high/kernel.mjs), Opus 5.6 used 56,955 output tokens and finished with 208 lines. At [Max](submissions/claude-opus-5.6/max/kernel.mjs), it used 2.21 million tokens over 19 hours and 48 minutes. It wrote [105 drafts](benchmark/evidence/opus-drafts.csv) and ran [at least 13,056 test simulations](benchmark/evidence/opus-tests.csv).

![Formatted bytes, output tokens and active time at High, Xhigh and Max. Opus wrote its smallest program at Max. Fable 5.2 and GPT-6.3-Astra both used the fewest bytes of these three settings at Xhigh.](media/build-effort.svg)

More tokens didn’t always produce smaller code. Fable 5.2 tied at 103 lines on [Xhigh](submissions/claude-fable-5.2/xhigh/kernel.mjs) and [Max](submissions/claude-fable-5.2/max/kernel.mjs). At Xhigh it used **364,033 fewer output tokens** and finished **392 bytes smaller**.

## Inside the simulations

Opus used one map to track contacts across the tower. Astra kept a cache per body. The loop that collects and solves contacts took [2 lines in Opus and 12 in Astra](benchmark/evidence/opus-astra-lines.csv).

| [▶ How Opus got to 60 lines · 1m 44s](media/opus-max.mp4) | [▶ Fable vs. Astra at High · 1m 01s](media/fable-high.mp4) |
| :---: | :---: |
| [![Opus knocking down the tower](media/opus-max.png)](media/opus-max.mp4) | [![Two ways to find where blocks touch](media/fable-high.png)](media/fable-high.mp4) |

[Download the ZIP](https://github.com/petergpt/physics-tower/archive/refs/heads/main.zip), extract it and open [`index.html`](index.html) in a browser. Pick a bar to play that simulation, then choose **Source** to read the original code. The viewer and both films work offline.

## All 39 results

Of 47 completed, untimed runs, we kept the submission with the fewest normalized lines for each model and reasoning level. The score measures code size. Play the simulations to judge the motion.

![Normalized lines for every model and reasoning level on a shared axis](media/lines.png)

We remove comments and apply the same formatter to every submission. Each nonblank line counts once per 100 UTF-8 bytes, rounded up. A 101-byte line counts twice. Formatted bytes include indentation and internal line breaks. Average line length uses the original formatted lines before this adjustment.

![Formatted UTF-8 bytes for the same 39 submissions](media/formatted-bytes.png)

A dash means there was no separate qualifying run. Particle One maps Medium and Xhigh to High. Tokenizers and tool accounting vary by model.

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
